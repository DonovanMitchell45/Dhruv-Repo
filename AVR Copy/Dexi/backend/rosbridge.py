"""rosbridge websocket client.

The Node-RED backup reached ROS 2 through rosbridge (the DEXI `ros2-*` nodes wrap
roslib; every `ros2-websocket-server` in the backup is `ws://192.168.4.1:9090`).
This wraps `roslibpy`, the direct Python equivalent, and degrades to a logging
no-op when the bridge is unreachable so the dashboard still runs.

URL comes from ROS2_WEBSOCKET_URL (default ws://192.168.4.1:9090), same as the backup.
"""
import os
import threading
import time
from urllib.parse import urlparse

import roslibpy

import actionlog

DEFAULT_URL = "ws://192.168.4.1:9090"


class RosBridge:
    def __init__(self, url=None):
        url = url or os.environ.get("ROS2_WEBSOCKET_URL", DEFAULT_URL)
        parsed = urlparse(url)
        self.host = parsed.hostname or "192.168.4.1"
        self.port = parsed.port or 9090
        self._client = roslibpy.Ros(host=self.host, port=self.port)
        self._topics = {}
        self._pubs = {}
        self._type_cache = {}
        self._lock = threading.Lock()
        self._offline_logged = set()   # topics/services already logged while offline

    def _log_offline(self, key, msg):
        # a 10 Hz heartbeat loop with no bridge would flood the console; log once.
        if key not in self._offline_logged:
            self._offline_logged.add(key)
            print(f"[ros] (offline) {msg} — silencing repeats for {key}")

    # -- lifecycle -----------------------------------------------------------
    def start(self):
        # run() starts roslibpy's reactor thread, then blocks until connected and
        # raises on timeout. The backup retried forever, so swallow it: the reactor
        # keeps reconnecting in the background and calls no-op until then.
        try:
            self._client.run(timeout=5)
        except Exception as exc:
            print(f"[ros] bridge not up ({exc}); retrying in background")

    def stop(self):
        try:
            self._client.terminate()
        except Exception:
            pass

    @property
    def connected(self):
        return self._client.is_connected

    # -- pub/sub -----------------------------------------------------------
    def _topic_type(self, name):
        """Resolve a topic's message type the way ros2-subscribe did."""
        if name in self._type_cache:
            return self._type_cache[name]
        if not self.connected:
            return None
        svc = roslibpy.Service(self._client, "/rosapi/topic_type", "rosapi/TopicType")
        result = {}
        done = threading.Event()
        svc.call(roslibpy.ServiceRequest({"topic": name}),
                 lambda r: (result.update(r), done.set()),
                 lambda e: done.set())
        done.wait(timeout=3)
        t = result.get("type") or None
        if t:
            self._type_cache[name] = t
        return t

    def subscribe(self, name, callback, message_type="", throttle_rate=0):
        """callback(dict payload). Retries type lookup until the bridge is up.

        throttle_rate (ms) ports the backup's 1 msg/s `delay` rate limiters.
        """
        def attach():
            mtype = message_type or self._type_cache.get(name) or self._topic_type(name)
            if not mtype:
                self._retry(attach)
                return
            topic = roslibpy.Topic(self._client, name, mtype,
                                   throttle_rate=throttle_rate, queue_length=1)
            topic.subscribe(callback)
            with self._lock:
                self._topics[name] = topic
            print(f"[ros] subscribed {name} ({mtype})")

        if self.connected:
            attach()
        else:
            self._retry(lambda: self.subscribe(
                name, callback, message_type, throttle_rate))

    @staticmethod
    def _retry(fn, delay=1.0):
        t = threading.Timer(delay, fn)
        t.daemon = True  # never keep the process alive just to retry a subscribe
        t.start()

    def publish(self, name, message_type, message):
        """Port of the `ros2-publish` nodes (e.g. /dexi/offboard_manager)."""
        if name == "/dexi/offboard_manager":   # discrete flight commands (emergency land)
            actionlog.log("ros_publish", topic=name, message=message,
                          sent=self.connected)
        with self._lock:
            pub = self._pubs.get(name)
            if pub is None:
                pub = roslibpy.Topic(self._client, name, message_type)
                pub.advertise()
                self._pubs[name] = pub
        if not self.connected:
            self._log_offline(name, f"publish {name} <- {message}")
            return
        pub.publish(roslibpy.Message(message))

    def call_service(self, service_name, service_type, request, callback=None):
        """Fire a rosbridge service call. No-op + log when disconnected.

        Returns True if the request was actually sent, False if the bridge is
        down. A service error is passed to `callback` as {"success": False}.
        """
        connected = self.connected
        # the LED flash loop calls the ring every ~200 ms; the click that enabled
        # it is already logged, so keep that noise out of the action log.
        noisy = service_name == "/dexi/led_service/set_led_ring_color"
        if not noisy:
            actionlog.log("ros_service_request", service=service_name,
                          type=service_type, request=request, sent=connected)
        if not connected:
            self._log_offline(service_name, f"{service_name} <- {request}")
            return False
        svc = roslibpy.Service(self._client, service_name, service_type)
        started = time.time()

        def secs():
            return round(time.time() - started, 2)

        def on_result(result):
            plain = dict(result) if hasattr(result, "keys") else result
            if not noisy:
                actionlog.log("ros_service_response", service=service_name,
                              response=plain, seconds=secs())
            if callback:
                callback(result)

        def on_error(e):
            print(f"[ros] service {service_name} error: {e}")
            actionlog.log("ros_service_response", service=service_name,
                          response={"success": False, "error": str(e)}, seconds=secs())
            if callback:
                callback({"success": False, "message": f"service error: {e}"})

        svc.call(roslibpy.ServiceRequest(request or {}), on_result, on_error)
        return True

    def call_dexi(self, payload, callback=None):
        """Accept the {serviceName, serviceType, serviceRequest} dict the DEXI
        `led` / `write-gpio` nodes produced."""
        self.call_service(payload["serviceName"], payload["serviceType"],
                          payload.get("serviceRequest", {}), callback)
