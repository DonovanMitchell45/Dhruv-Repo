"""rosbridge websocket client.

The Node-RED flow reached ROS 2 through rosbridge (the DEXI `ros2-*` nodes wrap
roslib). This wraps `roslibpy`, the direct Python equivalent, and degrades to a
logging no-op when the bridge is unreachable so the dashboard still runs.

URL comes from ROS2_WEBSOCKET_URL (default ws://127.0.0.1:9090), same as the flow.
"""
import os
import threading
import time
from collections import deque
from urllib.parse import urlparse

import roslibpy
import roslibpy.comm

import netcheck

DEFAULT_URL = "ws://127.0.0.1:9090"
LINK_NOTE_S = 15.0       # while the drone link is down, re-check and log why this often
RECONNECT_MAX_S = 3.0    # longest wait between reconnect attempts. roslibpy's default
                         # backs off to an HOUR, so a drone that came back after a
                         # minute could sit unused for several more minutes.

REPLY_WAIT_S = 2.0       # a service call with no reply after this long is reported as not received
REJOIN_EVERY_S = 5.0     # while down, how often to check the PC is still on the drone's Wi-Fi
AUTO_REJOIN_WIFI = os.environ.get("AVR_AUTO_REJOIN_WIFI", "1") == "1"
                         # Windows drops Wi-Fi with no internet ("limited connectivity
                         # ... automatic recovery") - put the PC back on the Wi-Fi the
                         # drone link was up on. AVR_AUTO_REJOIN_WIFI=0 turns this off.

roslibpy.comm.RosBridgeClientFactory.set_max_delay(RECONNECT_MAX_S)


def _later(delay, fn):
    t = threading.Timer(delay, fn)
    t.daemon = True              # never keep the program alive just to retry a subscribe
    t.start()


class _Worker:
    """Runs one subscription's callback on its own thread.

    roslibpy calls callbacks on its network thread, the same thread that reads servo
    replies and every other topic. A callback that is slow there holds all of them up.
    Here messages wait in a short queue (`keep` long; the oldest is dropped when full)
    and are handled one by one on this thread."""

    def __init__(self, callback, name, keep=8):
        self._callback = callback
        self._name = name
        self._pending = deque(maxlen=keep)
        self._ready = threading.Condition()
        self._stopped = False
        threading.Thread(target=self._run, daemon=True, name=f"ros {name}").start()

    def put(self, payload):
        with self._ready:
            self._pending.append(payload)
            self._ready.notify()

    def stop(self):
        with self._ready:
            self._stopped = True
            self._pending.clear()
            self._ready.notify()

    def _run(self):
        while True:
            with self._ready:
                while not self._pending and not self._stopped:
                    self._ready.wait()
                if self._stopped:
                    return
                payload = self._pending.popleft()
            try:
                self._callback(payload)
            except Exception as exc:          # one bad message must not kill the subscription
                print(f"[ros] {self._name} handler failed: {type(exc).__name__}: {exc}")


class RosBridge:
    def __init__(self, url=None):
        url = url or os.environ.get("ROS2_WEBSOCKET_URL", DEFAULT_URL)
        parsed = urlparse(url)
        self.host = parsed.hostname or "127.0.0.1"
        self.port = parsed.port or 9090
        self._client = roslibpy.Ros(host=self.host, port=self.port)
        self._topics = {}
        self._workers = {}       # topic -> _Worker running its callback
        self._sub_gen = {}       # topic -> generation; bumped by (un)subscribe so stale retries quit
        self._type_cache = {}
        self._lock = threading.Lock()
        self.link_detail = ""    # why the link is down, shown on the dashboard
        self.on_reply = None     # on_reply(service, request, outcome, detail, ms): outcome is
                                 # "sent", "ok", "fail", "late" (ok after REPLY_WAIT_S) or
                                 # "no answer" - lets the dashboard show each call was RECEIVED

    # -- lifecycle -----------------------------------------------------------
    def start(self):
        # run() starts roslibpy's reactor thread, then blocks until connected and
        # raises on timeout. The flow retried forever, so swallow it: the reactor
        # keeps reconnecting in the background and service calls no-op until then.
        print(f"[link] connecting to drone at ws://{self.host}:{self.port} ...")
        try:
            self._client.run(timeout=5)
        except Exception as exc:
            print(f"[ros] bridge not up ({exc}); retrying in background")
        threading.Thread(target=self._watch_link, daemon=True).start()

    def _watch_link(self):
        """Log every drone link change and, while it is down, why. If Windows
        dropped the drone's Wi-Fi (it does this to hotspots with no internet),
        rejoin it."""
        addr = f"ws://{self.host}:{self.port}"
        was_up, since, wifi_when_up = None, time.monotonic(), None
        last_note = last_rejoin = 0.0
        while True:
            up = self.connected
            now = time.monotonic()
            if up != was_up:
                if up:
                    wifi_when_up = netcheck.wifi_name() or wifi_when_up
                    after = f" after {now - since:.0f}s down" if was_up is False else ""
                    via = f" via Wi-Fi '{wifi_when_up}'" if wifi_when_up else ""
                    print(f"[link] UP - connected to drone at {addr}{via}{after}")
                    self.link_detail = ""
                else:
                    lasted = f" (link was up {now - since:.0f}s)" if was_up else ""
                    print(f"[link] DOWN - drone not reachable at {addr}{lasted}")
                    last_note = last_rejoin = now - LINK_NOTE_S   # act straight away
                was_up, since = up, now
            if not up and AUTO_REJOIN_WIFI and wifi_when_up and now - last_rejoin >= REJOIN_EVERY_S:
                last_rejoin = now
                wifi = netcheck.wifi_name()
                if wifi is not None and wifi != wifi_when_up:
                    on = f"'{wifi}'" if wifi else "no Wi-Fi"
                    ok = netcheck.rejoin(wifi_when_up)
                    print(f"[link] PC is on {on}, not the drone's '{wifi_when_up}' - "
                          + ("rejoining it" if ok else "rejoin FAILED, join it by hand"))
            if not up and now - last_note >= LINK_NOTE_S:
                why = netcheck.explain_down(self.host, self.port, wifi_when_up)
                self.link_detail = why
                print(f"[link] still down ({time.monotonic() - since:.0f}s): {why}")
                last_note = now
            time.sleep(1.0)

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

    def subscribe(self, name, callback, message_type="", throttle_rate=0, newest_only=False,
                  quiet=False):
        """callback(dict payload). Retries type lookup until the bridge is up.

        throttle_rate: ask rosbridge for at most one message per this many ms (0 = all).
        Subscribes with rosbridge's default queue_length (0), as the original code did.
        (queue_length=1 was tried 2026-11-13: on the real drone the camera then hardly sent
        pictures and servo replies stopped coming back - every run stalled.)
        The callback runs on its own thread, never on roslibpy's network thread, so a slow
        handler can't hold up servo replies or other topics. newest_only=True (the camera):
        if the handler is still busy, only the newest waiting message is kept."""
        worker = _Worker(callback, name, keep=1 if newest_only else 8)
        with self._lock:
            self._sub_gen[name] = gen = self._sub_gen.get(name, 0) + 1
            old = self._workers.pop(name, None)
            self._workers[name] = worker
        if old:
            old.stop()
        # quiet=True: don't log it (the camera asks for one picture every second)

        def attach():
            if self._sub_gen.get(name) != gen:       # unsubscribed / replaced meanwhile
                return
            if not self.connected:
                _later(1.0, attach)
                return
            mtype = message_type or self._type_cache.get(name) or self._topic_type(name)
            if not mtype:
                _later(1.0, attach)
                return
            topic = roslibpy.Topic(self._client, name, mtype, throttle_rate=throttle_rate)
            with self._lock:
                if self._sub_gen.get(name) != gen:
                    return
                self._topics[name] = topic
            topic.subscribe(worker.put)
            if not quiet:
                print(f"[ros] subscribed {name} ({mtype}"
                      + (f", at most 1 per {throttle_rate} ms" if throttle_rate else "") + ")")

        attach()

    def unsubscribe(self, name):
        """Stop receiving `name` (the drone stops sending it)."""
        with self._lock:
            self._sub_gen[name] = self._sub_gen.get(name, 0) + 1
            topic = self._topics.pop(name, None)
            worker = self._workers.pop(name, None)
        if worker:
            worker.stop()
        if topic is not None:
            try:
                topic.unsubscribe()
            except Exception as exc:
                print(f"[ros] unsubscribe {name} failed: {exc}")

    def call_service(self, service_name, service_type, request, callback=None, errback=None,
                     log=True):
        """Fire a rosbridge service call. No-op + log when disconnected.
        errback(message) runs if the drone rejects the call or replies success=False.
        log=False keeps routine lookups (e.g. the topic list) out of the run log."""
        if not self.connected:
            if log:
                print(f"[ros] (offline) NOT SENT {service_name} <- {request}")
            return
        if log:
            print(f"[ros] SENT {service_name} <- {request}")
        t0 = time.monotonic()
        answered = []

        def tell(outcome, detail=""):
            if self.on_reply:
                try:
                    self.on_reply(service_name, request, outcome, detail,
                                  (time.monotonic() - t0) * 1000)
                except Exception as exc:
                    print(f"[ros] reply watcher failed: {type(exc).__name__}: {exc}")

        def ok(response):
            reply = dict(response)
            if reply.get("success") is False:   # DEXI services report failure this way
                fail(reply.get("message") or "drone replied success=False")
                return
            late = bool(answered)                # "no answer" was already reported
            answered.append(True)
            if log:
                ms = (time.monotonic() - t0) * 1000
                print(f"[ros] OK   {service_name} -> {reply or '(empty reply)'} ({ms:.0f} ms)")
            tell("late" if late else "ok", reply.get("message", ""))
            if callback:
                callback(response)

        def fail(error):
            answered.append(True)
            print(f"[ros] FAIL {service_name} error: {error}")    # failures always logged
            tell("fail", str(error))
            if errback:
                errback(str(error))

        def check_answered():
            if not answered:
                answered.append(False)
                print(f"[ros] NO REPLY {service_name} <- {request} after {REPLY_WAIT_S:g} s "
                      f"- the drone may not have received it")
                tell("no answer")

        tell("sent")
        _later(REPLY_WAIT_S, check_answered)

        svc = roslibpy.Service(self._client, service_name, service_type)
        svc.call(roslibpy.ServiceRequest(request or {}), ok, fail)

    def call_dexi(self, payload, callback=None, errback=None, log=True):
        """Accept the {serviceName, serviceType, serviceRequest} dict the DEXI
        `led`/`servo`/`write-gpio` nodes produced."""
        self.call_service(payload["serviceName"], payload["serviceType"],
                          payload.get("serviceRequest", {}), callback, errback, log)
