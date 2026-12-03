"""Minimal web dashboard replacing the Node-RED `ui_*` nodes.

Flask + server-sent events. Buttons/switches POST to /action; text, gauge, LED
and camera widgets update live from the Bus over /events.
"""
import json
import queue
import threading
import traceback
from pathlib import Path
from urllib.parse import urlparse

from flask import Flask, Response, request

PAGE_PATH = Path(__file__).resolve().parent.parent / "frontend" / "dashboard.html"


def _page():
    # re-read on every request so HTML edits show up without a restart, and
    # forbid caching so the browser never shows an old copy
    html = PAGE_PATH.read_text(encoding="utf-8")
    # tell the page it is being served BY the backend, so its buttons talk to this same server
    # on whatever port it is on (start_dashboard.bat may have had to pick 1885, 1890, ...)
    html = html.replace("<title>", '<script>var AVR_BACKEND="";</script><title>', 1)
    return Response(html, mimetype="text/html", headers={"Cache-Control": "no-store"})


class _Client:
    """One open dashboard page.

    Ordinary updates (angles, status text, ...) queue up in order. The CAMERA
    picture does not: only the newest one is kept, so a page that is slower than
    the camera skips pictures instead of falling further and further behind (which
    looked like seconds of lag), and the queue can never fill up with pictures.
    """

    def __init__(self):
        self.q = queue.Queue(maxsize=500)
        self.frame = None             # newest camera picture not sent yet
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.closed = False

    def push(self, topic, value):
        if topic == "camera_frame":
            with self.lock:
                self.frame = value
        else:
            try:
                self.q.put_nowait({"topic": topic, "value": value})
            except queue.Full:
                self.closed = True    # hopelessly behind: end the stream, the page reconnects
        self.wake.set()


class Dashboard:
    def __init__(self, bus, handlers, host="127.0.0.1", port=1880):
        self.bus = bus
        self.handlers = handlers
        self.host = host
        self.port = port
        self._clients = []
        self.app = Flask(__name__)
        self.app.add_url_rule("/", "index", _page)
        self.app.add_url_rule("/action", "action", self._action, methods=["POST"])
        self.app.add_url_rule("/events", "events", self._events)
        self.app.after_request(self._cors)
        bus.on("*", self._fanout)

    @staticmethod
    def _cors(resp):
        # let the dashboard work when its HTML is opened from another local
        # server (e.g. an editor's Live Server); local origins only, since
        # these buttons control the drone
        origin = request.headers.get("Origin", "")
        if urlparse(origin).hostname in ("localhost", "127.0.0.1"):
            resp.headers["Access-Control-Allow-Origin"] = origin
            resp.headers["Access-Control-Allow-Headers"] = "Content-Type"
        return resp

    def _action(self):
        body = request.get_json(force=True, silent=True) or {}
        action, value = body.get("action"), body.get("value")
        handler = self.handlers.get(action)
        if not handler:
            print(f"[ui] UNKNOWN button {action!r} - rejected")
            return ("unknown action", 404)
        print(f"[ui] button {action}" + ("" if value is None else f" = {value!r}"))
        try:
            handler(value)
        except Exception:
            print(f"[ui] button {action} CRASHED:\n{traceback.format_exc()}")
            return ("error", 500)
        return ("ok", 200)

    def _fanout(self, topic, value):
        for client in list(self._clients):
            client.push(topic, value)

    def _events(self):
        client = _Client()
        self._clients.append(client)
        print(f"[ui] dashboard opened ({len(self._clients)} open)")
        # replay last known value of every widget so a fresh page isn't blank
        for topic, value in list(self.bus.last.items()):
            client.push(topic, value)

        def stream():
            try:
                while not client.closed:
                    if not client.wake.wait(15):
                        yield ": keep-alive\n\n"        # lets a closed page be noticed
                        continue
                    client.wake.clear()
                    while True:                            # everything except the camera, in order
                        try:
                            item = client.q.get_nowait()
                        except queue.Empty:
                            break
                        yield f"data: {json.dumps(item)}\n\n"
                    with client.lock:                      # then only the NEWEST camera picture
                        frame, client.frame = client.frame, None
                    if frame is not None:
                        yield f"data: {json.dumps({'topic': 'camera_frame', 'value': frame})}\n\n"
                if client.closed:
                    print("[ui] a dashboard page fell too far behind - restarting its stream")
            finally:
                client.closed = True
                if client in self._clients:
                    self._clients.remove(client)
                print(f"[ui] dashboard closed ({len(self._clients)} open)")

        return Response(stream(), mimetype="text/event-stream")

    def run(self):
        self.app.run(host=self.host, port=self.port, threaded=True)
