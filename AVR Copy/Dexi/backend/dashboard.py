"""Minimal web dashboard replacing the Node-RED `ui_*` nodes.

Flask + server-sent events. Buttons/switches POST to /action; text, gauge, LED
and camera widgets update live from the Bus over /events.

Sections marked (disabled) port tabs that were disabled in the backup - their
flows only `.start()` when DEXI_ALL=1.
"""
import json
import queue
from pathlib import Path

from flask import Flask, Response, request

import actionlog

# widget values captured with every logged click, so the log shows what the
# operator saw (gate, mission state, vehicle position) at that moment.
STATE_KEYS = ("live_mission_ready", "live_mission_status", "live_vehicle",
              "mission_state", "mission_progress")

PAGE_PATH = Path(__file__).resolve().parent.parent / "frontend" / "dashboard.html"



class Dashboard:
    def __init__(self, bus, handlers, host="127.0.0.1", port=1880):
        self.bus = bus
        self.handlers = handlers
        self.host = host
        self.port = port
        self._clients = []
        self.app = Flask(__name__)
        self.app.add_url_rule("/", "index", self._page)
        self.app.add_url_rule("/action", "action", self._action, methods=["POST"])
        self.app.add_url_rule("/events", "events", self._events)
        self.app.add_url_rule("/actionlog", "actionlog", self._actionlog)
        bus.on("*", self._fanout)

    def _page(self):
        # Re-read each request so frontend edits show up without a restart.
        return Response(PAGE_PATH.read_text(), mimetype="text/html",
                        headers={"Cache-Control": "no-store"})

    def _action(self):
        body = request.get_json(force=True, silent=True) or {}
        name, value = body.get("action"), body.get("value")
        handler = self.handlers.get(name)
        if not handler:
            actionlog.log("dashboard_action", action=name, value=value,
                          result="unknown action")
            return ("unknown action", 404)
        state = {k: self.bus.last.get(k) for k in STATE_KEYS if k in self.bus.last}
        error = None
        try:
            result = handler(value)
        except Exception as exc:      # log it, then let Flask report the 500
            actionlog.log("dashboard_action", action=name, value=value,
                          state=state, error=repr(exc))
            raise
        actionlog.log("dashboard_action", action=name, value=value, state=state,
                      result=result if result is not None else "ok", error=error)
        return ("ok", 200)

    def _actionlog(self):
        n = request.args.get("n", 100, type=int)
        entries = actionlog.recent(n)
        if request.args.get("format") == "json":
            return Response(json.dumps(entries), mimetype="application/json")
        return Response("\n".join(actionlog.summary(e) for e in entries) + "\n",
                        mimetype="text/plain")

    def _fanout(self, topic, value):
        dead = []
        for q in self._clients:
            try:
                q.put_nowait({"topic": topic, "value": value})
            except queue.Full:
                dead.append(q)
        for q in dead:
            self._clients.remove(q)

    def _events(self):
        q = queue.Queue(maxsize=100)
        self._clients.append(q)
        # replay last known value of every widget so a fresh page isn't blank
        for topic, value in list(self.bus.last.items()):
            q.put_nowait({"topic": topic, "value": value})

        def stream():
            try:
                while True:
                    yield f"data: {json.dumps(q.get())}\n\n"
            finally:
                if q in self._clients:
                    self._clients.remove(q)

        return Response(stream(), mimetype="text/event-stream")

    def run(self):
        self.app.run(host=self.host, port=self.port, threaded=True)
