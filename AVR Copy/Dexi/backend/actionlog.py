"""Operator action log: every dashboard click and every command that leaves the backend.

One JSON object per line in  <DEXI_LOG_DIR or Dexi/logs>/actions-YYYYMMDD.jsonl,
plus the last 500 entries in memory (served at /actionlog and shown on the dashboard).

Entry kinds:
  dashboard_action        a button/switch the operator used (+ result and a state snapshot)
  ros_service_request     a service call put on rosbridge (sent=false if the bridge is down)
  ros_service_response    the answer (or error) for that call, with seconds elapsed
  ros_publish             a flight command published on /dexi/offboard_manager (emergency land)
  note                    free-form text, e.g. what happened on the real drone

After a test flight, add what you observed with:  py Dexi/backend/actionlog.py "forward moved only 20cm"
"""
import json
import os
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

_lock = threading.Lock()
_recent = deque(maxlen=500)
_t0 = time.time()
DEFAULT_DIR = Path(__file__).resolve().parent.parent / "logs"


def log_dir():
    return Path(os.environ.get("DEXI_LOG_DIR") or DEFAULT_DIR)


def log_path():
    return log_dir() / f"actions-{datetime.now():%Y%m%d}.jsonl"


def log(kind, **fields):
    entry = {"ts": datetime.now().isoformat(timespec="milliseconds"),
             "t": round(time.time() - _t0, 3), "kind": kind, **fields}
    line = json.dumps(entry, default=str)
    with _lock:
        _recent.append(entry)
        try:
            log_dir().mkdir(parents=True, exist_ok=True)
            with open(log_path(), "a", encoding="utf-8") as f:
                f.write(line + "\n")
        except OSError as exc:      # logging must never break flight code
            print(f"[actionlog] cannot write {log_path()}: {exc}")
    return entry


def recent(n=100):
    with _lock:
        return list(_recent)[-n:]


def summary(entry):
    """One readable line for the dashboard panel."""
    k = entry["kind"]
    if k == "dashboard_action":
        extra = f" = {entry['value']}" if entry.get("value") is not None else ""
        err = f"  ERROR {entry['error']}" if entry.get("error") else ""
        st = (entry.get("state") or {}).get("live_mission_status", "")
        return f"{entry['ts'][11:23]}  CLICK {entry['action']}{extra} -> {entry.get('result')}{err}  [{st}]"
    if k == "ros_service_request":
        r = entry.get("request") or {}
        what = r.get("command") or json.dumps(r)
        par = f" {r['parameter']}" if "parameter" in r else ""
        return f"{entry['ts'][11:23]}    -> {entry['service']} {what}{par}  sent={entry['sent']}"
    if k == "ros_service_response":
        return f"{entry['ts'][11:23]}    <- {entry['service']} {json.dumps(entry.get('response'), default=str)} ({entry.get('seconds')}s)"
    if k == "ros_publish":
        return f"{entry['ts'][11:23]}    -> publish {entry['topic']} {json.dumps(entry.get('message'))}"
    return f"{entry['ts'][11:23]}  NOTE {entry.get('text', '')}"


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
    else:
        log("note", text=" ".join(sys.argv[1:]))
        print(f"noted in {log_path()}")
