"""Run log: one timestamped file per backend run, in backend/logs/.

Everything the backend prints (the existing [ros]/[drop]/[hw] lines and the
extra [ui]/[servo]/[link]/[bus] lines) still shows in the console and is also
written to the file, each line stamped with the time, so a run can be checked
afterwards: did the drone link come up, did each servo command reach the drone.
"""
import logging
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

LOG_DIR = Path(__file__).resolve().parent / "logs"
BUS_SKIP = {"camera_frame",        # far too big / frequent to log
            "camera_stats"}        # every second; telemetry.py logs it every 30 s itself
BUS_MIN_INTERVAL_S = 2.0           # log a changing bus topic at most this often


class _Tee:
    """Stand-in for stdout/stderr: console unchanged, file gets stamped lines."""

    def __init__(self, console, file, lock):
        self.console = console
        self.file = file
        self.lock = lock
        self._local = threading.local()   # per-thread partial line, so lines don't merge

    def write(self, s):
        try:
            self.console.write(s)
        except Exception:
            pass
        with self.lock:
            partial = getattr(self._local, "partial", "") + s
            *lines, self._local.partial = partial.split("\n")
            for line in lines:
                if line.strip():
                    self.file.write(f"{datetime.now():%H:%M:%S.%f}"[:-3] + f"  {line}\n")
            if lines:
                self.file.flush()
        return len(s)

    def flush(self):
        try:
            self.console.flush()
        except Exception:
            pass

    def isatty(self):
        return False


def setup():
    """Start logging this run. Returns the log file path."""
    LOG_DIR.mkdir(exist_ok=True)
    path = LOG_DIR / f"avr_{datetime.now():%Y-%m-%d_%H-%M-%S}.log"
    f = open(path, "w", encoding="utf-8", buffering=1)
    lock = threading.Lock()
    sys.stdout = _Tee(sys.__stdout__, f, lock)
    sys.stderr = _Tee(sys.__stderr__, f, lock)
    # Flask prints a line per HTTP request; [ui] lines already cover the buttons.
    # Drop just those, keeping "Running on http://..." and any errors.
    logging.getLogger("werkzeug").addFilter(lambda r: "HTTP/1." not in r.getMessage())
    return path


def watch_bus(bus):
    """Log every dashboard value that changes (rate-limited per topic)."""
    last_val, last_time = {}, {}

    def on_event(topic, value):
        if topic in BUS_SKIP or last_val.get(topic) == value:
            return
        now = time.monotonic()
        if now - last_time.get(topic, -BUS_MIN_INTERVAL_S) < BUS_MIN_INTERVAL_S:
            return
        last_val[topic], last_time[topic] = value, now
        print(f"[bus] {topic} = {value!r}")

    bus.on("*", on_event)
