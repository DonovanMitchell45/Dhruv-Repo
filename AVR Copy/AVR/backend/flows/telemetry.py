"""Tab: "Telemetry UI" (flows.json id 830a2cf8f20b76fc).

Live camera feed to the dashboard. The battery nodes are disabled in flows.json
(`"d": true`); BATTERY keeps that off by default.

CAMERA = ONE PICTURE PER SECOND, NEVER AN OLD ONE.
  * ONE subscription to the camera, kept open, at most 1 picture per CAMERA_PERIOD_S
    (rosbridge's default queue, as the original code - queue_length=1 stalled the real
    drone). At ~5 KB a picture that is ~5 KB/s - nothing for the Wi-Fi.
    (NOT subscribe/unsubscribe per picture: tried 2026-11-13 - on the real drone each
    subscribe makes the Pi set up a new camera connection, and after 4 pictures they
    stopped arriving although the link was fine.)
  * A picture that arrives already more than MAX_AGE_S late is still SHOWN (labelled with
    how late it is - better than a frozen screen) but NOT given to the April tag scanner,
    so a tag is never acted on from an old picture.
  * Pictures stop while the link is up for STUCK_S: subscribe again - first after
    RESUBSCRIBE_EVERY_S, then waiting twice as long each time (up to RESUBSCRIBE_MAX_S)
    while the drone stays silent, so a struggling Pi isn't loaded further. Back to the
    short wait as soon as pictures come. (After a Wi-Fi drop roslibpy re-subscribes itself.)
  * The dashboard line under the picture says how big the last picture was and how old
    the picture on screen is, so a Wi-Fi problem shows up as "picture on screen is 12 s
    old", not as a mysteriously frozen picture.

The drone's clock isn't the laptop's, so a picture's age is measured against the quickest
delivery seen lately (see _Freshness).
"""
from collections import deque
import json
import math
import threading
import time

CAMERA_TOPIC = "/cam0/image_raw/compressed"
CAMERA_TYPE = "sensor_msgs/msg/CompressedImage"
CAMERA_PERIOD_S = 1.0     # one picture per this many seconds
MAX_AGE_S = 3.0           # a picture this much later than the quickest delivery is thrown away
STUCK_S = 5.0             # link up but no picture this long: subscribe again...
RESUBSCRIBE_EVERY_S = 10.0  # ...but never more often than this
RESUBSCRIBE_MAX_S = 60.0    # longest wait between re-subscribes while the drone stays silent
LOG_STATS_EVERY_S = 30.0  # also write the camera line to the run log this often


def stamp_seconds(payload):
    st = ((payload or {}).get("header") or {}).get("stamp") or {}
    sec = st.get("sec", st.get("secs"))
    if sec is None:
        return None
    return sec + (st.get("nanosec", st.get("nsecs", 0)) or 0) / 1e9


class _Freshness:
    """How old a picture was when it arrived, without the drone and laptop clocks agreeing.

    arrival(laptop clock) - stamp(drone clock) = clock difference + travel time. The
    smallest value seen (over the last `keep` on-time pictures) is the clock difference
    (+ the quickest travel time), so the excess over it is how much longer than the
    quickest this picture took to arrive.

    A queue on the Wi-Fi makes each picture only a little later than the one before, so
    late pictures are NOT added to the baseline (it would creep up with the queue). The
    drone's clock jumping (the Pi has no clock battery) is different: a sudden change of
    more than CLOCK_JUMP_S from one picture to the next - then start over."""

    CLOCK_JUMP_S = 30.0

    def __init__(self, keep=300):
        self._recent = deque(maxlen=keep)
        self._last_d = None

    def age(self, stamp, now_wall):
        """Excess age of this picture in seconds (0 for the quickest), or None if unstamped."""
        if stamp is None:
            return None
        d = now_wall - stamp
        return max(0.0, d - min(self._recent)) if self._recent else 0.0

    def accept(self, stamp, now_wall, max_age):
        if stamp is None:
            return True
        d = now_wall - stamp
        if self._last_d is not None and abs(d - self._last_d) > self.CLOCK_JUMP_S:
            self._recent.clear()             # the drone's clock jumped: start over
        self._last_d = d
        if self._recent and d - min(self._recent) > max_age:
            return False                     # late: shown, not scanned, not in the baseline
        self._recent.append(d)
        return True


def convert_to_timestamp(payload):
    """Port of the "Convert to timestamp" function node."""
    raw = float(payload["time_remaining_s"])
    hours = math.floor(raw / 3600)
    raw %= 3600
    minutes = math.floor(raw / 60)
    raw %= 60
    seconds = round(raw)
    return f"{hours} hrs, {minutes} min, {seconds} sec"


class TelemetryUI:
    name = "Telemetry UI"
    BATTERY = False  # disabled in flows.json

    def __init__(self, ctx, ros, clock=time.monotonic):
        self.ctx = ctx
        self.ros = ros
        ctx.set("awaitingFreezeFrame", False)
        self.frame_sink = None     # main.build: the April tag vision pipeline's submit()
        self._clock = clock
        self._stop = threading.Event()
        self._fresh = _Freshness()
        self.pictures = 0           # pictures shown
        self.ignored_old = 0        # pictures thrown away for arriving too late
        self.resubscribes = 0       # times the camera had to be subscribed again
        self.last_kb = None         # size of the last picture
        self.last_delay_s = None    # how much slower than the quickest delivery it was
        self.last_picture_at = None # when the picture on screen arrived
        self._subscribed_at = None
        self._resub_wait = RESUBSCRIBE_EVERY_S
        self.last_late = False      # the picture on screen arrived over MAX_AGE_S late
        self._logged_at = clock()

    def start(self):
        self._subscribe_camera()
        if self.BATTERY:
            self.ros.subscribe("/dexi/battery_state", self._on_battery,
                               message_type="std_msgs/msg/String")
        threading.Thread(target=self._watch, daemon=True, name="camera").start()

    def stop(self):
        self._stop.set()

    def capture(self):
        """Dashboard "Capture photo": the next picture is also shown as a freeze frame."""
        self.ctx.set("awaitingFreezeFrame", True)

    # -- camera ----------------------------------------------------------------
    def _subscribe_camera(self):
        self.ros.subscribe(CAMERA_TOPIC, self._on_picture, message_type=CAMERA_TYPE,
                           throttle_rate=int(CAMERA_PERIOD_S * 1000), newest_only=True)
        self._subscribed_at = self._clock()

    def _on_picture(self, payload):
        stamp = stamp_seconds(payload)
        now_wall = time.time()
        late = not self._fresh.accept(stamp, now_wall, MAX_AGE_S)
        if late:
            self.ignored_old += 1
            if self.ignored_old == 1 or self.ignored_old % 10 == 0:
                print(f"[camera] a picture arrived over {MAX_AGE_S:g} s late - shown, but not "
                      f"scanned for tags ({self.ignored_old} so far): the drone or Wi-Fi is "
                      f"holding pictures up")
        self.last_delay_s = self._fresh.age(stamp, now_wall)
        self.last_late = late
        self._resub_wait = RESUBSCRIBE_EVERY_S          # pictures are coming again
        self._on_frame(payload, scan=not late)

    def _on_frame(self, payload, scan=True):
        # change node: msg.payload = msg.payload.data  (base64 jpeg)
        data = (payload or {}).get("data")
        if not data:
            return
        self.pictures += 1
        self.last_kb = len(data) * 3 / 4 / 1024        # base64 -> JPEG bytes
        self.last_picture_at = self._clock()
        if scan and self.frame_sink is not None:   # a copy goes to tag detection (only when scanning)
            self.frame_sink(data)
        uri = f"data:image/jpeg;base64,{data}"
        self.ctx.bus.emit("camera_frame", uri)   # display unchanged
        if self.ctx.get("awaitingFreezeFrame"):  # "Capture photo" was pressed: keep this one
            self.ctx.set("awaitingFreezeFrame", False)
            self.ctx.bus.emit("camera_freeze", uri)

    def _watch(self):
        while not self._stop.wait(1.0):
            try:
                self.tick()
            except Exception as exc:          # never let the watchdog die
                print(f"[camera] {type(exc).__name__}: {exc}")

    def tick(self):
        """Once a second: re-subscribe if pictures stopped, update the dashboard line."""
        now = self._clock()
        if self.ros.connected:
            last = max(self.last_picture_at or 0.0, self._subscribed_at or 0.0)
            if now - last >= STUCK_S and now - (self._subscribed_at or 0.0) >= self._resub_wait:
                self.resubscribes += 1
                print(f"[camera] no picture for {now - (self.last_picture_at or self._subscribed_at):.0f} s "
                      f"while the drone is connected - subscribing again ({self.resubscribes}; "
                      f"next try in {min(self._resub_wait * 2, RESUBSCRIBE_MAX_S):.0f} s if still nothing)")
                self.ros.unsubscribe(CAMERA_TOPIC)
                self._subscribe_camera()
                self._resub_wait = min(self._resub_wait * 2, RESUBSCRIBE_MAX_S)
        self._show_stats(now)

    def _show_stats(self, now):
        if not self.ros.connected:
            text = "camera: drone not connected"
        elif self.last_picture_at is None:
            text = "camera: waiting for the first picture"
        else:
            age = now - self.last_picture_at
            delay = "" if self.last_delay_s is None else f" (+{self.last_delay_s:.2f} s Wi-Fi delay)"
            if self.last_late:
                delay += " - TOO LATE, not scanned for tags"
            text = (f"camera: 1 picture every {CAMERA_PERIOD_S:g} s · last one {self.last_kb:.0f} KB"
                    f"{delay} · picture on screen is {age:.0f} s old")
            if age > CAMERA_PERIOD_S + STUCK_S:
                text += " - the drone isn't sending pictures (drone frozen / rebooting, or Wi-Fi)"
        self.ctx.bus.emit("camera_stats", text)
        if now - self._logged_at >= LOG_STATS_EVERY_S:
            self._logged_at = now
            print(f"[camera] {text} ({self.pictures} pictures, {self.ignored_old} too late, "
                  f"{self.resubscribes} re-subscribes)")

    def _on_battery(self, payload):
        body = payload.get("data", payload)
        if isinstance(body, str):
            try:
                body = json.loads(body)
            except ValueError:
                return
        if "voltage_v" in body:
            self.ctx.bus.emit("battery_voltage", body["voltage_v"])
        if "time_remaining_s" in body:
            self.ctx.bus.emit("battery_flight_time", convert_to_timestamp(body))
