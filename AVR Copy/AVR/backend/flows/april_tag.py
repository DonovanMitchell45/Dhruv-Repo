"""Tab: "April Tag Scanner".

The scanning logic is copied from "Code for April Tag/.../AVR/backend/flows/april_tag_scanner.py"
(the 2026 scanner):
  * the same tag-id -> colour table (its game_config.ROUTE_CHECKPOINTS)
  * the same "get detections" rules (no tag / several tags / one tag)
  * the same "avoid repeat messages": the LED is only touched when the colour CHANGES
  * the same switch-off behaviour: the remembered colour is reset, the LED is turned off,
    and the status reads "off"
Not copied: its Phase 1 route-progress / autonomous-flight hooks (this dashboard has no
autonomous route).

HOW LONG THE LED STAYS ON (this dashboard's rule, not the other project's):
  * the FIRST time a tag is scanned its colour lights the LED for LED_SECONDS (1 s) and the
    LED then goes off - even if the tag stays in view;
  * a NEW colour switches the LED immediately and gets its own LED_SECONDS;
  * the same tag staying in view does nothing more;
  * once no tag has been seen for ABSENT_RESET_S (0.5 s) that tag counts as new again, so
    scanning it a second time lights it for another second. A one-frame flicker doesn't
    count as "gone", so a shaky camera can't keep restarting the second.

Where the tags come from: normally THIS LAPTOP finds them in the camera pictures
(flows/vision_pipeline.py, OpenCV) and calls on_apriltag(). If that isn't running
(OpenCV not installed, AVR_VISION=0, or no result for 3 s) the drone's own
/apriltag_detections feed is used instead, so there is always one source, never two
fighting over the LED.

The dashboard is unchanged: the "Enable April Tag Scanning" box and the
"April Tag Detected" line.
"""
import threading
import time

LED_SECONDS = 1.0         # a scanned tag lights the LED this long, then it goes off
ABSENT_RESET_S = 0.5      # no tag for this long = the next sighting is a new scan

# ID -> LED colour: the other project's ROUTE_CHECKPOINTS (also the Dexi table)
APRILTAG_ID_TO_COLOR = {
    0: "yellow", 1: "red", 2: "green", 3: "blue",
    4: "purple", 5: "orange", 6: "magenta",
}
ID_TO_COLOR = APRILTAG_ID_TO_COLOR        # old name, kept for anything that imports it
MESSAGE_TYPE = "apriltag_msgs/msg/AprilTagDetectionArray"


def tag_ids(payload):
    return [d.get("id") for d in ((payload or {}).get("detections", []) or [])]


def apriltag_detections(payload):
    """Port of the AprilTag "get detections" function node -> (status, color)."""
    detections = (payload or {}).get("detections", []) or []
    if len(detections) > 1:
        return "multiple april tags detected", "black"
    if len(detections) == 1:
        color = APRILTAG_ID_TO_COLOR.get(detections[0].get("id"), "black")
        return color, color
    return "no april tags detected", "black"


get_detections = apriltag_detections      # old name


class AprilTagScanner:
    name = "April Tag Scanner"

    def __init__(self, ctx, ros, flash_led):
        self.ctx = ctx
        self.ros = ros
        self.flash_led = flash_led
        # the other project starts with scanning on; here it follows the dashboard's tick box (off)
        ctx.set("aprilTagToggle", False)
        ctx.set("previousAprilTagColor", "black")
        self.vision = None                 # set in main.build: the laptop-side detector
        self._last_ids = None
        self._lock = threading.RLock()
        self._timer = None                 # turns the LED off LED_SECONDS after a scan
        self._token = 0                    # lets a stale timer recognise it was replaced
        self._lit = False                  # the LED is on because of a scan
        self._absent_since = None          # when "no tag" began (monotonic seconds)
        self._clock = time.monotonic

    @property
    def enabled(self):
        return bool(self.ctx.get("aprilTagToggle"))

    def start(self):
        self.ros.subscribe("/apriltag_detections", self._on_drone_tags, message_type=MESSAGE_TYPE)

    # -- dashboard entry points -----------------------------------------
    def set_apriltag_enabled(self, on):
        enabled = bool(on)
        was = self.enabled
        self.ctx.set("aprilTagToggle", enabled)
        self.ctx.bus.emit("apriltag_enabled", enabled)
        if enabled == was:
            return
        print(f"[april] scanning {'ON' if enabled else 'OFF'}")
        if enabled:
            return
        self.ctx.set("previousAprilTagColor", "black")
        self._absent_since = None
        if self._cancel_led_timer():                  # still lit: switch it off now
            self.flash_led.flash("off")
            print("[april] LED off (scanning switched off)")
        self.ctx.bus.emit("apriltag_status", "off")

    set_enabled = set_apriltag_enabled     # the name main.py's handler already uses

    # -- tag sources -------------------------------------------------------
    def _on_drone_tags(self, payload):
        """The drone's own detections: only used when the laptop isn't producing any."""
        if self.vision is not None and self.vision.fresh:
            return
        self.on_apriltag(payload)

    def on_apriltag(self, payload):
        if not self.enabled:
            return
        ids = tag_ids(payload)
        if ids != self._last_ids:           # log what the camera sees, once per change
            self._last_ids = ids
            print(f"[april] tags in view: {ids}")
        status, color = apriltag_detections(payload)
        self.ctx.bus.emit("apriltag_status", status)
        previous = self.ctx.get("previousAprilTagColor")
        now = self._clock()
        if color == "black":                # no tag / several tags / a tag that isn't in the table
            if self._absent_since is None:
                self._absent_since = now
            elif now - self._absent_since >= ABSENT_RESET_S and previous != "black":
                self.ctx.set("previousAprilTagColor", "black")   # gone: scanning it again counts as new
            return                          # the LED is switched off by its own 1 s timer
        self._absent_since = None
        if color != previous:               # "avoid repeat messages": only a new colour does anything
            self.ctx.set("previousAprilTagColor", color)
            self._light(color)
            print(f"[april] LED {color} for {LED_SECONDS:g} s ({status})")

    # -- the LED: lit for LED_SECONDS per scan ------------------------------------
    def _light(self, color):
        """Light the LED in `color` and start LED_SECONDS. A new colour calls this again, which
        switches at once and restarts the timer. (Flash LED New's colour/on state is shared
        with the manual flash buttons, so this overrides them while a scan is lit.)"""
        with self._lock:
            self._token += 1
            token = self._token
            if self._timer is not None:
                self._timer.cancel()
            self.flash_led.flash(color)
            self._lit = True
            self._timer = threading.Timer(LED_SECONDS, self._expire, args=(token,))
            self._timer.daemon = True
            self._timer.start()

    def _expire(self, token):
        with self._lock:
            if token != self._token or not self._lit:
                return                      # a newer colour took over, or scanning was switched off
            self._lit = False
            self._timer = None
            self.flash_led.flash("off")
        print(f"[april] LED off ({LED_SECONDS:g} s is up)")

    def _cancel_led_timer(self):
        """Stop the timer. True if the LED was still lit by a scan."""
        with self._lock:
            self._token += 1
            if self._timer is not None:
                self._timer.cancel()
                self._timer = None
            lit, self._lit = self._lit, False
            return lit
