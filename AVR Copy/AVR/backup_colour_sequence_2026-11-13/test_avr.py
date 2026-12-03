"""Self-checks for the ported logic. Run: python test_avr.py  (no framework)."""
import time

from context import Bus, FlowContext
from dexi import led_ring_color, servo_control, write_gpio
from flows.april_tag import AprilTagScanner, get_detections
from flows.color_dropper import ColorDropper, pick_slot, switch_pos, SLOT_ANGLES, slot_angle
from flows.container_pusher import ContainerPusher, threshold
from flows.flash_led import FlashLed
from flows.led_demo import LedDemo
from flows.servo_control import ServoControl
from flows.telemetry import convert_to_timestamp


class FakeDexi:
    def __init__(self):
        self.calls = []

    def led_color(self, c):
        self.calls.append(("led", c))

    def servo(self, pin, angle, errback=None, log=True, callback=None):
        self.calls.append(("servo", pin, angle))
        self.errback = errback
        self.callback = callback

    def gpio(self, pin, state):
        self.calls.append(("gpio", pin, state))


class FakeRos:
    def __init__(self):
        self.subs = {}

    def subscribe(self, name, cb, message_type=""):
        self.subs[name] = cb

    def call_dexi(self, payload, cb=None):
        pass


def ctx():
    return FlowContext(Bus())


# -- get detections ----------------------------------------------------------
assert get_detections({"detections": []}) == ("no april tags detected", "black")
# the other project's table: 0 yellow 1 red 2 green 3 blue 4 purple 5 orange 6 magenta
for tag, colour in enumerate(("yellow", "red", "green", "blue", "purple", "orange", "magenta")):
    assert get_detections({"detections": [{"id": tag}]}) == (colour, colour), tag
assert get_detections({"detections": [{"id": 1}, {"id": 2}]}) == ("multiple april tags detected", "black")
assert get_detections({"detections": [{"id": 9}]}) == ("black", "black")      # not in the table (as in the other project)
assert get_detections(None) == ("no april tags detected", "black")

# -- threshold -------------------------------------------------------------
assert threshold({"aux6": 0.9}) is False
assert threshold({"aux6": 0.1}) is True
assert threshold({"aux6": 0.5}) is None
assert threshold({}) is None

# -- timestamp -----------------------------------------------------------
assert convert_to_timestamp({"time_remaining_s": 3661}) == "1 hrs, 1 min, 1 sec"
assert convert_to_timestamp({"time_remaining_s": 0}) == "0 hrs, 0 min, 0 sec"

# -- dexi request builders ------------------------------------------------
assert led_ring_color("teal")["serviceRequest"] == {"color": "teal"}
assert servo_control("2", "130")["serviceRequest"] == {"pin": 2, "angle": 130}
assert write_gpio(4, "true")["serviceRequest"] == {"pin": 4, "state": True}

# -- LED demo ----------------------------------------------------------
d = FakeDexi()
LedDemo(ctx(), d).action("led_demo_teal")
assert d.calls == [("led", "teal")], d.calls

# -- container pusher: debounce + both servos --------------------------------
d = FakeDexi()
cp = ContainerPusher(ctx(), d, FakeRos())
cp.set_extended(True)
cp.set_extended(True)            # no state change -> ignored
cp.set_extended(False)
assert d.calls == [("servo", 1, 130), ("servo", 2, 130),
                   ("servo", 1, 45), ("servo", 2, 45)], d.calls

# -- flash controller: flashes while on, stops when off --------------------
d = FakeDexi()
fl = FlashLed(ctx(), d)
fl.start()
fl.set_color_toggle("blue", True)
fl.set_period(20)
time.sleep(0.15)
fl.master_off()
time.sleep(0.05)
assert ("led", "blue") in d.calls, d.calls
assert d.calls[-1] == ("led", "black"), d.calls
before = len(d.calls)
time.sleep(0.1)
assert len(d.calls) == before, "flashing should stop after master_off"
fl.stop()

# -- april tag scanner: only drives flash when enabled --------------------
class SpyFlash:
    def __init__(self):
        self.seen = []

    def flash(self, c):
        self.seen.append(c)


import flows.april_tag as atmod
atmod.LED_SECONDS, atmod.ABSENT_RESET_S = 0.25, 0.2     # the real rule is 1 s / 0.5 s; shortened to keep the test quick


class TimedFlash:
    def __init__(self):
        self.seen, self.times = [], []

    def flash(self, c):
        self.seen.append(c)
        self.times.append(time.monotonic())


def watch(sc, ids, seconds):
    """Send the same sighting every 50 ms for `seconds` (a tag sitting in front of the camera)."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        sc.on_apriltag({"detections": [{"id": i} for i in ids]})
        time.sleep(0.05)


def scanner(on=True):
    tf = TimedFlash()
    sc = AprilTagScanner(ctx(), FakeRos(), tf)
    if on:
        sc.set_enabled(True)
    return sc, tf


fr = FakeRos(); sc0 = AprilTagScanner(ctx(), fr, TimedFlash()); sc0.start()
assert "/apriltag_detections" in fr.subs                  # the drone's own feed is subscribed

# scanning off: the status shows, the LED is never touched
sc, tf = scanner(on=False)
watch(sc, [1], 0.3)
assert tf.seen == [] and sc.ctx.get("previousAprilTagColor") == "black"

# 1. the FIRST scan lights the LED once, for LED_SECONDS, then it goes off - tag still in view
sc, tf = scanner()
watch(sc, [3], 0.8)                                       # a tag sits in view for 0.8 s
assert tf.seen == ["blue", "off"], tf.seen
assert 0.2 <= tf.times[1] - tf.times[0] <= 0.4, tf.times[1] - tf.times[0]    # ~LED_SECONDS
watch(sc, [3], 0.4)                                       # ...and it stays off while the tag stays there
assert tf.seen == ["blue", "off"], tf.seen

# 2. a NEW colour switches immediately and gets its own full LED_SECONDS (one off, after the last)
sc, tf = scanner()
watch(sc, [4], 0.12)
watch(sc, [0], 0.05)                                      # purple was still lit: yellow takes over at once
assert tf.seen == ["purple", "yellow"], tf.seen
assert tf.times[1] - tf.times[0] < 0.2, "switch should be immediate"
time.sleep(0.45)
assert tf.seen == ["purple", "yellow", "off"], tf.seen
assert 0.2 <= tf.times[2] - tf.times[1] <= 0.4, tf.times[2] - tf.times[1]   # yellow had its own full window

# 3. a one-frame flicker is not "gone": it doesn't restart the second
sc, tf = scanner()
watch(sc, [1], 0.1); watch(sc, [], 0.05); watch(sc, [1], 0.4)
assert tf.seen == ["red", "off"], tf.seen

# 4. gone before the second is up: the LED still runs its full second, then off
sc, tf = scanner()
watch(sc, [1], 0.05); watch(sc, [], 0.1)
assert tf.seen == ["red"], tf.seen                        # not cut short
time.sleep(0.3)
assert tf.seen == ["red", "off"], tf.seen

# 5. the tag leaves for longer than ABSENT_RESET_S and comes back: that is a new scan
sc, tf = scanner()
watch(sc, [1], 0.1); watch(sc, [], 0.5); watch(sc, [1], 0.1)
assert tf.seen == ["red", "off", "red"], tf.seen
time.sleep(0.4)
assert tf.seen == ["red", "off", "red", "off"], tf.seen

# 6. no tag, several tags, a tag that isn't in the table: nothing lights
sc, tf = scanner()
watch(sc, [], 0.1); watch(sc, [1, 2], 0.1); watch(sc, [9], 0.1)
assert tf.seen == [], tf.seen
assert sc.ctx.bus.last["apriltag_status"] == "black"      # (the other project's wording for an unknown id)

# 7. switching scanning off while lit: LED off at once, the timer cancelled (no second "off")
sc, tf = scanner()
watch(sc, [2], 0.1)
sc.set_enabled(False)
assert tf.seen == ["green", "off"] and sc.ctx.bus.last["apriltag_status"] == "off", tf.seen
time.sleep(0.4)
assert tf.seen == ["green", "off"], tf.seen
sc.on_apriltag({"detections": [{"id": 1}]})               # ignored while off
assert tf.seen == ["green", "off"]
sc.set_enabled(False)                                     # already off: nothing more
assert tf.seen == ["green", "off"]
sc.set_enabled(True)
watch(sc, [2], 0.1)                                       # the colour it had before counts as new again
assert tf.seen == ["green", "off", "green"], tf.seen
sc.set_enabled(False)

# 8. switching it off after the second is already up sends nothing extra
sc, tf = scanner()
watch(sc, [5], 0.5)
assert tf.seen == ["orange", "off"]
sc.set_enabled(False)
assert tf.seen == ["orange", "off"], tf.seen

# two sources, one at a time: the laptop's detections win while they are fresh, else the drone's feed
class FakeVision:
    fresh = True
sc2, tf2 = scanner(); sc2.vision = FakeVision()
sc2._on_drone_tags({"detections": [{"id": 1}]})           # laptop vision is working: drone feed ignored
assert tf2.seen == []
FakeVision.fresh = False
sc2._on_drone_tags({"detections": [{"id": 1}]})           # laptop vision stalled: drone feed takes over
assert tf2.seen == ["red"], tf2.seen
sc2.set_enabled(False)

print("PASS: all self-checks")

# -- color dropper -----------------------------------------------------------
assert SLOT_ANGLES == {1: 0, 2: 120, 3: 240}
assert [slot_angle(n) for n in (1, 2, 3)] == [0, 120, 240]
assert [switch_pos(v) for v in (1, -1, 0, None)] == ["up", "down", "middle", None]
assert pick_slot("up", "middle") == 1 and pick_slot("down", "middle") == 2
assert pick_slot("middle", "up") == 3 and pick_slot("middle", "middle") is None
assert pick_slot("middle", "down") is None


class FakeServo:
    def __init__(self):
        self.moves = []

    def move(self, a):
        self.moves.append(a)

    def stop(self):
        pass


from flows import color_dropper as cd
servo = FakeServo()
d = ColorDropper(ctx(), FakeRos(), servo)
R, L = cd.RIGHT_AUX, cd.LEFT_AUX
d._on_rc({R: 0, L: 0})            # controller connects: calibrate to home (0)
d._on_rc({R: 1, L: 0})            # right up -> 0
d._on_rc({R: 1, L: 0})            # repeat: no re-move
d._on_rc({R: 0, L: 0})            # right to middle: stays put
d._on_rc({R: -1, L: 0})           # right down -> 120
d._on_rc({R: 0, L: 1})            # left up -> 240
d._on_rc({R: 0, L: 0})            # left back to middle: stays put
assert servo.moves == [0, 0, 120, 240], servo.moves

# -- servo control ------------------------------------------------------------
# The sections below were written when the origin was 0 deg; they test step /
# limit / offline / rejection logic (and the now-disabled controller switch),
# which doesn't depend on the origin. The Green/Blue/continuous tests at the
# end use the real origin (START_ANGLE_DEG = 90).
import flows.servo_control as svmod
REAL_START = svmod.START_ANGLE_DEG
svmod.START_ANGLE_DEG = 0
svmod.LEFT_IS_BIGGER_ANGLE = False   # the older sections below assume left = smaller angle

class LinkRos:
    connected = False


fd = FakeDexi()
sc = ServoControl(ctx(), fd, LinkRos())
notes = []
sc.ctx.bus.on("servo_note", lambda t, v: notes.append(v))
sc.nudge(+1); sc.toggle()                     # drone offline: nothing sent, angle unchanged
assert fd.calls == [] and sc.ctx.get("servo_angle") == 0, fd.calls
assert notes[-1].startswith("Not moved - drone not connected"), notes
LinkRos.connected = True
sc.nudge(+1); sc.nudge(+1); sc.nudge(-1)      # 30, 60, 30
sc.toggle()                                   # back to origin: 0
sc.toggle()                                   # already home: stays 0
for _ in range(30):
    sc.nudge(-1)                              # clamps at 0
sc.nudge(+1)                                  # 30
assert [c[2] for c in fd.calls] == [30, 60, 30, 0, 0] + [0] * 30 + [30], fd.calls
assert all(c[:2] == ("servo", 0) for c in fd.calls)
assert sc.ctx.get("servo_angle") == 30
for _ in range(30):
    sc.nudge(+1)
assert sc.ctx.get("servo_angle") == 360       # clamps at 360
assert [c[2] for c in fd.calls][-30:-18] == list(range(60, 361, 30)) + [360], fd.calls[-30:]
assert notes[-1] == "Sent 360° - waiting for the drone to answer...", notes[-1]   # not "done" yet
fd.callback({"success": True})
assert notes[-1].startswith("Drone accepted 360°"), notes[-1]
svmod.REPLY_TIMEOUT_S = 0.2
sc.nudge(+1)                                  # sent, and the drone never answers
time.sleep(0.4)
assert notes[-1].startswith("No answer from the drone for the move to 360°"), notes[-1]
sc.nudge(+1); fd.callback({"success": True}); time.sleep(0.4)
assert notes[-1].startswith("Drone accepted"), notes[-1]       # answered in time: no warning
svmod.REPLY_TIMEOUT_S = 2.0
sc.nudge(-1)                                  # 330
fd.errback("angle out of range")              # drone rejects 360 -> 330
assert sc.ctx.get("servo_angle") == 360       # display goes back to where the servo really is
assert notes[-1] == "Drone rejected the move to 330°: angle out of range", notes[-1]
LinkRos.connected = False
bus_seen = []
sc.ctx.bus.on("drone_link", lambda t, v: bus_seen.append(v))
sc.start()
time.sleep(0.2)
LinkRos.connected = True
time.sleep(1.3)
sc.stop()
assert bus_seen == ["not connected", "connected"], bus_seen

# -- switch control (SWC on the controller) -----------------------------------
from flows.switch_control import SwitchControl, SWITCH_AUX


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


LinkRos.connected = True
fd = FakeDexi()
sc = ServoControl(ctx(), fd, LinkRos())
clk = Clock()
sw = SwitchControl(sc.ctx, FakeRos(), sc, clock=clk)
rc = lambda v, **kw: sw.on_rc({SWITCH_AUX: v, **kw})
moves = lambda: [c[2] for c in fd.calls]
UP, MID, DOWN = 1.0, 0.0, -1.0

rc(DOWN)                                      # controller connects with SWC held down
assert moves() == [0]                         # -> servo to origin, held switch not a flick
rc(DOWN)
assert moves() == [0]
rc(MID); rc(DOWN); rc(DOWN); rc(MID)          # down flick (held) -> one turn right
assert moves() == [0, 60]
rc(DOWN); rc(MID); rc(DOWN); rc(MID)
assert moves() == [0, 60, 120, 180]
rc(UP); rc(MID)                               # up flick -> 60 left
assert moves()[-1] == 120 and sc.ctx.get("servo_angle") == 120
rc(UP); rc(MID); rc(UP); rc(MID)
assert moves()[-1] == 0
rc(UP); rc(MID)                               # already at 0: skipped, nothing sent
assert moves() == [0, 60, 120, 180, 120, 60, 0]
rc(DOWN); rc(UP); rc(DOWN); rc(MID)           # no center in between -> only the first counts
assert moves()[-1] == 60 and len(moves()) == 8
for v in (0.1, -0.15, 0.4, -0.45, 0.19):      # noise around center
    rc(v)
assert len(moves()) == 8
rc(DOWN, valid=False); rc(MID)                # invalid radio data ignored
assert len(moves()) == 8
for _ in range(5):                            # up to 360 in 60s, then skipped
    rc(DOWN); rc(MID)
assert moves()[-1] == 360 and sc.ctx.get("servo_angle") == 360
rc(DOWN); rc(MID)
assert len(moves()) == 13
sc.nudge(-1)                                  # dashboard Left (30) shares the same angle
assert moves()[-1] == 330
rc(UP); rc(MID)
assert moves()[-1] == 270
clk.t += 5; sw.check_link()                   # controller lost: holds
assert not sw.link_ok and moves()[-1] == 270
rc(MID)                                       # back: to origin
assert moves()[-1] == 0

# -- SWC starting off-center: nothing counts until it has been in the center -----
from flows.switch_control import WAIT_CENTER

for start in (UP, DOWN, 0.3, -0.3, 0.6, -0.6, 0.21, -0.21):
    fd = FakeDexi()
    sc = ServoControl(ctx(), fd, LinkRos())
    sw = SwitchControl(sc.ctx, FakeRos(), sc, clock=Clock())
    rc = lambda v: sw.on_rc({SWITCH_AUX: v})
    rc(start)                                     # controller connects, SWC not centered
    assert [c[2] for c in fd.calls] == [0], (start, fd.calls)          # only the go-to-origin
    assert sc.ctx.bus.last["rc_link"] == WAIT_CENTER, sc.ctx.bus.last["rc_link"]
    for v in (UP, DOWN, 0.9, -0.9, 0.3, -0.3, UP, 0.25, DOWN, -0.25):  # never inside +-0.2
        rc(v)
    assert [c[2] for c in fd.calls] == [0], (start, fd.calls)          # still nothing
    rc(MID)                                       # center once...
    assert sc.ctx.bus.last["rc_link"] == "connected"
    rc(DOWN); rc(MID); rc(DOWN); rc(MID); rc(UP); rc(MID)              # ...then flicks count
    assert [c[2] for c in fd.calls] == [0, 60, 120, 60], (start, fd.calls)

# starting centered: works straight away, no "move to center" message
fd = FakeDexi()
sc = ServoControl(ctx(), fd, LinkRos())
sw = SwitchControl(sc.ctx, FakeRos(), sc, clock=Clock())
sw.on_rc({SWITCH_AUX: 0.05})
assert sc.ctx.bus.last["rc_link"] == "connected"
sw.on_rc({SWITCH_AUX: DOWN})
assert [c[2] for c in fd.calls] == [0, 60]
print("PASS: SWC off-center start")

# -- FlySky i6S: topic discovery, unmapped SWC, real-world values ---------------
import contextlib, io
import flows.switch_control as swmod
from flows.switch_control import pick_topic, NO_AUX

T = "/fmu/out/manual_control_setpoint"
assert pick_topic([T, "/fmu/out/vehicle_status"], ["px4_msgs/msg/ManualControlSetpoint", "x"]) == (T, "px4_msgs/msg/ManualControlSetpoint")
assert pick_topic(["/px4_1/fmu/out/manual_control_setpoint"], [""])[0] == "/px4_1/fmu/out/manual_control_setpoint"
assert pick_topic(["/fmu/out/manual_control_setpoint_v1"], ["px4_msgs/msg/ManualControlSetpoint"])[0].endswith("_v1")
assert pick_topic(["/fmu/out/vehicle_status", "/cam0/image_raw"], ["a", "b"]) is None

def rig():
    fd = FakeDexi()
    sc = ServoControl(ctx(), fd, LinkRos())
    return fd, sc, SwitchControl(sc.ctx, FakeRos(), sc, clock=Clock())

# SWC not mapped: aux2 missing or NaN -> never moves, says so; once mapped, works
for empty in (None, float("nan")):
    fd, sc, sw = rig()
    for _ in range(3):
        sw.on_rc({"aux1": 0.0, SWITCH_AUX: empty})
    assert [c[2] for c in fd.calls] == [0] and sc.ctx.bus.last["rc_link"] == NO_AUX, sc.ctx.bus.last["rc_link"]
    sw.on_rc({SWITCH_AUX: DOWN})              # mapped now, but not centered yet: no move
    assert [c[2] for c in fd.calls] == [0]
    sw.on_rc({SWITCH_AUX: 0.0}); sw.on_rc({SWITCH_AUX: DOWN})
    assert [c[2] for c in fd.calls] == [0, 60]

# i6S real values: middle a bit off zero (sub-trim), endpoints below 1 (reduced EPA)
fd, sc, sw = rig()
for v in (0.04, -0.82, 0.03, -0.81, 0.05, 0.79, -0.02):
    sw.on_rc({SWITCH_AUX: v})
assert [c[2] for c in fd.calls] == [0, 60, 120, 60], fd.calls

# reversed channel: set UP_DIRECTION = +1 and up becomes right
swmod.UP_DIRECTION = +1
fd, sc, sw = rig()
for v in (MID, UP, MID, UP, MID, DOWN):
    sw.on_rc({SWITCH_AUX: v})
assert [c[2] for c in fd.calls] == [0, 60, 120, 60], fd.calls
swmod.UP_DIRECTION = -1

# aux log: flicking SWC prints all six aux values so its channel can be seen
fd, sc, sw = rig()
out = io.StringIO()
with contextlib.redirect_stdout(out):
    sw.on_rc({"aux1": 0.0, "aux2": 0.0, "aux3": -1.0})
    for _ in range(20):
        sw.on_rc({"aux1": 0.0, "aux2": 0.0, "aux3": -1.0})     # unchanged: logged once
    sw.on_rc({"aux1": 0.0, "aux2": 1.0, "aux3": -1.0})
lines = [l for l in out.getvalue().splitlines() if "aux values" in l]
assert len(lines) == 2, lines
assert "aux2=+0.00" in lines[0] and "aux2=+1.00" in lines[1] and "aux4=--" in lines[1], lines
print("PASS: FlySky i6S switch handling")

# -- funnel from the dashboard: Green / Blue / Toggle / continuous Left & Right --
svmod.START_ANGLE_DEG = REAL_START
assert REAL_START == 90
LinkRos.connected = True


class TimedDexi(FakeDexi):
    def servo(self, pin, angle, errback=None, log=True, callback=None):
        self.calls.append(("servo", pin, angle, time.monotonic()))


fd = TimedDexi()
sc = ServoControl(ctx(), fd, LinkRos())
angles = lambda: [c[2] for c in fd.calls]
assert sc.ctx.get("servo_angle") == 90               # starts in the middle
sc.green()                                            # 60 left
assert angles() == [30]
sc.toggle()                                           # straight back to start
assert angles() == [30, 90]
sc.blue()                                             # 60 right
assert angles() == [30, 90, 150]
sc.toggle()
sc.green(); sc.green()                                # 90 -> 30, then -30 is past the end: skipped
assert angles() == [30, 90, 150, 90, 30] and sc.ctx.get("servo_angle") == 30

# continuous right at 15 deg/s: ~1 s -> ~15 deg, small even steps
sc.toggle(); fd.calls.clear()
t0 = time.monotonic()
sc.sweep(+1)
assert sc.ctx.bus.last["servo_motion"].startswith("moving right")
time.sleep(1.05)
sc.sweep(+1)                                          # same button again = stop
assert sc.ctx.bus.last["servo_motion"] == "stopped"
moved = sc.ctx.get("servo_angle") - 90
assert 12 <= moved <= 18, moved                       # 15 deg/s
steps = [b[2] - a[2] for a, b in zip(fd.calls, fd.calls[1:])]
assert all(s in (2, 3, 4) for s in steps), steps      # smooth: ~3 deg every 0.2 s
n = len(fd.calls); time.sleep(0.5)
assert len(fd.calls) == n                             # really stopped

# switch direction mid-move, then Green stops it
sc.sweep(+1); time.sleep(0.45); sc.sweep(-1)
assert sc.ctx.bus.last["servo_motion"].startswith("moving left")
time.sleep(0.45)
here = sc.ctx.get("servo_angle")
sc.green()
assert sc.ctx.bus.last["servo_motion"] == "stopped"
assert sc.ctx.get("servo_angle") == here - 60
n = len(fd.calls); time.sleep(0.5)
assert len(fd.calls) == n                             # Green stopped the sweep

# continuous runs to the end and stops there by itself
svmod.SWEEP_DEG_PER_S = 300                           # fast, for the test
sc.toggle(); sc.sweep(-1); time.sleep(0.8)
assert sc.ctx.get("servo_angle") == 0 and sc.ctx.bus.last["servo_motion"] == "stopped"
assert "end of travel" in sc.ctx.bus.last["servo_note"]
svmod.SWEEP_DEG_PER_S = 15

# Toggle stops a sweep and returns to start
sc.sweep(+1); time.sleep(0.3); sc.toggle()
assert sc.ctx.get("servo_angle") == 90 and sc.ctx.bus.last["servo_motion"] == "stopped"
n = len(fd.calls); time.sleep(0.5)
assert len(fd.calls) == n

# drone link lost mid-sweep -> stops; offline -> won't start
sc.sweep(+1); time.sleep(0.3)
LinkRos.connected = False; time.sleep(0.4)
assert sc.ctx.bus.last["servo_motion"] == "stopped"
n = len(fd.calls)
sc.sweep(-1); time.sleep(0.4)
assert len(fd.calls) == n and sc.ctx.bus.last["servo_motion"] == "stopped"
LinkRos.connected = True
print("PASS: funnel Green/Blue/Toggle/continuous")

# -- Drop 1 ball: snap open, hold, snap back --------------------------------------
fd = TimedDexi()
sc = ServoControl(ctx(), fd, LinkRos())
sc.drop_one(+1)                                       # Blue side
assert [c[2] for c in fd.calls] == [150]
assert sc.ctx.bus.last["servo_motion"] == "dropping 1 ball"
sc.green(); sc.toggle(); sc.sweep(+1); sc.drop_one(-1)   # all ignored while dropping
assert [c[2] for c in fd.calls] == [150]
time.sleep(0.45)
assert [c[2] for c in fd.calls] == [150, 90] and sc.ctx.get("servo_angle") == 90
open_s = fd.calls[1][3] - fd.calls[0][3]
assert 0.15 <= open_s <= 0.22, open_s                # default = fastest: 60 deg / 500 + 0.05 = 0.17 s open
assert sc.ctx.bus.last["servo_motion"] == "stopped"
sc.set_drop_hold(120)                                 # slider: 120 ms
sc.drop_one(-1)                                       # Green side
time.sleep(0.3)
assert [c[2] for c in fd.calls][-2:] == [30, 90]
open_s = fd.calls[-1][3] - fd.calls[-2][3]
assert 0.10 <= open_s <= 0.18, open_s
sc.set_drop_hold(5); assert sc.drop_hold_s == 0.05   # clamped to 50 ms .. 2 s
sc.set_drop_hold(99999); assert sc.drop_hold_s == 2.0
sc.set_drop_hold(300)
sc.blue(); sc.blue(); sc.blue(); sc.blue()            # 90 -> 330
n = len(fd.calls); sc.drop_one(+1)                    # no room on the Blue side: skipped
assert len(fd.calls) == n and "no room" in sc.ctx.bus.last["servo_note"]
sc.sweep(+1); time.sleep(0.25); sc.drop_one(-1)       # a drop stops a continuous move first
assert sc._sweep_dir == 0
time.sleep(0.45)
assert sc.ctx.bus.last["servo_motion"] == "stopped" and not sc._dropping
LinkRos.connected = False
n = len(fd.calls); sc.drop_one(+1)                    # offline: nothing
assert len(fd.calls) == n
LinkRos.connected = True
print("PASS: drop 1 ball")

# -- swap left/right, position-set note, drop replies logged ------------------------
import io, contextlib

fd = TimedDexi()
sc = ServoControl(ctx(), fd, LinkRos())
logged = []                                           # (angle, log flag) of each servo command
orig = fd.servo
fd.servo = lambda pin, angle, errback=None, log=True: (logged.append((angle, log)), orig(pin, angle, errback, log))[1]
assert fd.calls == []                                 # building the object sends nothing
assert "Waiting for the drone" in sc.ctx.bus.last["servo_sync"]
sc.toggle()                                           # (not on any button) back to the start angle
assert sc.ctx.get("servo_angle") == 90

sc.set_flip(True)                                     # servo mounted the other way round
assert sc.ctx.bus.last["servo_flip"] is True
sc.green();  assert sc.ctx.get("servo_angle") == 150  # Green now sends the bigger angle
sc.toggle()
sc.blue();   assert sc.ctx.get("servo_angle") == 30
sc.toggle()
sc.drop_one(+1)                                       # Blue drop: opens to 30, back to 90
time.sleep(0.45)
assert [c[2] for c in fd.calls][-2:] == [30, 90], fd.calls[-2:]
sc.sweep(+1); time.sleep(0.7); sc.sweep(+1)           # Right now turns toward smaller angles
assert sc.ctx.get("servo_angle") < 90
sc.toggle(); sc.set_flip(False)
sc.blue(); assert sc.ctx.get("servo_angle") == 150    # back to normal
sc.toggle()

# the drone's reply is logged for both halves of a drop, but not for continuous steps
logged.clear()
sc.drop_one(+1); time.sleep(0.45)
assert logged == [(150, True), (90, True)], logged
logged.clear()
sc.sweep(+1); time.sleep(0.5); sc.sweep(+1)
assert logged and all(flag is False for _, flag in logged), logged
sc.toggle()
print("PASS: swap left/right, position note, drop replies logged")

# -- the funnel as it is used: start-up move, then Green = left / Blue = right -------
svmod.LEFT_IS_BIGGER_ANGLE = True                      # this funnel's real direction (the default)
svmod.START_ANGLE_DEG = 90


class StartDexi(FakeDexi):
    def __init__(self):
        super().__init__()
        self.sent = []
        self.errback = None

    def servo(self, pin, angle, errback=None, log=True, callback=None):
        self.sent.append((angle, time.monotonic()))
        self.errback = errback


angles_of = lambda d: [a for a, _ in d.sent]


def wait_until(pred, timeout=4.0):
    end = time.time() + timeout
    while time.time() < end and not pred():
        time.sleep(0.05)
    return pred()


class Link:
    connected = False


# Green = LEFT = bigger angle, Blue = RIGHT = smaller angle; both come back
Link.connected = True
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link())
sc.drop_one(-1); time.sleep(0.45)                      # Green
assert angles_of(fd) == [150, 90], fd.sent
sc.drop_one(+1); time.sleep(0.45)                      # Blue
assert angles_of(fd) == [150, 90, 30, 90], fd.sent
sc.set_flip(True)                                      # the dashboard's swap box reverses it
sc.drop_one(-1); time.sleep(0.45)
assert angles_of(fd)[-2:] == [30, 90]
sc.set_flip(False)

# start-up: nothing until start(); then, once the drone is reachable, ONE move to 90
Link.connected = False
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link())
sc.start()
time.sleep(1.4)
assert fd.sent == [], fd.sent                          # drone not reachable: nothing sent
assert "Waiting for the drone" in sc.ctx.bus.last["servo_sync"]
sc.drop_one(-1)
assert fd.sent == []                                   # offline press does nothing
Link.connected = True                                  # drone comes up
assert wait_until(lambda: len(fd.sent) == 1), fd.sent
assert angles_of(fd) == [90]                           # the first (and only) thing it did
assert "Default position: 90" in sc.ctx.bus.last["servo_sync"]
assert sc.ctx.get("servo_angle") == 90
time.sleep(1.5)
assert angles_of(fd) == [90]                           # and nothing else on its own
sc.drop_one(-1); time.sleep(0.45)                      # Green: 60 left of the default, and back
assert angles_of(fd) == [90, 150, 90], fd.sent
Link.connected = False; time.sleep(1.3); Link.connected = True; time.sleep(1.5)
assert angles_of(fd) == [90, 150, 90], fd.sent         # a link blip does NOT repeat the start-up move
sc.stop()

# link already up when the program starts: the move happens right away, once
Link.connected = True
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link()); sc.start()
assert wait_until(lambda: len(fd.sent) == 1), fd.sent
assert angles_of(fd) == [90]
sc.stop()

# a press during the first moments (before the start-up move) is held back, not run
Link.connected = False
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link()); sc.start()
Link.connected = True
sc.drop_one(-1)                                        # may land before the watcher's first pass
time.sleep(1.5)
a = angles_of(fd)
assert a[0] == 90 and (a == [90] or a == [90, 150, 90]), a   # start-up first, never a drop first
sc.stop()

# AVR_SERVO_HOME changes the default position
svmod.START_ANGLE_DEG = 75
Link.connected = True
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link()); sc.start()
assert wait_until(lambda: len(fd.sent) == 1) and angles_of(fd) == [75]
sc.drop_one(+1); time.sleep(0.45)
assert angles_of(fd) == [75, 15, 75], fd.sent          # Blue = right = 60 smaller, back to 75
sc.stop()
svmod.START_ANGLE_DEG = 90
print("PASS: start-up move, Green = left, Blue = right")

# -- fastest-by-default open time, and the 30 / 60 deg Move size switch ----------------
import flows.servo_control as svmod2
svmod2.LEFT_IS_BIGGER_ANGLE = True
svmod2.START_ANGLE_DEG = 90
Link.connected = True


def drop_timing(sc, fd, direction, wait=0.6):
    n = len(fd.sent); sc.drop_one(direction); time.sleep(wait)
    seg = fd.sent[n:]
    return [a for a, _ in seg], (seg[1][1] - seg[0][1]) if len(seg) >= 2 else None


# the formula: travel at 500 deg/s plus 0.05 s dwell
assert abs(svmod2.fastest_hold(60) - 0.17) < 1e-9 and abs(svmod2.fastest_hold(30) - 0.11) < 1e-9
assert svmod2.fastest_hold(0) == svmod2.DROP_HOLD_MIN_S      # never below the minimum

fd = StartDexi(); sc = ServoControl(ctx(), fd, Link())
assert sc.drop_hold_s is None and sc.drop_deg == 60           # default: fastest, 60 deg
assert sc.ctx.bus.last["drop_hold_auto"] is True and sc.ctx.bus.last["drop_hold_ms"] == 170
a, t = drop_timing(sc, fd, -1)                                # Green, default
assert a == [150, 90] and 0.14 <= t <= 0.24, (a, t)           # 60 left (bigger angle), ~0.17 s open

sc.set_drop_deg(30)                                           # the quick 30 deg switch
assert sc.drop_deg == 30 and sc.ctx.bus.last["drop_deg"] == 30
assert sc.ctx.bus.last["drop_hold_ms"] == 110 and sc.ctx.bus.last["drop_hold_auto"] is True   # closes sooner too
a, t = drop_timing(sc, fd, -1)                                # Green 30
assert a == [120, 90] and 0.08 <= t <= 0.17, (a, t)
a, t = drop_timing(sc, fd, +1)                                # Blue 30 (right = smaller angle)
assert a == [60, 90], a
sc.set_drop_deg(60)
a, t = drop_timing(sc, fd, +1)
assert a == [30, 90], a                                       # back to 60
for bad in (45, 0, -30, "abc", None, 31):                     # only 30 / 60 allowed
    sc.set_drop_deg(bad)
    assert sc.drop_deg == 60, bad
sc.set_drop_deg("30"); assert sc.drop_deg == 30               # the page sends a number, but a string works too
sc.set_drop_deg(60)

# slider / Slower preset fix the open time; Fastest goes back to automatic
sc.set_drop_hold(300)
assert sc.drop_hold_s == 0.3 and sc.ctx.bus.last["drop_hold_auto"] is False
a, t = drop_timing(sc, fd, -1, 0.8)
assert a == [150, 90] and 0.27 <= t <= 0.36, (a, t)
sc.set_drop_deg(30)
a, t = drop_timing(sc, fd, -1, 0.8)
assert 0.27 <= t <= 0.36, t                                   # a fixed time stays fixed whatever the size
sc.set_drop_auto()
assert sc.drop_hold_s is None and sc.ctx.bus.last["drop_hold_auto"] is True and sc.ctx.bus.last["drop_hold_ms"] == 110
sc.set_drop_deg(60)
sc.set_drop_hold(5); assert sc.drop_hold_s == 0.05            # slider limits unchanged
a, t = drop_timing(sc, fd, +1, 0.4)
assert a == [30, 90] and 0.04 <= t <= 0.12, (a, t)

# a size change during a drop applies to the NEXT press, not the one in flight
sc.set_drop_auto(); sc.set_drop_deg(60)
n = len(fd.sent); sc.drop_one(-1); sc.set_drop_deg(30); time.sleep(0.5)
assert [a for a, _ in fd.sent[n:]] == [150, 90], fd.sent[n:]
a, _ = drop_timing(sc, fd, -1)
assert a == [120, 90], a

# nothing was left moving, and 40 fast presses in a row all go out and back in order
sc.set_drop_deg(60); sc.set_drop_auto()
n = len(fd.sent)
for i in range(40):
    sc.drop_one(-1 if i % 2 == 0 else +1)
    end = time.time() + 1.0
    while sc._dropping and time.time() < end:
        time.sleep(0.005)
got = [a for a, _ in fd.sent[n:]]
assert got == [150, 90, 30, 90] * 20, got
assert sc.ctx.get("servo_angle") == 90
print("PASS: fastest-by-default open time, 30/60 deg move size")

# -- colour sequence: 30 deg first (direction locked), then 60 deg to the next colour, stays put ----
import flows.servo_control as svmod3
svmod3.LEFT_IS_BIGGER_ANGLE = True
svmod3.START_ANGLE_DEG = 90
Link.connected = True

# start on Green: left (bigger angles) 30, then red, blue, green... 60 each, never back
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link())
assert sc.ctx.bus.last["next_color"] is None                  # page shows Green + Blue
sc.pick_color("red"); assert fd.sent == []                    # red can't be first
sc.pick_color("green")
assert angles_of(fd) == [120] and sc.ctx.get("servo_angle") == 120
assert sc.ctx.bus.last["next_color"] == {"color": "red", "deg": 60, "side": "left"}
assert sc.ctx.bus.last["funnel_color"] == "green"
sc.pick_color("blue"); sc.pick_color("green")                 # only the next colour counts
assert angles_of(fd) == [120]
sc.set_flip(True)                                             # swap after the first press: no effect
for c in ("red", "blue", "green", "red", "blue"):
    sc.pick_color(c)
sc.set_flip(False)
assert angles_of(fd) == [120, 180, 240, 300, 360, 60], fd.sent   # 420 wraps to 60 (full 360 servo)
assert sc.ctx.bus.last["next_color"]["color"] == "green"
time.sleep(0.3); assert len(fd.sent) == 6                     # no out-and-back

# start on Blue: right (smaller angles), blue -> red -> green -> blue
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link())
for c in ("blue", "red", "green", "blue"):
    sc.pick_color(c)
assert angles_of(fd) == [60, 0, 300, 240], fd.sent            # -60 wraps to 300
assert sc.ctx.bus.last["next_color"] == {"color": "red", "deg": 60, "side": "right"}

# drone refuses a move: the sequence steps back so the same colour can be tried again
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link())
sc.pick_color("green"); sc.pick_color("red")
fd.errback("servo error")
assert sc.ctx.get("servo_angle") == 120 and sc.ctx.bus.last["next_color"]["color"] == "red"
sc.pick_color("red"); assert angles_of(fd)[-1] == 180

# offline: nothing moves and nothing is locked
Link.connected = False
fd = StartDexi(); sc = ServoControl(ctx(), fd, Link())
sc.pick_color("green"); assert fd.sent == [] and sc.next_color() is None
Link.connected = True
print("PASS: colour sequence 30 then 60, direction locked, next colour only")


# -- camera: one long-lived subscription, old pictures thrown away, gentle re-subscribe --
from flows import telemetry as _tm
from flows.telemetry import TelemetryUI, _Freshness


class CamRos:
    connected = True

    def __init__(self):
        self.cb = None
        self.subs = 0
        self.unsubs = 0

    def subscribe(self, name, cb, **kw):
        self.cb, self.kw = cb, kw
        self.subs += 1

    def unsubscribe(self, name):
        self.cb = None
        self.unsubs += 1


def pic(age, clock_shift=0.0):
    t = time.time() - age + clock_shift
    return {"header": {"stamp": {"sec": int(t), "nanosec": int((t % 1) * 1e9)}}, "data": "AAAA"}


now = [1000.0]
cr = CamRos(); tel = TelemetryUI(ctx(), cr, clock=lambda: now[0])
tel._subscribe_camera()
assert cr.kw["throttle_rate"] == 1000 and cr.kw["newest_only"]       # 1 picture/s, newest only
for _ in range(3):
    cr.cb(pic(0.05)); now[0] += 1; tel.tick()
assert tel.pictures == 3 and cr.subs == 1
# a picture held up 6 s by the Wi-Fi is thrown away; the next fresh one is shown
cr.cb(pic(6.0)); cr.cb(pic(0.05))
assert tel.ignored_old == 1 and tel.pictures == 4, (tel.ignored_old, tel.pictures)
# pictures stop while the link is up: re-subscribe after STUCK_S, then not again for 10 s
last_pic = now[0]
while cr.subs == 1 and now[0] - last_pic < 30:
    now[0] += 1; tel.tick()
assert cr.subs == 2 and cr.unsubs == 1, (cr.subs, cr.unsubs)
assert now[0] - last_pic >= _tm.STUCK_S and now[0] - 1000.0 >= _tm.RESUBSCRIBE_EVERY_S
for _ in range(int(_tm.RESUBSCRIBE_EVERY_S) - 1):
    now[0] += 1; tel.tick()
assert cr.subs == 2, cr.subs                                           # no subscribe storm
for _ in range(3):
    now[0] += 1; tel.tick()
assert cr.subs == 3, cr.subs
assert "not delivering" in tel.ctx.bus.last["camera_stats"]
# link down: no re-subscribing (roslibpy does that itself on reconnect)
CamRos.connected = False; subs = cr.subs
for _ in range(30):
    now[0] += 1; tel.tick()
assert cr.subs == subs and tel.ctx.bus.last["camera_stats"] == "camera: drone not connected"
CamRos.connected = True
# the drone's clock jumps back 100 s (Pi has no clock battery): after 3 rejects it re-learns
shown = tel.pictures
for _ in range(4):
    cr.cb(pic(0.05, -100))
assert tel.pictures == shown + 1
cr.cb(pic(0.05, -100)); assert tel.pictures == shown + 2
# a picture without a timestamp is just used
cr.cb({"data": "AAAA"}); assert tel.pictures == shown + 3
f = _Freshness(); assert f.accept(None, 0, 3) and f.accept(100.0, 100.2, 3) and not f.accept(90.0, 100.2, 3)
print("PASS: camera - one subscription, old pictures thrown away, re-subscribe at most every 10 s")
