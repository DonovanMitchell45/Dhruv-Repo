"""Simulations for the Ball Dropper. Run: python simulate_ball_dropper.py

A scripted fake controller (and fake clock/servo) drives the real BallDropper
logic. A second part runs the real servo class on gpiozero mock pins to check the
actual pulse widths (skipped if gpiozero isn't installed).
"""
import ball_dropper as bd


class Servo:
    def __init__(self):
        self.moves = []

    def move_to(self, a):
        self.moves.append(a)

    def release(self):
        pass


class Ros:
    def __init__(self):
        self.cb = None
        self.service_calls = []

    def call_service(self, name, type_, request, callback=None):
        self.service_calls.append((name, type_, request))

    def subscribe(self, topic, cb):
        assert topic == "/fmu/out/manual_control_setpoint"
        self.cb = cb

    def send(self, value, **extra):
        if self.cb:
            self.cb({bd.SWITCH_CHANNEL: value, **extra})


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def rig():
    servo, ros, clock = Servo(), Ros(), Clock()
    d = bd.BallDropper(ros, servo, clock)
    d.start()
    return d, servo, ros, clock


UP, MID, DOWN = 1.0, 0.0, -1.0

# 1. No controller data at all: the barrel never moves.
d, servo, ros, clock = rig()
clock.t += 60
d.check_link()
assert servo.moves == [] and not d.link_ok and d.angle is None
d.stop()

# 2. Not started / nobody subscribed: data is lost, nothing moves.
servo, ros, clock = Servo(), Ros(), Clock()
d = bd.BallDropper(ros, servo, clock)
ros.send(UP)
assert servo.moves == [] and d.angle is None

# 3. Connect homes the barrel; each DOWN-then-center flick turns 60 degrees right,
#    each UP-then-center flick turns 60 degrees left.
d, servo, ros, clock = rig()
ros.send(MID)
assert servo.moves == [0] and d.link_ok and d.angle == 0
for n in range(1, 4):
    clock.t += 0.05
    ros.send(DOWN)                     # flick down -> one step right
    clock.t += 0.05
    ros.send(MID)                      # back to center -> nothing
    assert servo.moves == [0] + [60 * i for i in range(1, n + 1)], servo.moves
assert d.steps == 3 and d.angle == 180
ros.send(UP); ros.send(MID)            # flick up -> one step left
assert servo.moves[-1] == 120 and d.steps == 2
ros.send(UP); ros.send(MID); ros.send(UP); ros.send(MID)
assert servo.moves[-1] == 0 and d.angle == 0 and d.steps == 0

# 4. Switch held up or down gives only one step.
d, servo, ros, clock = rig()
ros.send(MID)
for _ in range(100):
    clock.t += 0.01
    ros.send(DOWN)
assert servo.moves == [0, 60]
ros.send(MID)
for _ in range(100):
    clock.t += 0.01
    ros.send(UP)
assert servo.moves == [0, 60, 0]

# 5. Going straight from down to up (without center) is NOT a new flick.
d, servo, ros, clock = rig()
ros.send(MID); ros.send(DOWN); ros.send(UP)
assert servo.moves == [0, 60]
ros.send(MID); ros.send(UP)
assert servo.moves == [0, 60, 0]

# 6. Noise near the thresholds doesn't create extra flicks.
d, servo, ros, clock = rig()
ros.send(MID)
for v in (-0.1, -0.45, -0.55, -0.45, -0.55, -0.9, -0.6, -0.25):   # never back inside +-0.2
    ros.send(v)
assert servo.moves == [0, 60]
for v in (0.25, 0.45, 0.55, 0.3):      # crosses up without passing center first
    ros.send(v)
assert servo.moves == [0, 60]

# 7. Switch already up or down at connect is not a flick; it must go to center first.
for held in (UP, DOWN):
    d, servo, ros, clock = rig()
    ros.send(held)
    assert servo.moves == [0]
    ros.send(held)
    assert servo.moves == [0]
ros.send(MID); ros.send(DOWN)
assert servo.moves == [0, 60]

# 8. Invalid data (valid=False) or a message without the channel: ignored entirely.
d, servo, ros, clock = rig()
ros.send(UP, valid=False)
d.on_rc({"aux5": 1.0})
d.on_rc(None)
assert servo.moves == [] and not d.link_ok

# 9. Ends of travel: never past 0 (left) or SERVO_RANGE_DEG (right).
d, servo, ros, clock = rig()
ros.send(MID)
ros.send(UP); ros.send(MID)            # left at home (0): ignored
assert servo.moves == [0] and d.angle == 0
for _ in range(6):
    ros.send(DOWN); ros.send(MID)
assert servo.moves == [0, 60, 120, 180] and d.angle == 180    # 180 deg servo: stops at 180
ros.send(UP); ros.send(MID)
assert servo.moves[-1] == 120
old_range = bd.SERVO_RANGE_DEG
bd.SERVO_RANGE_DEG = 360               # a 360 deg servo gets the full turn
d, servo, ros, clock = rig()
ros.send(MID)
for _ in range(8):
    ros.send(DOWN); ros.send(MID)
assert servo.moves == [0, 60, 120, 180, 240, 300, 360], servo.moves
bd.SERVO_RANGE_DEG = old_range

# 10. Controller lost: barrel holds. Reconnect homes it again; held switch ignored.
d, servo, ros, clock = rig()
ros.send(MID); ros.send(DOWN); ros.send(MID)
assert servo.moves == [0, 60]
clock.t += 5
d.check_link()
assert not d.link_ok and servo.moves == [0, 60]    # held, not moved
ros.send(DOWN)                                     # reconnect with switch down
assert servo.moves == [0, 60, 0] and d.steps == 0  # homed, no flick counted
ros.send(MID); ros.send(DOWN)
assert servo.moves[-1] == 60

# 11. Changing the settings changes the behaviour (values are real knobs).
old = (bd.STEP_ANGLE_DEG, bd.HOME_ANGLE_DEG, bd.UP_DIRECTION)
bd.STEP_ANGLE_DEG, bd.HOME_ANGLE_DEG = 45, 90
d, servo, ros, clock = rig()
ros.send(MID); ros.send(UP); ros.send(MID); ros.send(DOWN); ros.send(MID); ros.send(DOWN)
assert servo.moves == [90, 45, 90, 135], servo.moves
bd.UP_DIRECTION = +1                   # swap: up = right
d, servo, ros, clock = rig()
ros.send(MID); ros.send(UP)
assert servo.moves == [90, 135]
bd.STEP_ANGLE_DEG, bd.HOME_ANGLE_DEG, bd.UP_DIRECTION = old

print("PASS: ball dropper logic simulations")

# 12. Default drive mode goes through DEXI: row 0, whole-degree angles, right service.
ros = Ros()
d = bd.BallDropper(ros)                # real DexiServo
d.start()
ros.send(MID)
ros.send(DOWN); ros.send(MID)
ros.send(DOWN); ros.send(MID)
ros.send(UP); ros.send(MID)
want = [("/dexi/servo_control", "dexi_interfaces/srv/ServoControl", {"pin": 0, "angle": a})
        for a in (0, 60, 120, 60)]
assert ros.service_calls == want, ros.service_calls
assert all(type(c[2]["angle"]) is int for c in ros.service_calls)
# BOARD_SERVO_ROW is the knob for where the output goes.
ros = Ros()
d = bd.BallDropper(ros, bd.DexiServo(ros, row=3))
d.start()
ros.send(MID)
assert ros.service_calls[0][2] == {"pin": 3, "angle": 0}
# No controller -> not a single service call.
ros = Ros()
d = bd.BallDropper(ros)
d.start()
d.check_link()
assert ros.service_calls == []
print("PASS: ball dropper DEXI servo output (row 0)")

# 13. "gpio" mode: real servo class on gpiozero mock pins: measure the actual pulse widths.
try:
    from gpiozero import Device
    from gpiozero.pins.mock import MockFactory, MockPWMPin
except ImportError:
    print("SKIP: gpiozero not installed, pulse-width check not run")
else:
    Device.pin_factory = MockFactory(pin_class=MockPWMPin)
    ros = Ros()
    d = bd.BallDropper(ros, bd.BarrelServo())
    d.start()
    pulse_ms = lambda: Device.pin_factory.pin(bd.SERVO_PIN).state * 20.0   # 20 ms frame
    ros.send(MID)
    assert abs(pulse_ms() - 0.5) < 0.05, pulse_ms()                  # home = 0 deg
    for n in range(1, 4):
        ros.send(DOWN); ros.send(MID)
        want = 0.5 + (60 * n / bd.SERVO_RANGE_DEG) * 2.0   # 180 deg range -> 0.5..2.5 ms
        assert abs(pulse_ms() - want) < 0.05, (n, pulse_ms(), want)
        print(f"  flick {n}: {60 * n} deg -> {pulse_ms():.3f} ms pulse (expect {want:.3f})")
    d.stop()
    print("PASS: ball dropper pulse widths on mock GPIO")
