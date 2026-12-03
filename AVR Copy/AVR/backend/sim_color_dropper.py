"""Virtual-flight simulation of the color dropper. Run: python sim_color_dropper.py

Drives ColorDropper with a fake controller (a scripted RC message stream, with a
fake clock) and a fake servo. Proves the plate only moves on live controller
data, lands on the right angles, and holds when the controller goes away.
"""
from context import Bus, FlowContext
from flows import color_dropper as cd


class Servo:
    def __init__(self):
        self.moves = []

    def move(self, a):
        self.moves.append(a)

    def stop(self):
        pass


class Aux:
    """Fake signal servo: records on/off and whether the signal is live."""
    def __init__(self):
        self.active = False
        self.log = []

    def on(self):
        if not self.active:
            self.active = True
            self.log.append("on")

    def off(self):
        if self.active:
            self.active = False
            self.log.append("off")

    def stop(self):
        self.off()


class Ros:
    """Stands in for rosbridge: remembers the subscriber, delivers on demand."""
    def __init__(self):
        self.cb = None

    def subscribe(self, name, cb, message_type=""):
        assert name == "/fmu/out/manual_control_setpoint"
        self.cb = cb

    def send(self, msg):
        if self.cb:                    # no subscriber = no controller data
            self.cb(msg)


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def rig():
    servo, ros, clock = Servo(), Ros(), Clock()
    d = cd.ColorDropper(FlowContext(Bus()), ros, servo, clock, aux=Aux())
    return d, servo, ros, clock


def rc(right=0.0, left=0.0, **kw):
    return {cd.RIGHT_AUX: right, cd.LEFT_AUX: left, **kw}


# 1. Nothing connected: no subscriber/data -> the plate never moves.
d, servo, ros, clock = rig()
ros.send(rc(right=1))                  # not started, nobody listening
clock.t += 10
d.check_link()
assert servo.moves == [] and not d.link_ok

# 2. Started but silent controller (receiver off): still no movement.
d, servo, ros, clock = rig()
d.start()
clock.t += 60
d.check_link()
assert servo.moves == [] and not d.link_ok and d.ctx.get("drop_slot") is None
assert d.ctx.get("drop_calibrations") == 0
d.stop()

# 3. Connecting calibrates (home), then the full switch sequence.
d, servo, ros, clock = rig()
d.start()
for msg, want in [
    (rc(0, 0), [0]),                   # connect -> calibrate to home
    (rc(0, 0), [0]),
    (rc(1, 0), [0, 0]),                # right up   -> slot 1 (0)
    (rc(0, 0), [0, 0]),                # right mid  -> hold
    (rc(-1, 0), [0, 0, 120]),          # right down -> slot 2
    (rc(0, 0), [0, 0, 120]),
    (rc(0, 1), [0, 0, 120, 240]),      # left up    -> slot 3
    (rc(0, 0), [0, 0, 120, 240]),      # left mid   -> nothing
]:
    clock.t += 0.02
    ros.send(msg)
    assert d.link_ok and servo.moves == want, (msg, servo.moves, want)
assert d.ctx.get("drop_calibrations") == 1

# 4. Controller dies mid-run: plate holds; on reconnect it calibrates again.
clock.t += 5
d.check_link()
n = len(servo.moves)
assert not d.link_ok and servo.moves[-1] == 240
ros.send(rc(0, 0))                     # back: recalibrate to home
assert d.link_ok and servo.moves[n:] == [0] and d.ctx.get("drop_calibrations") == 2
assert d.ctx.get("drop_slot") is None

# 5. Invalid RC is ignored and is not a connection (no calibration either).
d, servo, ros, clock = rig()
d.start()
ros.send(rc(1, 0, valid=False))
assert servo.moves == [] and not d.link_ok and d.ctx.get("drop_calibrations") == 0

# 6. Both switches asking: right wins; bursts don't re-move.
d, servo, ros, clock = rig()
d.start()
ros.send(rc(0, 0))                     # connect (calibrate)
for _ in range(50):
    clock.t += 0.01
    ros.send(rc(-1, 1))
assert servo.moves == [0, 120]
d.stop()

# 7. Left switch down recalibrates, once per flip.
d, servo, ros, clock = rig()
d.start()
ros.send(rc(0, 0))                     # connect
ros.send(rc(-1, 0))                    # slot 2 -> 120
ros.send(rc(0, 1))                     # slot 3 -> 240
assert servo.moves == [0, 120, 240] and d.ctx.get("drop_slot") == 3
ros.send(rc(0, -1))                    # left DOWN -> home
assert servo.moves[-1] == cd.HOME_ANGLE_DEG and d.ctx.get("drop_slot") is None
assert d.ctx.get("drop_angle") == cd.HOME_ANGLE_DEG and d.ctx.get("drop_calibrations") == 2
for _ in range(20):                    # held down: no repeat
    ros.send(rc(0, -1))
assert d.ctx.get("drop_calibrations") == 2 and len(servo.moves) == 4
ros.send(rc(-1, -1))                   # right changes while left held down: still obeys right
assert servo.moves[-1] == 120 and d.ctx.get("drop_slot") == 2
ros.send(rc(-1, 0))                    # left released to middle: nothing
ros.send(rc(-1, -1))                   # flip down again -> recalibrate, right held must not undo
assert servo.moves[-1] == cd.HOME_ANGLE_DEG and d.ctx.get("drop_calibrations") == 3
ros.send(rc(0, 0))
ros.send(rc(1, 0))
assert servo.moves[-1] == 0 and d.ctx.get("drop_slot") == 1

# 8. A held switch at connect time calibrates and does not move the plate off home.
d, servo, ros, clock = rig()
d.start()
ros.send(rc(-1, 0))
assert servo.moves == [0] and d.ctx.get("drop_slot") is None

# 9. Changing the position variables moves every slot with them.
old = (cd.HOME_ANGLE_DEG, cd.SLOT_SPACING_DEG)
cd.HOME_ANGLE_DEG, cd.SLOT_SPACING_DEG = 10, 100
assert [cd.slot_angle(n) for n in (1, 2, 3)] == [10, 110, 210]
d, servo, ros, clock = rig()
d.start()
ros.send(rc(0, 0)); ros.send(rc(0, 1)); ros.send(rc(0, -1))
assert servo.moves == [10, 210, 10]
cd.HOME_ANGLE_DEG, cd.SLOT_SPACING_DEG = old
d.stop()

# 10. Signal servo: left switch down starts it, it stays on until the switch goes up.
d, servo, ros, clock = rig()
d.start()
ros.send(rc(0, 0))                     # connect
assert not d.aux.active
ros.send(rc(0, -1))                    # left DOWN -> signal on (and recalibrates)
assert d.aux.active and d.ctx.get("drop_calibrations") == 2
for _ in range(100):                   # still down: keeps signalling, no repeats
    clock.t += 0.01
    ros.send(rc(0, -1))
    d.check_link()
assert d.aux.active and d.aux.log == ["on"]
ros.send(rc(1, -1))                    # right switch moves meanwhile: signal unaffected
assert d.aux.active and servo.moves[-1] == 0
ros.send(rc(1, 0))                     # left to middle: signal keeps running
assert d.aux.active
ros.send(rc(0, 1))                     # left UP -> signal off, plate to slot 3
assert not d.aux.active and servo.moves[-1] == 240 and d.aux.log == ["on", "off"]
ros.send(rc(0, -1))                    # down again -> on again
assert d.aux.active and d.aux.log == ["on", "off", "on"]
# link loss kills the signal; reconnecting does not restart it by itself.
clock.t += 5
d.check_link()
assert not d.aux.active
ros.send(rc(0, -1))                    # reconnect with switch already down
assert not d.aux.active
ros.send(rc(0, 0)); ros.send(rc(0, -1))    # flip it down: starts
assert d.aux.active
d.stop()
assert not d.aux.active                # shutdown stops it
# Never signals without a controller.
d, servo, ros, clock = rig()
d.start()
clock.t += 60
d.check_link()
ros.send(rc(0, -1, valid=False))
assert not d.aux.active and d.aux.log == []

# 11. Original container-pusher servos, driven from the controller (real
# ContainerPusher; Dexi stand-in records servo(pin, angle) calls).
from flows.container_pusher import ContainerPusher


class Dexi:
    def __init__(self):
        self.calls = []

    def servo(self, pin, angle):
        self.calls.append((pin, angle))


dx = Dexi()
pusher = ContainerPusher(FlowContext(Bus()), dx, Ros())
servo, ros, clock = Servo(), Ros(), Clock()
d = cd.ColorDropper(FlowContext(Bus()), ros, servo, clock, aux=cd.PusherSignal(pusher))
d.start()
ros.send(rc(0, 0))                     # connect: nothing extends
assert dx.calls == []
ros.send(rc(0, -1))                    # left DOWN -> both pusher servos extend (130)
assert dx.calls == [(1, 130), (2, 130)], dx.calls
for _ in range(50):                    # held: no repeated commands
    clock.t += 0.01
    ros.send(rc(0, -1))
assert len(dx.calls) == 2
ros.send(rc(0, 1))                     # left UP -> retract (45)
assert dx.calls[2:] == [(1, 45), (2, 45)], dx.calls
ros.send(rc(0, -1))                    # down again -> extend
assert dx.calls[4:] == [(1, 130), (2, 130)]
clock.t += 5
d.check_link()                         # controller lost -> retract
assert dx.calls[6:] == [(1, 45), (2, 45)]
ros.send(rc(0, -1))                    # reconnect with switch down: stays retracted
assert dx.calls[6:] == [(1, 45), (2, 45)] and len(dx.calls) == 8
ros.send(rc(0, 0)); ros.send(rc(0, -1))
assert dx.calls[8:] == [(1, 130), (2, 130)]
d.stop()
assert dx.calls[10:] == [(1, 45), (2, 45)]        # shutdown retracts
# No controller ever -> pusher never moves.
dx = Dexi(); pusher = ContainerPusher(FlowContext(Bus()), dx, Ros())
d = cd.ColorDropper(FlowContext(Bus()), Ros(), Servo(), Clock(), aux=cd.PusherSignal(pusher))
d.start(); d.check_link()
assert dx.calls == []

# 12. Real servo class clamps an out-of-range angle instead of overdriving.
p = cd.PlateServo()
p.move(300)                            # no gpiozero here -> logs, must not raise

print("PASS: color dropper simulations")
