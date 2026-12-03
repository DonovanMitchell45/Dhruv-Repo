"""Color dropper: a servo turns the bottom plate so one of three holes lines up
with the drop point. Each hole is 120 deg apart; the RC switches pick the hole.

    right switch (3-pos) up   -> slot 1 (0 deg)
    right switch         down -> slot 2 (120 deg)
    right switch         middle -> nothing (plate stays where it is)
    left switch  (circled) up     -> slot 3 (240 deg)
    left switch          down   -> recalibrate: re-home the plate to
                                   HOME_ANGLE_DEG and reset all position state,
                                   AND extend the original container-pusher
                                   servos (BCM 12/13), which stay extended
                                   until the switch goes up (then retract)
    left switch          middle -> nothing (a running signal keeps running)
    controller connects (link goes UP, first connect or a reconnect) -> recalibrate

Switch positions arrive from PX4 on /fmu/out/manual_control_setpoint as auxN
values in -1..1. Which auxN each switch lands on depends on the RC_MAP_AUX*
params, so RIGHT_AUX / LEFT_AUX are knobs (env AVR_DROP_RIGHT_AUX / _LEFT_AUX).

The pusher servos are the existing flows/container_pusher.py ones (extend 130 deg,
retract 45 deg, via the same DEXI/local-hardware path as the dashboard buttons).
They retract when the left switch goes up, on link loss, and on shutdown. They
are NOT extended by a switch that is already down when the controller connects:
flip it down to extend.

The plate only ever moves in response to live controller data: there is no
other way to command it. Messages the flight controller flags invalid, and any
data after LINK_TIMEOUT_S of silence, are ignored; on link loss the plate holds.

The servo is driven straight from a Pi GPIO pin with gpiozero. Three holes 120
deg apart need 240 deg of travel, so SERVO_RANGE_DEG must be that of a >=240 deg
servo (default 270). On a 180 deg servo slot 3 cannot be reached and is clamped.
"""
import os
import threading
import time

RIGHT_AUX = os.environ.get("AVR_DROP_RIGHT_AUX", "aux2")   # 3-position switch
LEFT_AUX = os.environ.get("AVR_DROP_LEFT_AUX", "aux1")     # circled left switch
SERVO_PIN = int(os.environ.get("AVR_DROP_SERVO_PIN", "26"))  # BCM pin, plate servo (12/13 are the pushers)
SERVO_RANGE_DEG = float(os.environ.get("AVR_DROP_SERVO_RANGE", "270"))
MIN_PULSE_S = 0.0005                # pulse width at 0 deg
MAX_PULSE_S = 0.0025                # pulse width at SERVO_RANGE_DEG
LINK_TIMEOUT_S = 0.5                # no controller data for this long = link lost

# Position variables: every slot angle is derived from these, never hard-coded.
HOME_ANGLE_DEG = float(os.environ.get("AVR_DROP_HOME_ANGLE", "0"))   # where slot 1 sits
SLOT_SPACING_DEG = 120.0            # angle between neighbouring holes
SLOT_COUNT = 3

HIGH, LOW = 0.5, -0.5               # switch decode thresholds on a -1..1 channel


def slot_angle(slot):
    """Servo angle for a hole (1-based): HOME + (slot-1) * SPACING."""
    if not 1 <= slot <= SLOT_COUNT:
        raise ValueError(f"slot must be 1..{SLOT_COUNT}")
    return HOME_ANGLE_DEG + (slot - 1) * SLOT_SPACING_DEG


SLOT_ANGLES = {n: slot_angle(n) for n in range(1, SLOT_COUNT + 1)}


def switch_pos(value):
    """-1..1 channel -> 'up' / 'middle' / 'down' (None if the channel is absent)."""
    if value is None:
        return None
    if value > HIGH:
        return "up"
    if value < LOW:
        return "down"
    return "middle"


def pick_slot(right, left):
    """Slot to move to for the given switch positions, or None for no action.

    The right switch is checked first, so if both ask for something it wins.
    """
    if right == "up":
        return 1
    if right == "down":
        return 2
    if left == "up":
        return 3
    return None


class PlateServo:
    """Pi GPIO servo; degrades to a log line when gpiozero/hardware is absent."""

    def __init__(self, pin=SERVO_PIN):
        self.pin = pin
        self._dev = None

    def move(self, angle):
        if angle > SERVO_RANGE_DEG:
            print(f"[drop] {angle} deg is past the servo range "
                  f"({SERVO_RANGE_DEG:g}); clamping")
            angle = SERVO_RANGE_DEG
        if self._dev is None:
            try:
                from gpiozero import AngularServo
                self._dev = AngularServo(self.pin, min_angle=0,
                                         max_angle=SERVO_RANGE_DEG,
                                         min_pulse_width=MIN_PULSE_S,
                                         max_pulse_width=MAX_PULSE_S)
            except Exception as exc:
                print(f"[drop] servo BCM {self.pin} -> {angle} deg (no servo: {exc})")
                return
        self._dev.angle = angle
        print(f"[drop] servo BCM {self.pin} -> {angle} deg")

    def stop(self):
        if self._dev is not None:
            self._dev.detach()
            self._dev.close()
            self._dev = None


class PusherSignal:
    """on()/off() over the original ContainerPusher: extend / retract its servos."""

    def __init__(self, pusher):
        self.pusher = pusher

    def on(self):
        self.pusher.set_extended(True)

    def off(self):
        self.pusher.set_extended(False)

    def stop(self):
        self.off()


class NoSignal:
    """Stand-in when no pusher is wired in."""

    def on(self):
        print("[drop] pusher signal ON (no pusher attached)")

    def off(self):
        pass

    def stop(self):
        pass


class ColorDropper:
    name = "Color Dropper"

    def __init__(self, ctx, ros, servo=None, clock=time.monotonic, aux=None):
        """aux: object with on()/off()/stop(); main.py passes PusherSignal(pusher)."""
        self.ctx = ctx
        self.ros = ros
        self.servo = servo or PlateServo()
        self.aux = aux or NoSignal()
        self._clock = clock
        self._last = (None, None)      # last (right, left) switch positions
        self._last_rx = None           # clock() of the last valid controller message
        self._link = False
        self._stop = threading.Event()
        ctx.set("drop_slot", None)
        ctx.set("drop_angle", None)    # last angle commanded to the plate
        ctx.set("drop_calibrations", 0)

    def start(self):
        print("[drop] waiting for controller on /fmu/out/manual_control_setpoint")
        self.ros.subscribe("/fmu/out/manual_control_setpoint", self._on_rc)
        threading.Thread(target=self._watchdog, daemon=True).start()

    def stop(self):
        self._stop.set()
        self.aux.stop()
        self.servo.stop()

    @property
    def link_ok(self):
        return (self._last_rx is not None
                and self._clock() - self._last_rx <= LINK_TIMEOUT_S)

    def _watchdog(self):
        while not self._stop.wait(LINK_TIMEOUT_S / 2):
            self.check_link()

    def check_link(self):
        """Log link loss and forget switch state so the next message is fresh."""
        if self._link and not self.link_ok:
            self._link = False
            self._last = (None, None)
            self.aux.off()                 # can't honour "until up" without a controller
            print("[drop] controller link LOST; plate holds, pusher retracted")

    def goto_slot(self, slot):
        """Rotate the plate to a hole. Also usable from the dashboard/tests."""
        self._move(slot_angle(slot))
        self.ctx.set("drop_slot", slot)
        self.ctx.bus.emit("drop_slot", slot)

    def _move(self, angle):
        self.servo.move(angle)
        self.ctx.set("drop_angle", angle)

    def recalibrate(self):
        """Re-home the plate and forget all position state."""
        self._move(HOME_ANGLE_DEG)
        self.ctx.set("drop_slot", None)
        self.ctx.set("drop_calibrations", self.ctx.get("drop_calibrations") + 1)
        self.ctx.bus.emit("drop_recalibrated", HOME_ANGLE_DEG)
        print(f"[drop] RECALIBRATED: plate re-homed to {HOME_ANGLE_DEG:g} deg")

    def _on_rc(self, payload):
        payload = payload or {}
        if payload.get("valid") is False:  # flight controller says RC is not live
            return
        self._last_rx = self._clock()
        right = switch_pos(payload.get(RIGHT_AUX))
        left = switch_pos(payload.get(LEFT_AUX))
        prev_right, prev_left = self._last
        if not self._link:
            self._link = True
            print("[drop] controller link UP")
            self.aux.off()
            self.recalibrate()             # (re)connect: start from a known position
            self._last = (right, left)
            return
        if (right, left) == self._last:    # act on a switch change, not every message
            return
        self._last = (right, left)
        if left == "down" and prev_left != "down":
            self.recalibrate()             # recalibrate once per flip, not while held
            self.aux.on()                  # and extend the pusher until the switch goes up
            return
        if left == "up":
            self.aux.off()
        slot = pick_slot(right, left)
        if slot is not None and slot != self.ctx.get("drop_slot"):
            self.goto_slot(slot)
