"""Ball Dropper: the SWC switch turns the barrel 60 degrees left or right per flick.

HOW THE OPERATOR USES IT
    SWC is the 3-position switch third from the left on the FlySky i6
    (SWA, SWB, SWC, SWD). Flick it, then let it return to the CENTER position:
        flick UP   = one 60 degree turn LEFT  (toward lower servo angles)
        flick DOWN = one 60 degree turn RIGHT (toward higher servo angles)
    Repeat for each further 60 degrees. At either end of the servo's travel a
    flick that would go past it is ignored. "Left" is the same direction as the
    dashboard's Left button.

HOW IT WORKS
    The FS-iA6B receiver is wired into the flight controller (PX4), so the Pi
    never sees the radio directly. PX4 republishes the switch positions on the ROS
    topic /fmu/out/manual_control_setpoint as "auxN" numbers between -1 and +1
    (-1 = switch down, 0 = center, +1 = switch up). This file listens to that topic
    and, on each flick up, sends a servo pulse from a Raspberry Pi GPIO pin to the
    barrel servo.

SAFETY RULES (the barrel can only move because of live controller data)
    * No controller data, or data PX4 marks invalid  -> the barrel never moves.
    * Controller connects (or reconnects)            -> barrel goes to HOME_ANGLE_DEG
                                                        (its own known start point).
    * A switch that is already UP when the controller connects does NOT count as a
      flick. It has to go to center first, then up.
    * Controller silent for LINK_TIMEOUT_S           -> link counted as lost; the
                                                        barrel just holds its position.
    * Holding the switch up or down gives ONE step, not a continuous spin.

WIRING (barrel servo)
    plug the servo into the SERVO section of the DroneBlocks board, in the row
    named by BOARD_SERVO_ROW below (row 0 by default). The DEXI software on the Pi
    already knows which Pi pin each row is, so you never need a GPIO number.
    (Direct-GPIO mode, DRIVE_MODE = "gpio", is the fallback: then the signal wire
    goes to Pi BCM pin SERVO_PIN, power to 5 V, ground to a Pi ground.)

START AT BOOT: see install_autostart.sh (systemd service).
"""
import os
import threading
import time

# ---------------------------------------------------------------------------
# SETTINGS - every value the barrel behaviour depends on, with its meaning.
# ---------------------------------------------------------------------------

# --- Where the servo output goes (EDIT THIS SECTION to move the output) ---------
BOARD_SERVO_ROW = int(os.environ.get("AVR_BALL_ROW", "0"))
"""WHICH ROW of the DroneBlocks board's SERVO section the barrel servo is plugged
into. 0 = the row you said it is in. Change this number (or set AVR_BALL_ROW) to
send the output to a different row. This is the same row/"servo id" the Node-RED
flow used (its "servo 0" block)."""

DRIVE_MODE = os.environ.get("AVR_BALL_DRIVE", "dexi")
"""How the pulse is sent. "dexi" (default): ask the DEXI software to move the servo
in board row BOARD_SERVO_ROW, through ROS service /dexi/servo_control. "gpio":
drive a Pi GPIO pin directly (uses SERVO_PIN below, needs gpiozero)."""

DEXI_SERVO_SERVICE = "/dexi/servo_control"
"""ROS service name DEXI uses to move a servo (request: row number + angle)."""

DEXI_SERVO_SERVICE_TYPE = "dexi_interfaces/srv/ServoControl"
"""ROS message type of that service."""

SERVO_PIN = int(os.environ.get("AVR_BALL_PIN", "12"))
"""ONLY for DRIVE_MODE = "gpio": the Pi BCM (GPIO) number of the servo's signal
wire (not the physical pin number)."""

SERVO_RANGE_DEG = float(os.environ.get("AVR_BALL_RANGE", "180"))
"""Total sweep of the servo in degrees, i.e. the biggest angle the barrel can be sent
to. 180 for a standard servo (and the DEXI servo service); use 270 only for a
270 degree servo in "gpio" mode."""

MIN_PULSE_S = 0.0005
"""("gpio" mode only) Pulse width in seconds (0.5 ms) that puts the servo at 0 degrees."""

MAX_PULSE_S = 0.0025
"""("gpio" mode only) Pulse width in seconds (2.5 ms) that puts the servo at
SERVO_RANGE_DEG."""

# --- Barrel motion ----------------------------------------------------------
STEP_ANGLE_DEG = 60.0
"""Degrees the barrel turns for each flick of the switch (up or down)."""

UP_DIRECTION = -1
"""Which way a flick UP turns the barrel: -1 = left (toward 0 degrees),
+1 = right. A flick DOWN always turns the opposite way."""

HOME_ANGLE_DEG = float(os.environ.get("AVR_BALL_HOME", "0"))
"""Servo angle where the barrel starts: the first hole lined up at power-on and
after every (re)connect. Adjust if the barrel's start isn't at servo angle 0."""

# (The barrel never moves past 0 or SERVO_RANGE_DEG: a flick that would go past
# either end is ignored and logged.)

# --- Controller input -------------------------------------------------------
ROS_TOPIC = "/fmu/out/manual_control_setpoint"
"""ROS topic where PX4 publishes the radio channels."""

SWITCH_CHANNEL = os.environ.get("AVR_BALL_AUX", "aux2")
"""Which PX4 channel field the SWC switch arrives on. It depends on your
PX4 RC_MAP_AUX* settings; check with `ros2 topic echo` while flicking the switch."""

SWITCH_UP_ABOVE = 0.5
"""Switch counts as UP when its value rises above this (full up is about +1)."""

SWITCH_DOWN_BELOW = -0.5
"""Switch counts as DOWN when its value falls below this (full down is about -1)."""

SWITCH_CENTER_WITHIN = 0.2
"""After a flick, the switch must come back to center (value between -this and
+this; center is about 0) before the next flick can count. The gap between this
and the UP/DOWN thresholds stops electrical noise near a threshold from
registering as extra flicks."""

LINK_TIMEOUT_S = 0.5
"""Seconds of controller silence after which the link counts as lost."""


# ---------------------------------------------------------------------------
# Servo driver
# ---------------------------------------------------------------------------
class DexiServo:
    """The barrel's servo, moved through the DEXI software (DRIVE_MODE "dexi").

    Sends a ROS service call: "servo in board row BOARD_SERVO_ROW, go to this
    angle". DEXI turns that into the real servo pulse on the Pi.
    """

    def __init__(self, ros, row=BOARD_SERVO_ROW):
        self.ros = ros
        self.row = row

    def move_to(self, angle):
        """Send the servo to `angle` degrees (0 .. SERVO_RANGE_DEG)."""
        self.ros.call_service(DEXI_SERVO_SERVICE, DEXI_SERVO_SERVICE_TYPE,
                              {"pin": self.row, "angle": int(round(angle))})
        print(f"[ball] servo row {self.row} -> {angle:g} deg")

    def release(self):
        """Nothing to release: DEXI keeps holding the last angle."""


class BarrelServo:
    """The barrel's servo on a Pi GPIO pin (via gpiozero), DRIVE_MODE "gpio".

    If gpiozero or the Pi hardware is missing (e.g. on a laptop) it only prints
    what it would have done, so the logic can be run and tested anywhere.
    """

    def __init__(self, pin=SERVO_PIN):
        self.pin = pin
        self._dev = None

    def move_to(self, angle):
        """Send the servo to `angle` degrees (0 .. SERVO_RANGE_DEG)."""
        if self._dev is None:
            try:
                from gpiozero import AngularServo
                self._dev = AngularServo(self.pin, min_angle=0,
                                         max_angle=SERVO_RANGE_DEG,
                                         min_pulse_width=MIN_PULSE_S,
                                         max_pulse_width=MAX_PULSE_S)
            except Exception as exc:
                print(f"[ball] servo BCM {self.pin} -> {angle:g} deg (no servo: {exc})")
                return
        self._dev.angle = angle
        print(f"[ball] servo BCM {self.pin} -> {angle:g} deg")

    def release(self):
        """Stop sending the pulse (servo goes limp). Used only at shutdown."""
        if self._dev is not None:
            self._dev.detach()
            self._dev.close()
            self._dev = None


def make_servo(ros):
    """The servo driver chosen by DRIVE_MODE."""
    if DRIVE_MODE == "gpio":
        return BarrelServo()
    return DexiServo(ros)


# ---------------------------------------------------------------------------
# Controller logic
# ---------------------------------------------------------------------------
class BallDropper:
    def __init__(self, ros, servo=None, clock=time.monotonic):
        self.ros = ros                       # needs .subscribe(topic, callback)
        self.servo = servo or make_servo(ros)
        self._clock = clock                  # swappable so simulations control time
        self.angle = None                    # barrel angle we last commanded; None = unknown
        self.steps = 0                       # net steps from HOME (+ = right, - = left)
        self._switch_armed = False           # True when the next UP counts as a flick
        self._last_rx = None                 # clock() time of the last valid message
        self._link = False                   # True while the controller is connected
        self._stop = threading.Event()

    # -- lifecycle ---------------------------------------------------------
    def start(self):
        print(f"[ball] waiting for controller on {ROS_TOPIC}")
        self.ros.subscribe(ROS_TOPIC, self.on_rc)
        threading.Thread(target=self._watchdog, daemon=True).start()

    def stop(self):
        self._stop.set()
        self.servo.release()

    # -- link tracking ---------------------------------------------------------
    @property
    def link_ok(self):
        """True while valid controller data has arrived within LINK_TIMEOUT_S."""
        return (self._last_rx is not None
                and self._clock() - self._last_rx <= LINK_TIMEOUT_S)

    def _watchdog(self):
        while not self._stop.wait(LINK_TIMEOUT_S / 2):
            self.check_link()

    def check_link(self):
        """Mark the link lost if the controller has gone quiet. The barrel holds."""
        if self._link and not self.link_ok:
            self._link = False
            print("[ball] controller link LOST; barrel holds position")

    # -- motion ------------------------------------------------------------
    def go_home(self):
        """Put the barrel at HOME_ANGLE_DEG and reset the step count."""
        self.steps = 0
        self.angle = HOME_ANGLE_DEG
        self.servo.move_to(self.angle)

    def step(self, direction):
        """Turn the barrel one STEP_ANGLE_DEG: direction -1 = left, +1 = right.
        A step that would pass either end of the servo's travel is ignored."""
        side = "left" if direction < 0 else "right"
        target = self.angle + direction * STEP_ANGLE_DEG
        if target < -1e-9 or target > min(SERVO_RANGE_DEG, 360) + 1e-9:
            print(f"[ball] {side} flick ignored: {target:g} deg is past the end of travel "
                  f"(0..{min(SERVO_RANGE_DEG, 360):g}); barrel stays at {self.angle:g} deg")
            return
        self.steps += direction
        self.angle = target
        print(f"[ball] {side} flick: barrel -> {target:g} deg")
        self.servo.move_to(target)

    # -- controller messages -----------------------------------------------
    def on_rc(self, payload):
        """Called for every PX4 manual_control_setpoint message (a dict)."""
        payload = payload or {}
        if payload.get("valid") is False:      # PX4 says the radio isn't live: ignore it
            return
        value = payload.get(SWITCH_CHANNEL)
        if value is None:                      # message doesn't carry our channel
            return
        self._last_rx = self._clock()

        if not self._link:                     # first message after (re)connect
            self._link = True
            print("[ball] controller link UP")
            self.go_home()
            # A switch already up/down must not count; wait for it to return to center.
            self._switch_armed = abs(value) < SWITCH_CENTER_WITHIN
            return

        if abs(value) < SWITCH_CENTER_WITHIN:  # back at center: ready again
            self._switch_armed = True
        elif self._switch_armed and (value > SWITCH_UP_ABOVE or value < SWITCH_DOWN_BELOW):
            self._switch_armed = False         # one step per flick, not while held
            self.step(UP_DIRECTION if value > SWITCH_UP_ABOVE else -UP_DIRECTION)
