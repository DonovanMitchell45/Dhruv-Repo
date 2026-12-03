"""Dropper 2: the colour sequence, for the DIYmall TD-8135MG 35 kg digital servo.

DROPPER 1 is flows/servo_control.py - the ORIGINAL funnel code (git commit d63ef27),
unchanged: Green / Blue 60 deg out and back, for the small Arduino servo. Nothing in this
file changes it. The dashboard's "Dropper 1" / "Dropper 2" buttons only choose which of
the two the Green / Blue / Red buttons go to (DropperSwitch below). Only one servo is
plugged in at a time, on the same servo pin.

DROPPER 2 (ColourSequence) - the TD-8135MG 360 is a CONTINUOUS-rotation servo with no
position feedback, so every turn is a TIMED SPIN from wherever it is (no origin):
    first press: Green - about 30 deg left, Blue - about 30 deg right, then stop.
    That direction is locked; then only the NEXT colour's button is shown and each press
    turns about 60 deg further the same way and stops (green, red, blue, green... or
    blue, red, green, blue...). No out-and-back. The time per degree comes from
    servo_control.MOVE_S / MOVE_DEG (AVR_SERVO_MOVE_S) - calibrate it once.

Switching dropper only starts the colour sequence over; it sends nothing to the servo.
"""
import threading

import flows.servo_control as sc

FIRST_TURN_DEG = 30
NEXT_TURN_DEG = 60
COLOR_CYCLES = {"green": ("green", "red", "blue"), "blue": ("blue", "red", "green")}


class ColourSequence:
    name = "Dropper 2"

    def __init__(self, dropper1, ros):
        self.d1 = dropper1                # Dropper 1: shares its funnel position and swap box
        self.ctx = dropper1.ctx
        self.dexi = dropper1.dexi
        self.ros = ros
        self._lock = threading.RLock()
        self._seq = None                  # None until the first press, then
                                          # (angle sign, side, cycle, current colour)
        self._emit_seq()

    # -- the sequence -----------------------------------------------------------
    def next_color(self):
        """The only colour the next press may pick (None = first press: Green or Blue)."""
        if self._seq is None:
            return None
        _, _, cycle, current = self._seq
        return cycle[(cycle.index(current) + 1) % len(cycle)]

    def _emit_seq(self):
        if self._seq is None:
            self.ctx.bus.emit("funnel_color", "none yet (default position)")
            self.ctx.bus.emit("next_color", None)
        else:
            self.ctx.bus.emit("funnel_color", self._seq[3])
            self.ctx.bus.emit("next_color", {"color": self.next_color(),
                                             "deg": NEXT_TURN_DEG, "side": self._seq[1]})

    def reset(self):
        with self._lock:
            self._seq = None
            self._emit_seq()

    def pick_color(self, color):
        """First press (green / blue): FIRST_TURN_DEG that way, which locks the direction.
        After that only next_color() is accepted: NEXT_TURN_DEG further the same way."""
        with self._lock:
            label = str(color).capitalize()
            if self.d1._dropping:
                print(f"[dropper2] {label}: ignored - a Dropper 1 ball drop is in progress")
                return
            if not self._can_move(label):
                return
            prev = self._seq
            if prev is None:
                if color not in COLOR_CYCLES:
                    print(f"[dropper2] {label}: ignored - the first colour must be Green or Blue")
                    self._note("The first colour must be Green or Blue.")
                    return
                side = "left" if color == "green" else "right"
                sign = (-1 if side == "left" else +1) * self.d1.flip
                deg, cycle = FIRST_TURN_DEG, COLOR_CYCLES[color]
            else:
                sign, side, cycle, _ = prev
                if color != self.next_color():
                    print(f"[dropper2] {label}: ignored - the next colour is {self.next_color()}")
                    self._note(f"{label} ignored: the next colour is {self.next_color()}.")
                    return
                deg = NEXT_TURN_DEG
            new = (sign, side, cycle, color)

            def undo():                   # the drone refused: we never got there
                with self._lock:
                    if self._seq == new:
                        self._seq = prev
                        self._emit_seq()

            # Continuous servo: the turn is a timed spin, from wherever the servo is now.
            seconds = deg * sc.MOVE_S / sc.MOVE_DEG
            print(f"[dropper2] {label}: about {deg} deg {side} ({seconds:.2f} s)")
            if not self.d1.spin_for(sign, seconds, f"{label} ({deg} deg {side})", on_reject=undo):
                return
            self._seq = new
            if prev is None:
                print(f"[dropper2] direction locked: every colour from now on turns "
                      f"{NEXT_TURN_DEG} deg {side}")
            self._emit_seq()

    def _can_move(self, label):
        if not getattr(self.dexi, "local", None) and not self.ros.connected:
            print(f"[dropper2] {label}: NOT done - drone not connected")
            self._note("Not moved - drone not connected.")
            return False
        return True

    def _note(self, text):
        self.ctx.bus.emit("servo_note", text)


class DropperSwitch:
    """The dashboard's Dropper 1 / Dropper 2 buttons and the colour buttons.

    Dropper 1: exactly the original handlers - Green = dropper1.drop_one(-1),
    Blue = dropper1.drop_one(+1). Dropper 2: ColourSequence.pick_color."""

    def __init__(self, dropper1, dropper2, mode=1):
        self.d1, self.d2 = dropper1, dropper2
        self.mode = 2 if mode == 2 else 1
        self.d1.ctx.bus.emit("dropper_mode", self.mode)

    def press(self, color):
        if self.mode == 1:
            if color == "green":
                self.d1.drop_one(-1)
            elif color == "blue":
                self.d1.drop_one(+1)
            else:
                print(f"[dropper] {color}: ignored - only Dropper 2 has that button")
        else:
            self.d2.pick_color(color)

    def set_mode(self, mode):
        mode = 2 if int(mode) == 2 else 1
        if mode == self.mode:
            self.d1.ctx.bus.emit("dropper_mode", mode)
            return
        if self.d1._dropping:
            print(f"[dropper] Dropper {mode}: ignored - a ball drop is in progress")
            self.d1.ctx.bus.emit("dropper_mode", self.mode)
            return
        self.mode = mode
        print(f"[dropper] Dropper {mode} selected ("
              + ("original Green/Blue out and back, Arduino servo" if mode == 1
                 else "colour sequence, TD-8135MG servo") + ")")
        self.d1.ctx.bus.emit("dropper_mode", mode)
        self.d2.reset()                    # no origin: switching sends nothing to the servo
