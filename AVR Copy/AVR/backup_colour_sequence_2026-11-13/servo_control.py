"""Servo Control: the funnel servo, driven only from this computer's dashboard.

START-UP: the first thing the program does, as soon as the drone is reachable, is
move the funnel to START_ANGLE_DEG (90, the middle - from the end it usually rests
at that is a 90 deg move left) and take that as the default position. Once.

THE DASHBOARD (pick_color, see COLOUR SEQUENCE below; servo treated as full 360):
    first press: Green - 30 deg left and stay, Blue - 30 deg right and stay.
    That direction is locked; then only the NEXT colour's button is shown and each
    press turns 60 deg further the same way and stays (green, red, blue, green...
    or blue, red, green, blue...). No out-and-back. Restart the program to start over.
(drop_one below - out and back - is no longer wired to a button.) The servo can't
report its position, so the default position is the angle it was sent at start-up
(change START_ANGLE_DEG with AVR_SERVO_HOME). On this funnel LEFT is the bigger
angles (LEFT_IS_BIGGER_ANGLE); the dashboard's "swap left/right" reverses that. (The other methods
below - toggle, sweep, nudge, turn - are not wired to any button; they're kept
for scripts, tests and the disabled controller code.)

The servo is moved through the same Dexi facade as the container pusher, so it
reaches the drone over rosbridge (or the Pi's own pins with AVR_LOCAL_HW=1). The
dashboard also shows whether the drone link (rosbridge) is up.

Buttons on the dashboard:
    Green   - turn COLOR_TURN_DEG (60) to the LEFT  (toward MIN_ANGLE_DEG)
    Blue    - turn COLOR_TURN_DEG (60) to the RIGHT (toward MAX_ANGLE_DEG)
    Toggle  - go straight back to where it started (START_ANGLE_DEG); also stops
              a continuous move
    Left    - continuous: click to start turning left at SWEEP_DEG_PER_S
              (15 deg/s), click again to stop
    Right   - same, turning right. Clicking the other direction switches;
              Green, Blue, Toggle, reaching an end or losing the drone link stop it.
    Drop 1 ball (Green side / Blue side) - snap drop_deg (30 or 60, the dashboard's
              Move size) open to that side, hold the open time so one ball falls,
              snap back. The open time is AUTOMATIC by default: the fastest that still
              lets the servo get there (its travel time at SERVO_DEG_PER_S plus
              FASTEST_DWELL_S), so a 30 deg move closes sooner than a 60 deg one. The
              slider overrides it. Other buttons are ignored while it's moving.

The range is 0-360 deg. Standard hobby servos only turn 180 deg, and DEXI's
servo service may refuse angles above 180: if it does, the dashboard shows
"Drone rejected the move" and the run log has a [servo] drone REJECTED line.

The code can't read the servo's real position back, so it tracks the last angle
it sent. It assumes the servo starts at START_ANGLE_DEG (the dashboard says so
until Toggle has been pressed once, which really moves it there). While the
drone link is down the buttons don't change the angle (nothing could reach the
servo), and the dashboard says why.

Which way is "left"? Bigger angles are "right" (Blue). If your servo is mounted
so bigger angles turn the other way, tick "Swap left/right" on the dashboard
(or start with AVR_SERVO_FLIP=1): Green, Blue, Drop and Left/Right then all go
the other way. The angle shown and sent is still the real servo angle.
"""
import os
import threading
import time

SERVO_PIN = 0              # DEXI servo number = row of the board's servo section (0 = first row)
MIN_ANGLE_DEG = 0          # lowest angle the buttons will send
MAX_ANGLE_DEG = 360        # highest angle the buttons will send
STEP_DEG = 30              # degrees per nudge() (kept for scripts/tests; buttons use the below)
COLOR_TURN_DEG = 60        # Green turns this far left, Blue this far right
START_ANGLE_DEG = int(os.environ.get("AVR_SERVO_HOME", "90"))   # where it started: assumed position at power-on, and where
                           # Toggle sends it. In the middle so Green (-60) and Blue (+60)
                           # both have room (0 would leave no room to go left).
SWEEP_DEG_PER_S = 15       # continuous Left / Right speed
SWEEP_TICK_S = 0.2         # one small move this often (15 deg/s -> 3 deg per tick)
DROP_DEG = 60              # Drop 1 ball: how far it snaps open (one hole over)
DROP_DEG_CHOICES = (30, 60)    # the dashboard's "Move size" switch
# Open time (from the "open" command to the "close" command). None = FASTEST: the
# servo's own travel to the position plus a short dwell, worked out from its speed.
# The servo can't be told to turn faster; this is as short as the open time can be
# while it still gets there. A number (seconds, or the slider) fixes it instead.
SERVO_DEG_PER_S = float(os.environ.get("AVR_SERVO_SPEED", "500"))   # typical hobby servo: 0.12 s per 60 deg
FASTEST_DWELL_S = 0.05     # extra time open once it's there, so the ball can fall
DROP_HOLD_S = None
DROP_HOLD_MIN_S, DROP_HOLD_MAX_S = 0.05, 2.0


# COLOUR SEQUENCE (the dashboard's buttons). The servo is treated as a full 360 deg
# one. The holes go green, red, blue, green, red, blue... 60 deg apart, and the
# default position sits half-way between a green and a blue hole:
#   first press  Green or Blue -> turn FIRST_TURN_DEG (30) that way and STAY there.
#                That direction is then locked in for good.
#   every press after that      -> turn NEXT_TURN_DEG (60) further the same way,
#                to the next colour, and stay. Started on Green: green, red, blue,
#                green...  Started on Blue: blue, red, green, blue...
# The dashboard only shows the button for the next colour. No out-and-back.
FIRST_TURN_DEG = 30
NEXT_TURN_DEG = 60
COLOR_CYCLES = {"green": ("green", "red", "blue"), "blue": ("blue", "red", "green")}


def wrap(angle):
    """Full 360 deg servo: an angle past either end comes round the other side."""
    return angle if MIN_ANGLE_DEG <= angle <= MAX_ANGLE_DEG else angle % 360


def fastest_hold(degrees):
    """Shortest sensible open time for a move of `degrees`: travel + dwell."""
    return max(DROP_HOLD_MIN_S, abs(degrees) / SERVO_DEG_PER_S + FASTEST_DWELL_S)
LINK_POLL_S = 1.0          # how often the drone link status is refreshed
REPLY_TIMEOUT_S = 2.0      # no answer from the drone this long after a move: say so
                           # (the drone usually answers in ~30 ms)
FLIP_DEFAULT = os.environ.get("AVR_SERVO_FLIP", "0") == "1"   # start with left/right swapped
LEFT_IS_BIGGER_ANGLE = os.environ.get("AVR_LEFT_IS_BIGGER", "1") == "1"
                           # this funnel turns LEFT when the angle gets bigger (Green = left)


def clamp(angle):
    return max(MIN_ANGLE_DEG, min(MAX_ANGLE_DEG, angle))


class ServoControl:
    name = "Servo Control"

    def __init__(self, ctx, dexi, ros):
        self._move_seq = 0             # newest move; older answers don't touch the note
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        self._stop = threading.Event()
        self._lock = threading.RLock()   # re-entrant: a rejection can arrive while a move holds it
        self._sweep_dir = 0              # continuous move: -1 left, +1 right, 0 stopped
        self._sweep_gen = 0              # bumps on every start/stop so an old sweep thread quits
        self._dropping = False           # True for the fraction of a second a drop takes
        self._drop_at = 0.0
        self.drop_hold_s = DROP_HOLD_S   # None = fastest (automatic), else seconds
        self.drop_deg = DROP_DEG
        self._user_flip = -1 if FLIP_DEFAULT else 1   # the dashboard's "swap left/right" box
        self._need_init = False                 # True from start() until the start-up move is sent
        self._synced = False                    # True once Toggle has really moved it to START
        self._seq = None                        # colour sequence: None until the first press,
                                                # then (angle sign, side, cycle, current colour)
        self._emit_seq()
        self._emit_hold()
        ctx.bus.emit("drop_deg", DROP_DEG)
        ctx.bus.emit("servo_flip", FLIP_DEFAULT)
        ctx.set("servo_angle", START_ANGLE_DEG)
        ctx.bus.emit("servo_angle", START_ANGLE_DEG)
        ctx.bus.emit("servo_motion", "stopped")
        ctx.bus.emit("servo_sync", "Waiting for the drone: when it connects the funnel moves to "
                                   f"{START_ANGLE_DEG}\u00b0, and that becomes the default position.")

    def start(self):
        self._need_init = True
        threading.Thread(target=self._watch_link, daemon=True).start()

    def _startup_move(self):
        """The first thing the program does once the drone is reachable: send the
        funnel to START_ANGLE_DEG and take that as the default position. Once."""
        with self._lock:
            if not self._need_init:
                return
            print(f"[servo] Start-up: moving the funnel to {START_ANGLE_DEG} deg - "
                  f"this is the default position")
            self.ctx.bus.emit("servo_motion", "starting up")
            sent = self._move(START_ANGLE_DEG, "Start-up")
            self.ctx.bus.emit("servo_motion", "stopped")
            if sent:
                self._need_init = False
                self.ctx.bus.emit("servo_sync", self._sync_text())

    def stop(self):
        self.stop_sweep("shutdown")
        self._stop.set()

    # -- dashboard entry points -----------------------------------------
    def toggle(self):
        """Go straight back to where it started."""
        with self._lock:
            if self._busy("Toggle"):
                return
            self.stop_sweep("Toggle")
            if self._move(START_ANGLE_DEG, "Toggle") and not self._synced:
                self._synced = True               # now it really is at START_ANGLE_DEG
                self.ctx.bus.emit("servo_sync", "")

    def _sync_text(self):
        if self._need_init:
            return (f"Waiting for the drone: when it connects the funnel moves to "
                    f"{START_ANGLE_DEG}\u00b0, and that becomes the default position.")
        return f"Default position: {START_ANGLE_DEG}\u00b0 (set when the program started)."

    @property
    def flip(self):
        """Sign applied to "left = -1" to get the angle change: -1 when left means bigger
        angles (this funnel), reversed again by the dashboard's swap box."""
        return self._user_flip * (-1 if LEFT_IS_BIGGER_ANGLE else 1)

    def set_flip(self, on):
        """Dashboard checkbox: swap which way Green / Blue / Drop / Left / Right turn."""
        with self._lock:
            self._user_flip = -1 if on else 1
            print(f"[servo] left/right {'SWAPPED' if on else 'normal'} "
                  f"(Green/left = {'bigger' if self.flip < 0 else 'smaller'} angles)")
            self.ctx.bus.emit("servo_flip", bool(on))

    def green(self):
        """Green: COLOR_TURN_DEG to the left."""
        with self._lock:
            if self._busy("Green"):
                return
            self.stop_sweep("Green")
            self.turn(-COLOR_TURN_DEG * self.flip, "Green")

    def blue(self):
        """Blue: COLOR_TURN_DEG to the right."""
        with self._lock:
            if self._busy("Blue"):
                return
            self.stop_sweep("Blue")
            self.turn(+COLOR_TURN_DEG * self.flip, "Blue")

    def drop_one(self, direction):
        """Drop 1 ball: snap DROP_DEG to one side (-1 Green side, +1 Blue side),
        hold drop_hold_s so one ball falls, then snap straight back to where it
        was. The servo itself always moves at its top speed; drop_hold_s is the
        part that decides how many balls get through."""
        with self._lock:
            if self._busy("Drop"):
                return
            self.stop_sweep("Drop")
            if not getattr(self.dexi, "local", None) and not self.ros.connected:
                print("[servo] Drop: NOT done - drone not connected")
                self._note("Not moved - drone not connected.")
                return
            if self._need_init:
                print("[servo] Drop: ignored - the funnel is still going to its default position")
                self._note("Starting up: wait for the funnel to reach its default position.")
                return
            home = self.ctx.get("servo_angle")
            target = home + direction * self.flip * self.drop_deg
            side = "Green side" if direction < 0 else "Blue side"
            if not MIN_ANGLE_DEG <= target <= MAX_ANGLE_DEG:
                print(f"[servo] Drop ({side}): ignored - {target} deg is past the end of travel")
                self._note(f"Drop ignored: no room on the {side} ({home}°).")
                return
            self._dropping = True
            hold = self._hold_now()
            how = "fastest" if self.drop_hold_s is None else "set"
            print(f"[servo] Drop 1 ball ({side}): {home} -> {target} deg, "
                  f"open {hold:.2f} s ({how}), back to {home}")
            self.ctx.bus.emit("servo_motion", "dropping 1 ball")
            self._drop_at = time.monotonic()
            self._move(target, "Drop open", quiet=True, reply_log=True)
        threading.Thread(target=self._drop_return, args=(home, hold), daemon=True).start()

    def _drop_return(self, home, hold):
        time.sleep(max(0.0, self._drop_at + hold - time.monotonic()))
        with self._lock:
            self._move(home, "Drop close", quiet=True, reply_log=True)
            self._dropping = False
            self.ctx.bus.emit("servo_motion", "stopped")
            self._note("")
            print(f"[servo] Drop done: back at {home} deg after "
                  f"{time.monotonic() - self._drop_at:.2f} s")

    # -- colour sequence (the dashboard's Green / Blue, then Red / Green / Blue) ----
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

    def pick_color(self, color):
        """Dashboard colour button. First press (green / blue): FIRST_TURN_DEG that
        way, which locks the direction. After that only next_color() is accepted:
        NEXT_TURN_DEG further the same way. The funnel stays where it lands."""
        with self._lock:
            label = str(color).capitalize()
            if self._busy(label):
                return
            self.stop_sweep(label)
            if not getattr(self.dexi, "local", None) and not self.ros.connected:
                print(f"[servo] {label}: NOT done - drone not connected")
                self._note("Not moved - drone not connected.")
                return
            if self._need_init:
                print(f"[servo] {label}: ignored - the funnel is still going to its default position")
                self._note("Starting up: wait for the funnel to reach its default position.")
                return
            prev = self._seq
            if prev is None:
                if color not in COLOR_CYCLES:
                    print(f"[servo] {label}: ignored - the first colour must be Green or Blue")
                    return
                side = "left" if color == "green" else "right"
                sign = (-1 if side == "left" else +1) * self.flip
                deg, cycle = FIRST_TURN_DEG, COLOR_CYCLES[color]
            else:
                sign, side, cycle, _ = prev
                if color != self.next_color():
                    print(f"[servo] {label}: ignored - the next colour is {self.next_color()}")
                    self._note(f"{label} ignored: the next colour is {self.next_color()}.")
                    return
                deg = NEXT_TURN_DEG
            old = self.ctx.get("servo_angle")
            target = wrap(old + sign * deg)
            new = (sign, side, cycle, color)

            def undo():                       # the drone refused: we never got there
                with self._lock:
                    if self._seq == new:
                        self._seq = prev
                        self._emit_seq()

            self._seq = new                   # set first, so a refusal can undo it
            if not self._move(target, f"{label} ({deg} deg {side})", on_reject=undo):
                self._seq = prev
                return
            if prev is None:
                print(f"[servo] direction locked: every colour from now on turns {NEXT_TURN_DEG} deg {side}")
            self._emit_seq()

    def _hold_now(self):
        """Open time for the next drop: the fixed one, or the fastest for this move size."""
        return fastest_hold(self.drop_deg) if self.drop_hold_s is None else self.drop_hold_s

    def _emit_hold(self):
        self.ctx.bus.emit("drop_hold_ms", int(round(self._hold_now() * 1000)))
        self.ctx.bus.emit("drop_hold_auto", self.drop_hold_s is None)

    def set_drop_hold(self, ms):
        """Dashboard slider / preset: fix how long the funnel stays open for one ball."""
        try:
            seconds = float(ms) / 1000.0
        except (TypeError, ValueError):
            print(f"[servo] open time {ms!r} is not a number - kept {self._hold_now():.2f} s")
            return
        self.drop_hold_s = max(DROP_HOLD_MIN_S, min(DROP_HOLD_MAX_S, seconds))
        print(f"[servo] open time fixed at {self.drop_hold_s:.2f} s")
        self._emit_hold()

    def set_drop_auto(self):
        """Dashboard "Fastest" button: back to the automatic (fastest) open time."""
        self.drop_hold_s = None
        print(f"[servo] open time: fastest (automatic, {self._hold_now():.2f} s for {self.drop_deg} deg)")
        self._emit_hold()

    def set_drop_deg(self, degrees):
        """Dashboard "Move size" switch: 30 or 60 deg out and back for Green / Blue."""
        try:
            value = int(float(degrees))
        except (TypeError, ValueError):
            value = None
        if value not in DROP_DEG_CHOICES:
            print(f"[servo] move size {degrees!r} not allowed (choose from {DROP_DEG_CHOICES}) - kept {self.drop_deg}")
            self.ctx.bus.emit("drop_deg", self.drop_deg)
            return
        self.drop_deg = value
        print(f"[servo] move size is now {value} deg (applies to the next press)")
        self.ctx.bus.emit("drop_deg", value)
        self._emit_hold()

    def _busy(self, what):
        """A drop takes a fraction of a second: ignore other buttons until it's back."""
        if self._dropping:
            print(f"[servo] {what}: ignored - a ball drop is in progress")
            return True
        return False

    def sweep(self, direction):
        """Left/Right buttons: toggle a continuous move (-1 left, +1 right) at
        SWEEP_DEG_PER_S. Same direction again = stop; other direction = switch."""
        with self._lock:
            if self._busy("Left" if direction < 0 else "Right"):
                return
            if self._sweep_dir == direction:
                self.stop_sweep("Left" if direction < 0 else "Right")
                return
            if not getattr(self.dexi, "local", None) and not self.ros.connected:
                print("[servo] continuous move NOT started - drone not connected")
                self._note("Not moved - drone not connected.")
                return
            side = "left" if direction < 0 else "right"
            self._sweep_dir = direction
            self._sweep_gen += 1
            gen = self._sweep_gen
            print(f"[servo] continuous {side} at {SWEEP_DEG_PER_S} deg/s from "
                  f"{self.ctx.get('servo_angle')} deg")
            self.ctx.bus.emit("servo_motion", f"moving {side} ({SWEEP_DEG_PER_S}\u00b0/s)")
            self._note("")
        threading.Thread(target=self._sweep_loop, args=(direction, gen), daemon=True).start()

    def stop_sweep(self, why):
        with self._lock:
            if not self._sweep_dir:
                return
            self._sweep_dir = 0
            self._sweep_gen += 1
            print(f"[servo] continuous move stopped ({why}) at {self.ctx.get('servo_angle')} deg")
            self.ctx.bus.emit("servo_motion", "stopped")

    def _sweep_loop(self, direction, gen):
        step = SWEEP_DEG_PER_S * SWEEP_TICK_S
        pos = float(self.ctx.get("servo_angle"))
        next_tick = time.monotonic()
        while not self._stop.is_set():
            next_tick += SWEEP_TICK_S
            time.sleep(max(0.0, next_tick - time.monotonic()))
            with self._lock:
                if gen != self._sweep_gen:            # stopped / switched meanwhile
                    return
                if not getattr(self.dexi, "local", None) and not self.ros.connected:
                    self.stop_sweep("drone link lost")
                    return
                pos = max(MIN_ANGLE_DEG, min(MAX_ANGLE_DEG, pos + direction * self.flip * step))
                angle = round(pos)
                if angle != self.ctx.get("servo_angle"):
                    self._move(angle, "Left" if direction < 0 else "Right", quiet=True)
                if pos in (MIN_ANGLE_DEG, MAX_ANGLE_DEG):
                    self.stop_sweep(f"reached the end, {angle} deg")
                    self._note(f"Reached the end of travel ({angle}\u00b0).")
                    return

    def nudge(self, direction):
        """direction -1 = Left (toward MIN), +1 = Right (toward MAX)."""
        with self._lock:
            self._move(clamp(self.ctx.get("servo_angle") + direction * STEP_DEG),
                       "Left" if direction < 0 else "Right")

    def turn(self, degrees, source):
        """Turn by `degrees` (- = left, + = right): Green / Blue.
        A turn that would pass either end is skipped, not shortened."""
        with self._lock:
            old = self.ctx.get("servo_angle")
            target = old + degrees
            if not MIN_ANGLE_DEG <= target <= MAX_ANGLE_DEG:
                print(f"[servo] {source}: ignored - {target} deg is past the end of travel "
                      f"({MIN_ANGLE_DEG}..{MAX_ANGLE_DEG}); servo stays at {old} deg")
                self._note(f"{source} ignored: already at the end ({old}°).")
                return
            self._move(target, source)

    def go_home(self, source):
        """Send the servo to its place of origin (same as Toggle)."""
        with self._lock:
            self._move(START_ANGLE_DEG, source)

    # -- internals ------------------------------------------------------
    def _move(self, angle, button, quiet=False, reply_log=None, on_reject=None):
        """quiet=True (continuous moves, 5 per second) leaves the [servo] line out;
        reply_log (default: not quiet) controls the SENT / drone-OK lines. Drops use
        quiet=True, reply_log=True so the drone's answer to each is in the log.
        Failures are always logged. Returns True if the command was sent."""
        reply_log = (not quiet) if reply_log is None else reply_log
        old = self.ctx.get("servo_angle")
        if not getattr(self.dexi, "local", None) and not self.ros.connected:
            # Don't pretend: the real servo can't move, so keep showing where it
            # really is. (Moving the number anyway let the screen drift away from
            # the servo, and the first click after reconnecting jumped it.)
            print(f"[servo] {button}: NOT moved - drone not connected (servo stays at {old} deg)")
            self._note(f"Not moved - drone not connected. Servo is still at {old}°.")
            return False
        note = " (already at limit)" if angle == old else ""
        if not quiet:
            print(f"[servo] {button}: servo {SERVO_PIN} {old} -> {angle} deg{note}")
        # The dashboard must not say "moved" just because we SENT it: say "waiting", then
        # what the drone answered - or that it didn't answer at all (2026-11-13: the drone
        # went silent and the screen still showed every move as done).
        self._move_seq += 1
        seq = self._move_seq
        answered = threading.Event()

        def ok(_reply):
            answered.set()
            if seq == self._move_seq:
                self._note(f"Drone accepted {angle}°. (It can't tell whether the servo really "
                           f"turned - if it didn't, check the servo's power and wiring.)")

        def errback(msg):
            answered.set()
            self._rejected(old, angle, msg)
            if on_reject:
                on_reject()

        def no_answer():
            if answered.is_set():
                return
            if reply_log or seq == self._move_seq:
                print(f"[servo] NO ANSWER from the drone {REPLY_TIMEOUT_S:g} s after the move to "
                      f"{angle} deg - the drone may be frozen, rebooting or out of Wi-Fi range")
            if seq == self._move_seq:
                self._note(f"No answer from the drone for the move to {angle}° - it may not have "
                           f"moved. Drone frozen / rebooting / out of Wi-Fi range?")

        self.dexi.servo(SERVO_PIN, angle, errback=errback, log=reply_log, callback=ok)
        self.ctx.set("servo_angle", angle)
        self.ctx.bus.emit("servo_angle", angle)
        self._note(f"Sent {angle}° - waiting for the drone to answer...")
        timer = threading.Timer(REPLY_TIMEOUT_S, no_answer)
        timer.daemon = True
        timer.start()
        return True

    def _rejected(self, old, angle, message):
        """The drone refused the move, so the servo is still at `old`: show that."""
        print(f"[servo] drone REJECTED move to {angle} deg: {message} (servo stays at {old} deg)")
        with self._lock:
            self.stop_sweep("drone rejected a move")
            if self.ctx.get("servo_angle") == angle:   # no newer click since
                self.ctx.set("servo_angle", old)
                self.ctx.bus.emit("servo_angle", old)
        self._note(f"Drone rejected the move to {angle}°: {message}")

    def _note(self, text):
        self.ctx.bus.emit("servo_note", text)

    def _watch_link(self):
        """Publish 'connected' / 'not connected' (and why) for the drone link on change."""
        last = last_detail = None
        while not self._stop.is_set():
            state = "connected" if self.ros.connected else "not connected"
            if state != last:
                last = state
                self.ctx.bus.emit("drone_link", state)
                if state == "connected":
                    self._note("")
                else:
                    self.stop_sweep("drone link lost")
            if state == "connected" and self._need_init:
                self._startup_move()          # first connect (or a retry if that send failed)
            detail = "" if state == "connected" else getattr(self.ros, "link_detail", "")
            if detail != last_detail:
                last_detail = detail
                self.ctx.bus.emit("drone_link_detail", detail)
            self._stop.wait(LINK_POLL_S)
