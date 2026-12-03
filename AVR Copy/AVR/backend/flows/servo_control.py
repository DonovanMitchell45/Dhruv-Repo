"""Servo Control: the funnel servo, driven only from this computer's dashboard.

NO ORIGIN: nothing is sent to the servo at start-up; every move starts from wherever the
servo is. The servo has no feedback wire, so the code never knows its real position.

TWO KINDS OF SERVO, ONE AT A TIME ON SERVO_PIN:
  * Positional (the small Arduino servo) - Dropper 1: Green / Blue snap drop_deg (30 or 60)
    open to one side, hold the open time, snap back (drop_one). One "close" attempt.
  * Continuous rotation (DIYmall TD-8135MG 360) - the angle is a SPEED: STOP_ANGLE stands
    still, further from it = faster. "Move 90" and Dropper 2 (flows/dropper2.py) are timed
    spins: spin_for() sends STOP_ANGLE +/- SPIN_DELTA, one timer later sends STOP_ANGLE.
    Calibrate AVR_SERVO_STOP (servo_find_stop.py) and AVR_SERVO_MOVE_S (seconds per 90 deg).

STOP (release): works in any state - cancels a pending move / drop close, sends STOP_ANGLE
(twice, STOP_REPEAT_S apart, in case the drone misses one) and cuts the servo's power if
AVR_SERVO_POWER_PIN names a GPIO that switches its supply. DEXI's /dexi/servo_control has
no "off" command, so without that GPIO (or AVR_LOCAL_HW=1) power can NOT be cut from here.

The servo is moved through the Dexi facade (rosbridge, or the Pi's own pins with
AVR_LOCAL_HW=1). "Swap left/right" (or AVR_SERVO_FLIP=1) reverses Green / Blue.
"""
import os
import threading
import time

SERVO_PIN = 0              # DEXI servo number = row of the board's servo section (0 = first row)
MIN_ANGLE_DEG = 0          # lowest angle the buttons will send
MAX_ANGLE_DEG = 360        # highest angle the buttons will send
STEP_DEG = 30              # degrees per nudge() (kept for scripts/tests; buttons use the below)
COLOR_TURN_DEG = 60        # Green turns this far left, Blue this far right
# CONTINUOUS-ROTATION servo: the "angle" is a speed. STOP_ANGLE is the value that makes it
# stand still (90 on a perfect servo, often 87-93 on a real one - find yours with
# servo_find_stop.py and set AVR_SERVO_STOP). The Move button spins SPIN_DELTA away from it
# for MOVE_S seconds (about MOVE_DEG degrees from WHEREVER the servo is - no origin, nothing
# is sent at start-up), then sends STOP_ANGLE. The TD-8135MG 360 has no position feedback,
# so the angle is by time only: calibrate MOVE_S against a mark on the horn.
STOP_ANGLE = int(os.environ.get("AVR_SERVO_STOP", "90"))
SPIN_DELTA = int(os.environ.get("AVR_SERVO_SPIN_DELTA", "30"))      # how far from STOP_ANGLE = how fast
MOVE_DEG = 30                                                       # what the Move button is meant to turn
MOVE_S = float(os.environ.get("AVR_SERVO_MOVE_S", "0.15"))          # spin time for ~MOVE_DEG degrees
# A lost "stop" means a continuous servo spins for ever, so:
LINK_CHECK_S = 1.0         # before spinning, the drone must answer within this long - else no move
STOP_CONFIRM_S = 0.4       # after "stop", the drone must confirm within this long - else send again
STOP_TRIES = 5             # ...at most this many times (bounded, not a loop)
# POWER CUT: DEXI has no "turn the servo off" command, so STOP can only really cut power
# through a GPIO that switches the servo's supply (relay / MOSFET). Set AVR_SERVO_POWER_PIN
# to that GPIO number: HIGH = servo powered, LOW = cut. Unset = no power switch known.
POWER_PIN = os.environ.get("AVR_SERVO_POWER_PIN")
START_ANGLE_DEG = int(os.environ.get("AVR_SERVO_HOME", str(STOP_ANGLE)))   # where it started: assumed position at power-on, and where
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


def fastest_hold(degrees):
    """Shortest sensible open time for a move of `degrees`: travel + dwell."""
    return max(DROP_HOLD_MIN_S, abs(degrees) / SERVO_DEG_PER_S + FASTEST_DWELL_S)
CLOSE_RETRY_S = 10.0       # a drop's "close" command is retried this long if the link is down
LINK_POLL_S = 1.0         # how often the drone link status is refreshed
FLIP_DEFAULT = os.environ.get("AVR_SERVO_FLIP", "0") == "1"   # start with left/right swapped
LEFT_IS_BIGGER_ANGLE = os.environ.get("AVR_LEFT_IS_BIGGER", "1") == "1"
                           # this funnel turns LEFT when the angle gets bigger (Green = left)


def clamp(angle):
    return max(MIN_ANGLE_DEG, min(MAX_ANGLE_DEG, angle))


class ServoControl:
    name = "Servo Control"

    def __init__(self, ctx, dexi, ros):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        self._stop = threading.Event()
        self._lock = threading.RLock()   # re-entrant: a rejection can arrive while a move holds it
        self._sweep_dir = 0              # continuous move: -1 left, +1 right, 0 stopped
        self._sweep_gen = 0              # bumps on every start/stop so an old sweep thread quits
        self._dropping = False           # True for the fraction of a second a drop takes
        self._spinning = False           # True while a timed spin (Move / Dropper 2) is running
        self._powered = None             # True/False once the power GPIO has been set
        self._cancel_drop = False        # set by Stop servo: a pending drop must not send "close"
        self._drop_at = 0.0
        self.drop_hold_s = DROP_HOLD_S   # None = fastest (automatic), else seconds
        self.drop_deg = DROP_DEG
        self._user_flip = -1 if FLIP_DEFAULT else 1   # the dashboard's "swap left/right" box
        self._need_init = False                 # True from start() until the start-up move is sent
        self._synced = False                    # True once Toggle has really moved it to START
        self._emit_hold()
        ctx.bus.emit("drop_deg", DROP_DEG)
        ctx.bus.emit("servo_flip", FLIP_DEFAULT)
        ctx.set("servo_angle", START_ANGLE_DEG)
        ctx.bus.emit("servo_angle", START_ANGLE_DEG)
        ctx.bus.emit("servo_motion", "stopped")
        ctx.bus.emit("servo_sync", self._sync_text())

    def start(self):
        # No origin: nothing is sent to the servo at start-up, so it stays where it is.
        threading.Thread(target=self._watch_link, daemon=True).start()

    def stop(self):
        self.stop_sweep("shutdown")
        self._stop.set()
        self._release()

    def release(self):
        """Dashboard STOP: stop the servo no matter what state we're in. Ignores the busy /
        link checks, cancels a pending move or drop "close", sends STOP_ANGLE until the drone
        confirms it (at most STOP_TRIES times), then cuts the power (POWER_PIN, or the pulses
        with AVR_LOCAL_HW=1; DEXI itself has no "off" command)."""
        self._cancel_drop = True
        self._need_init = False
        with self._lock:
            self._sweep_gen += 1                   # a pending move timer must not fire
            self.stop_sweep("Stop servo")
            self._dropping = False
            self._spinning = False
            print("[servo] STOP pressed")
            self._send_confirmed(STOP_ANGLE, self._sweep_gen, "STOP", then=self._power_off)

    def _power_off(self):
        """After the servo has been told to stop: cut its power, if there is a way to."""
        try:
            self._release()
            self._power(False)
        except Exception as exc:
            print(f"[servo] power cut FAILED ({exc})")
        if POWER_PIN is None and not getattr(self.dexi, "local", None):
            print("[servo] stopped, but POWER NOT CUT - no AVR_SERVO_POWER_PIN set "
                  "(DEXI can't switch the servo off by itself)")
            self._note("Stopped, but power is NOT cut: no power-switch GPIO set (AVR_SERVO_POWER_PIN).")
        self.ctx.bus.emit("servo_motion", "stopped" if POWER_PIN is None else "power cut")

    def _send_confirmed(self, angle, gen, label, tries=None, then=None):
        """Send `angle` (a stop / close) and make sure the drone got it: if it doesn't confirm
        within STOP_CONFIRM_S, send it again - at most STOP_TRIES times in all. `then()` runs
        once, after the confirmation or after the last try. A newer move (gen) cancels it."""
        tries = STOP_TRIES if tries is None else tries
        confirmed = threading.Event()
        with self._lock:
            if gen != self._sweep_gen:
                return
            first = tries == STOP_TRIES
            self._move(angle, f"{label} (stop)" if first else f"{label} (stop again, {tries} left)",
                       reply_log=True, on_ok=lambda _reply=None: confirmed.set())

        def check():
            if not confirmed.is_set() and tries > 1:
                self._send_confirmed(angle, gen, label, tries - 1, then)
                return
            with self._lock:
                if gen != self._sweep_gen:
                    return
                if then:
                    then()
                if not confirmed.is_set():         # last, so this warning is what stays on screen
                    print(f"[servo] {label}: the drone did NOT confirm the stop after {STOP_TRIES} "
                          f"tries - THE SERVO MAY STILL BE TURNING (unplug it / check Wi-Fi)")
                    self._note("The drone did not confirm STOP - the servo may still be turning!")

        if confirmed.is_set():                     # answered at once (tests, the Pi's own pins)
            check()
        else:
            t = threading.Timer(STOP_CONFIRM_S, check)
            t.daemon = True
            t.start()

    def move_step(self):
        """Dashboard "Move 30": from wherever the servo is, about MOVE_DEG deg, stop, power off."""
        self.spin_for(+1, MOVE_S, f"Move {MOVE_DEG}")

    def spin_for(self, sign, seconds, label, on_reject=None):
        """Timed move for the continuous servo, from wherever it is (no origin):
          1. link check - send STOP_ANGLE and wait for the drone's answer. No answer within
             LINK_CHECK_S = no move (a spin we could not stop would never end).
          2. spin (sign +1 = bigger angles, -1 = smaller) for `seconds`.
          3. STOP_ANGLE until the drone confirms it, then cut the power.
        Returns True if it started; presses while one is running are ignored.
        on_reject() runs if the move did not happen (no answer / the drone refused)."""
        state = {"decided": False}
        with self._lock:
            if self._busy(label):
                return False
            if self._spinning:
                print(f"[servo] {label}: ignored - the servo is still moving")
                return False
            self.stop_sweep(label)
            self._cancel_drop = False
            self._sweep_gen += 1
            gen = self._sweep_gen
            self._spinning = True

            def go(_reply=None):                   # the drone answered: the link works
                with self._lock:
                    if state["decided"] or gen != self._sweep_gen:
                        return
                    state["decided"] = True
                    if not self._move(STOP_ANGLE + (1 if sign > 0 else -1) * SPIN_DELTA,
                                      f"{label} (spin {seconds:.2f} s)", on_reject=on_reject):
                        self._spinning = False
                        return
                    self.ctx.bus.emit("servo_motion", f"moving ({seconds:.2f} s)")
                t = threading.Timer(seconds, self._finish_spin, args=(gen, label))
                t.daemon = True
                t.start()

            self.ctx.bus.emit("servo_motion", "checking the drone link")
            if not self._move(STOP_ANGLE, f"{label} (link check)", quiet=True, reply_log=True, on_ok=go):
                self._spinning = False
                self.ctx.bus.emit("servo_motion", "stopped")
                return False

        def no_answer():
            with self._lock:
                if state["decided"] or gen != self._sweep_gen:
                    return
                state["decided"] = True
                self._spinning = False
                print(f"[servo] {label}: NOT moved - the drone did not answer within {LINK_CHECK_S:g} s "
                      f"(Wi-Fi / drone frozen?). A move now could not be stopped.")
                self._note("Not moved: the drone is not answering (Wi-Fi?). A move now could not be stopped.")
                self.ctx.bus.emit("servo_motion", "stopped")
                if on_reject:
                    on_reject()

        if not state["decided"]:
            t = threading.Timer(LINK_CHECK_S, no_answer)
            t.daemon = True
            t.start()
        return True

    def _finish_spin(self, gen, label):
        with self._lock:
            if gen != self._sweep_gen:             # STOP (or another move) took over
                return
            self._spinning = False
            self.ctx.bus.emit("servo_motion", "stopping")
            self._send_confirmed(STOP_ANGLE, gen, label, then=self._power_off)

    def _power(self, on):
        """Switch the servo's supply through POWER_PIN (HIGH = on). No pin set: nothing to do."""
        if POWER_PIN is None or self._powered is on:
            return
        self.dexi.gpio(int(POWER_PIN), bool(on))
        self._powered = on
        print(f"[servo] power {'ON' if on else 'CUT'} (GPIO {POWER_PIN} {'HIGH' if on else 'LOW'})")

    def _release(self):
        release = getattr(self.dexi, "servo_release", None)
        if release:
            release(SERVO_PIN)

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
        return "No origin: nothing is sent at start-up, moves start from wherever the servo is."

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
            self._cancel_drop = False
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
        # Close, and make sure the drone got it (re-sent a few times if it doesn't confirm).
        if not self._stop.is_set() and not self._cancel_drop:
            self._send_confirmed(home, self._sweep_gen, "Drop close")
        with self._lock:
            self._dropping = False
            self.ctx.bus.emit("servo_motion", "stopped")
            self._note("")
            print(f"[servo] Drop done: back at {home} deg after "
                  f"{time.monotonic() - self._drop_at:.2f} s")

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

    def stop_sweep(self, why):
        with self._lock:
            if not self._sweep_dir:
                return
            self._sweep_dir = 0
            self._sweep_gen += 1
            print(f"[servo] continuous move stopped ({why}) at {self.ctx.get('servo_angle')} deg")
            self.ctx.bus.emit("servo_motion", "stopped")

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
    def _move(self, angle, button, quiet=False, reply_log=None, on_reject=None, on_ok=None):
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
        self._power(True)
        note = " (already at limit)" if angle == old else ""
        if not quiet:
            print(f"[servo] {button}: servo {SERVO_PIN} {old} -> {angle} deg{note}")
        def rejected(msg):
            self._rejected(old, angle, msg)
            if on_reject:
                on_reject()
        if on_ok:
            self.dexi.servo(SERVO_PIN, angle, errback=rejected, log=reply_log, callback=on_ok)
        else:
            self.dexi.servo(SERVO_PIN, angle, errback=rejected, log=reply_log)
        self.ctx.set("servo_angle", angle)
        self.ctx.bus.emit("servo_angle", angle)
        self._note("")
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
            detail = "" if state == "connected" else getattr(self.ros, "link_detail", "")
            if detail != last_detail:
                last_detail = detail
                self.ctx.bus.emit("drone_link_detail", detail)
            self._stop.wait(LINK_POLL_S)
