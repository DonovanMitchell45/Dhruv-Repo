"""Servo guard: a continuous-rotation servo must never be left spinning.

WHY THIS EXISTS
    A continuous-rotation ("360") servo such as the DIYmall TD-8135MG 360 reads the
    "angle" as a SPEED: STOP_ANGLE (about 90) = stand still, further away = faster.
    DEXI's /dexi/servo_control sets a PWM output that keeps repeating the LAST pulse
    forever. So if the last thing the drone received was anything other than the
    stop value, the servo spins until something else is sent. That happens when:
      * a "stop" is lost (Wi-Fi drop, the drone busy, the laptop app crashed / Ctrl+C
        between "spin" and "stop"),
      * code sends an absolute position (120, 150, 180...) as if the servo were
        positional - a continuous servo just spins at that speed and never "arrives",
      * the stop value is wrong (the servo's true neutral is 88 or 93, not 90).

WHAT IT DOES (wraps the Dexi facade, so EVERY dexi.servo() call goes through it)
    1. Watchdog: on a continuous pin, any command other than STOP_ANGLE starts a timer.
       If no new command arrives within MAX_SPIN_S, the guard sends STOP_ANGLE itself.
    2. Stop is owed until the drone CONFIRMS it. A stop that failed, got no reply, or
       could not be sent (link down) is re-sent every RESEND_S while the link is up,
       and immediately when the link comes back.
    3. shutdown_all(): sends STOP_ANGLE to every continuous pin and waits (up to
       SHUTDOWN_WAIT_S) for the drone to confirm. app.py calls it on Ctrl+C / SIGTERM.
    It does NOT fix a wrong STOP_ANGLE - calibrate that with servo_find_stop.py and set
    AVR_SERVO_STOP. The watchdog will keep re-sending a wrong value, which is still a
    creep. If no whole number stops the servo, see the README notes (trim pot / power cut).

CONFIG (environment variables)
    AVR_SERVO_CONTINUOUS_PINS  comma list of DEXI servo pins with a continuous servo
                               (default "0"; set "" if a POSITIONAL servo is on pin 0)
    AVR_SERVO_STOP             the value that makes it stand still (default 90)
    AVR_SERVO_MAX_SPIN_S       longest one command may keep it spinning (default 2.5)

Plain Python, no ROS imports: it talks to the same `ros` object the rest of the app uses
(`ros.connected`, `ros.call_dexi(payload, callback, errback, log)`).
"""
import os
import threading
import time

from dexi import servo_control as servo_request


def _pins(text):
    return {int(p) for p in (text or "").replace(" ", "").split(",") if p != ""}


CONTINUOUS_PINS = _pins(os.environ.get("AVR_SERVO_CONTINUOUS_PINS", "0"))
STOP_ANGLE = int(os.environ.get("AVR_SERVO_STOP", "90"))
MAX_SPIN_S = float(os.environ.get("AVR_SERVO_MAX_SPIN_S", "2.5"))
RESEND_S = 0.5            # an owed stop is re-sent this often while the link is up
POLL_S = 0.1              # how often the background thread checks
SHUTDOWN_WAIT_S = 1.5     # shutdown_all() waits this long for the drone to confirm the stop

_ALL = []                 # every GuardedDexi made, for shutdown_all()


class GuardedDexi:
    """Drop-in wrapper for dexi.Dexi. Anything it doesn't override (led_color, gpio,
    servo_release, local, ...) is passed straight through to the wrapped Dexi."""

    def __init__(self, dexi, ros, continuous_pins=None, stop_angle=None, max_spin_s=None,
                 on_event=None, clock=time.monotonic, start_thread=True):
        self._dexi = dexi
        self._ros = ros
        self.continuous_pins = set(CONTINUOUS_PINS if continuous_pins is None else continuous_pins)
        self.stop_angle = STOP_ANGLE if stop_angle is None else int(stop_angle)
        self.max_spin_s = MAX_SPIN_S if max_spin_s is None else float(max_spin_s)
        self._on_event = on_event or (lambda text: None)
        self._clock = clock
        self._lock = threading.RLock()
        # Per continuous pin:
        #   spin_since  - clock time of the last non-stop command (None = not spinning)
        #   stop_owed   - True from a stop being needed until the drone confirms it
        #   stop_seq    - bumps on every new command, so an old stop's reply can't clear a newer need
        #   last_try    - clock time the owed stop was last sent
        self._state = {p: {"spin_since": None, "stop_owed": False, "stop_seq": 0, "last_try": 0.0}
                       for p in self.continuous_pins}
        self._closed = threading.Event()
        _ALL.append(self)
        if self.continuous_pins:
            print(f"[guard] continuous servo pins {sorted(self.continuous_pins)}: stop = "
                  f"{self.stop_angle}, auto-stop after {self.max_spin_s:g} s of spinning")
        if start_thread and self.continuous_pins:
            threading.Thread(target=self._run, name="servo-guard", daemon=True).start()

    # -- pass-through ---------------------------------------------------------------
    def __getattr__(self, name):
        return getattr(self._dexi, name)

    # -- the one call everything goes through --------------------------------------
    def servo(self, pin, angle, errback=None, log=True, callback=None):
        """Same signature as Dexi.servo (callback is optional; the older Dexi had none)."""
        pin, angle = int(pin), int(angle)
        if pin not in self.continuous_pins:
            self._send(pin, angle, callback, errback, log)
            return
        with self._lock:
            st = self._state[pin]
            st["stop_seq"] += 1
            seq = st["stop_seq"]
            if angle == self.stop_angle:
                st["spin_since"] = None
                st["stop_owed"] = True          # owed until the drone says it got it
                st["last_try"] = self._clock()
            else:
                st["spin_since"] = self._clock()
                st["stop_owed"] = False         # the watchdog will make it owed
        if angle == self.stop_angle:
            self._send_stop(pin, seq, log, callback, errback)
        else:
            self._send(pin, angle, callback, errback, log)

    def stop(self, pin, why="stop"):
        """Send STOP_ANGLE to one continuous pin now (and keep it owed until confirmed)."""
        print(f"[guard] servo {pin}: {why} -> sending stop ({self.stop_angle})")
        self.servo(pin, self.stop_angle, log=True)

    def shutdown(self, wait_s=SHUTDOWN_WAIT_S):
        """Stop every continuous pin and wait for the drone to confirm. Returns True if
        every stop was confirmed (or there was nothing to stop)."""
        for pin in sorted(self.continuous_pins):
            self.stop(pin, "shutdown")
        deadline = time.monotonic() + wait_s      # real time: a shutdown must always end
        while time.monotonic() < deadline:
            with self._lock:
                if not any(st["stop_owed"] for st in self._state.values()):
                    break
            time.sleep(0.05)
        self._closed.set()
        with self._lock:
            owed = [p for p, st in self._state.items() if st["stop_owed"]]
        if owed:
            print(f"[guard] SHUTDOWN: the drone did NOT confirm stop on servo {owed} - "
                  f"IT MAY STILL BE SPINNING. Unplug the servo / power off the drone.")
            return False
        return True

    # -- internals -----------------------------------------------------------------
    def _send(self, pin, angle, callback, errback, log):
        local = getattr(self._dexi, "local", None)
        if local:                                  # AVR_LOCAL_HW=1: the Pi's own pins
            local.servo(pin, angle)
            if callback:
                callback({})
            return
        self._ros.call_dexi(servo_request(pin, angle), callback=callback,
                            errback=errback, log=log)

    def _send_stop(self, pin, seq, log, callback=None, errback=None):
        def ok(reply=None):
            with self._lock:
                st = self._state[pin]
                if st["stop_seq"] == seq:          # nothing newer was sent since
                    st["stop_owed"] = False
            if callback:
                callback(reply if reply is not None else {})

        def fail(msg):
            # stays owed -> the background thread sends it again
            if errback:
                errback(msg)

        self._send(pin, self.stop_angle, ok, fail, log)

    def _tick(self):
        """One pass of the background check (separate so tests can call it)."""
        now = self._clock()
        to_send = []
        with self._lock:
            for pin, st in self._state.items():
                if st["spin_since"] is not None and now - st["spin_since"] >= self.max_spin_s:
                    print(f"[guard] WATCHDOG: servo {pin} has been spinning "
                          f"{now - st['spin_since']:.1f} s with no stop - stopping it")
                    self._on_event(f"Watchdog stopped servo {pin}: no stop was sent within "
                                   f"{self.max_spin_s:g} s.")
                    st["spin_since"] = None
                    st["stop_owed"] = True
                    st["stop_seq"] += 1
                    st["last_try"] = 0.0           # send now
                if st["stop_owed"] and now - st["last_try"] >= RESEND_S:
                    if self._dexi_local() or self._ros.connected:
                        st["last_try"] = now
                        to_send.append((pin, st["stop_seq"]))
        for pin, seq in to_send:
            print(f"[guard] servo {pin}: stop not confirmed yet - sending stop ({self.stop_angle}) again")
            self._send_stop(pin, seq, log=True)

    def _dexi_local(self):
        return bool(getattr(self._dexi, "local", None))

    def _run(self):
        was_up = None
        while not self._closed.is_set():
            up = self._dexi_local() or bool(self._ros.connected)
            if was_up is False and up:
                # Link came back: whatever the drone last got may be a spin - make sure.
                with self._lock:
                    for st in self._state.values():
                        if st["spin_since"] is not None or st["stop_owed"]:
                            st["spin_since"] = None
                            st["stop_owed"] = True
                            st["stop_seq"] += 1
                            st["last_try"] = 0.0
                print("[guard] drone link back - re-sending stop to any servo that may be spinning")
            was_up = up
            try:
                self._tick()
            except Exception as exc:               # the guard must never die quietly
                print(f"[guard] check failed: {type(exc).__name__}: {exc}")
            self._closed.wait(POLL_S)


def shutdown_all():
    """Called by app.py on Ctrl+C / SIGTERM, BEFORE the drone link is closed."""
    ok = True
    for guard in list(_ALL):
        ok = guard.shutdown() and ok
    return ok
