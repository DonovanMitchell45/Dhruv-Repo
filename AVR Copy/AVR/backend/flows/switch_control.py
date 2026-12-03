"""Switch Control: the SWC switch on the FlySky FS-i6S turns the servo.

While the dashboard backend runs and the drone link is up, flicking SWC (the
3-position switch third from the left: SWA, SWB, SWC, SWD) turns the same servo
as the dashboard's Servo Control buttons, through the same ServoControl, so the
dashboard angle always shows where the switch put it:

    flick UP   -> TURN_DEG left  (toward lower angles, like the Left button)
    flick DOWN -> TURN_DEG right (toward higher angles, like the Right button)
    MIDDLE     -> neutral: nothing moves, and the next flick is armed

A flick = the switch leaves the middle and comes back. Holding it counts once,
and it must return to the middle before the next flick counts. A turn that
would pass either end of the servo's travel is skipped.

Wherever SWC is when the controller (re)connects - up, down or part way - it
counts for nothing until it has been in the middle once; the dashboard shows
"move SWC to the center to start" until then. Only live controller data moves
the servo; data PX4 marks invalid is ignored; on (re)connect the servo goes to
its place of origin.

HOW SWC REACHES THIS CODE
    FS-i6S: SWC must be assigned to an auxiliary channel (Function > Aux.
    channels, e.g. Channel 6 = SwC). The receiver sends it to the flight
    controller as a 1000/1500/2000 us pulse (up/middle/down, or reversed).
    PX4 maps that RC channel to an aux field (parameter RC_MAP_AUX1..6) and
    publishes it, scaled to -1 / 0 / +1, on the ROS topic manual_control_setpoint.
    SWITCH_AUX says which aux field SWC is on (aux2 default, AVR_SWC_AUX to change).

FINDING OUT WHAT'S WRONG (all in the run log and on the dashboard)
    * On connect the drone's topic list is checked for manual_control_setpoint
      (under any prefix or version suffix). If it isn't there, the log lists the
      flight-controller topics the drone does have.
    * Every time an aux value changes, the log shows all six: flick SWC once and
      the one that moves is SWC's channel.
    * If SWITCH_AUX arrives empty / NaN, SWC isn't mapped to it.

Don't also run Ball_Dropper on the drone: both would turn the servo on a flick.
"""
import math
import os
import threading
import time

TOPIC = "/fmu/out/manual_control_setpoint"
TOPIC_TYPE = "px4_msgs/msg/ManualControlSetpoint"
SWITCH_AUX = os.environ.get("AVR_SWC_AUX", "aux2")
TURN_DEG = 60                 # degrees per flick
UP_DIRECTION = -1             # flick UP turns this way: -1 = left, +1 = right
                              # (if the i6S channel is reversed, up arrives as -1: set +1)
UP_ABOVE, DOWN_BELOW = 0.5, -0.5   # i6S 3-position at 100% endpoints: up/down = +-1.0
CENTER_WITHIN = 0.2           # |value| below this = middle (i6S middle = 0.0), next flick armed
LINK_TIMEOUT_S = 0.5          # no controller data this long = controller lost
NO_DATA_AFTER_S = 5.0         # topic found but silent this long -> say so
RECHECK_S = 5.0               # how often to look for the topic / data while missing
AUX_NAMES = [f"aux{i}" for i in range(1, 7)]
AUX_LOG_CHANGE = 0.3          # log the aux values when one moves by more than this

WAIT_CENTER = "connected - move SWC to the center to start"
NO_TOPIC = ("no controller data: the drone has no manual_control_setpoint topic "
            "(PX4 isn't sending controller data to ROS)")
NO_DATA = "controller topic found but no data - is the transmitter on and bound?"
NO_AUX = (f"controller connected, but {SWITCH_AUX} is empty - assign SWC to an aux "
          f"channel on the i6S and map it in PX4 (RC_MAP_AUX{SWITCH_AUX[-1]})")


def pick_topic(topics, types):
    """The controller topic in the drone's topic list: exact name first, else any
    *manual_control_setpoint* (namespaced or versioned). Returns (name, type) or None."""
    found = dict(zip(topics, types)) if types and len(types) == len(topics) else dict.fromkeys(topics, "")
    if TOPIC in found:
        return TOPIC, found[TOPIC] or TOPIC_TYPE
    for name in sorted(found):
        if "manual_control_setpoint" in name:
            return name, found[name] or TOPIC_TYPE
    return None


def finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


class SwitchControl:
    name = "Switch Control"

    def __init__(self, ctx, ros, servo, clock=time.monotonic):
        self.ctx = ctx
        self.ros = ros
        self.servo = servo            # the dashboard's ServoControl
        self._clock = clock
        self._armed = False
        self._last_rx = None
        self._link = False
        self._aux_ok = False
        self._logged_aux = {}
        self._topic = None            # topic we subscribed to
        self._subscribed_at = None
        self._said = None             # last problem reported, so it's said once
        self._stop = threading.Event()
        self._status("waiting for drone link")

    def start(self):
        print(f"[swc] SWC on {SWITCH_AUX}: up = {TURN_DEG} deg "
              f"{'left' if UP_DIRECTION < 0 else 'right'}, down = {TURN_DEG} deg "
              f"{'right' if UP_DIRECTION < 0 else 'left'}, middle = neutral")
        threading.Thread(target=self._watchdog, daemon=True).start()
        threading.Thread(target=self._find_topic, daemon=True).start()

    def stop(self):
        self._stop.set()

    def _status(self, text):
        if self.ctx.bus.last.get("rc_link") != text:
            self.ctx.bus.emit("rc_link", text)

    def _say(self, problem):
        """Log + show a problem once (not every recheck)."""
        if problem != self._said:
            self._said = problem
            print(f"[swc] {problem}")
        self._status(problem)

    # -- finding the controller topic -------------------------------------
    def _find_topic(self):
        while not self._stop.is_set():
            if self.ros.connected and self._topic is None:
                self._try_subscribe()
            elif self._topic and self._last_rx is None and self.ros.connected:
                if self._clock() - self._subscribed_at >= NO_DATA_AFTER_S:
                    self._say(NO_DATA)
            self._stop.wait(RECHECK_S if self._topic is None else 1.0)

    def _try_subscribe(self):
        reply, done = {}, threading.Event()
        self.ros.call_service("/rosapi/topics", "rosapi/Topics", {},
                              callback=lambda r: (reply.update(dict(r)), done.set()),
                              errback=lambda e: done.set(), log=False)
        done.wait(5)
        topics = reply.get("topics")
        if topics is None:            # no topic list (no rosapi?): just try the usual name
            name, mtype = TOPIC, ""
            print(f"[swc] couldn't get the drone's topic list; subscribing to {TOPIC}")
        else:
            hit = pick_topic(topics, reply.get("types"))
            if hit is None:
                fmu = sorted(t for t in topics if "/fmu/" in t)
                self._say(NO_TOPIC)
                print(f"[swc]   flight-controller topics on the drone: {fmu or 'NONE'}")
                return
            name, mtype = hit
            print(f"[swc] controller topic found: {name} ({mtype})")
        self._topic, self._subscribed_at = name, self._clock()
        self.ros.subscribe(name, self.on_rc, mtype)
        self._status("waiting for controller")

    # -- controller link ---------------------------------------------------
    @property
    def link_ok(self):
        return self._last_rx is not None and self._clock() - self._last_rx <= LINK_TIMEOUT_S

    def _watchdog(self):
        while not self._stop.wait(LINK_TIMEOUT_S / 2):
            self.check_link()

    def check_link(self):
        if self._link and not self.link_ok:
            self._link = False
            print("[swc] controller LOST - servo holds")
            self._status("controller lost")

    # -- controller messages -------------------------------------------------
    def _log_aux(self, payload):
        """Log all aux values when any of them moves: flick SWC once to see its channel."""
        now = {k: payload.get(k) for k in AUX_NAMES}
        moved = any(finite(v) != finite(self._logged_aux.get(k)) or
                    (finite(v) and abs(v - self._logged_aux[k]) > AUX_LOG_CHANGE)
                    for k, v in now.items())
        if moved or not self._logged_aux:
            self._logged_aux = now
            shown = "  ".join(f"{k}={v:+.2f}" if finite(v) else f"{k}=--" for k, v in now.items())
            print(f"[swc] aux values: {shown}   (SWC = {SWITCH_AUX})")

    def on_rc(self, payload):
        payload = payload or {}
        if payload.get("valid") is False:     # PX4: radio data not live
            return
        self._last_rx = self._clock()
        self._log_aux(payload)
        value = payload.get(SWITCH_AUX)

        if not self._link:                    # controller (re)connected
            self._link = True
            print("[swc] controller UP - servo to its place of origin")
            self.servo.go_home("SWC connect")
            self._aux_ok = False

        if not finite(value):                 # SWC not mapped to this aux field
            self._aux_ok = False
            self._armed = False
            self._say(NO_AUX)
            return

        if not self._aux_ok:                  # first real SWC value since (re)connect
            self._aux_ok = True
            self._said = None
            # Wherever SWC starts (up, down or in between), nothing counts until
            # it has been in the middle once.
            self._armed = abs(value) < CENTER_WITHIN
            if self._armed:
                self._status("connected")
            else:
                print(f"[swc] SWC not centered ({value:+.2f}) - ignored until it goes to center")
                self._status(WAIT_CENTER)
            return

        if abs(value) < CENTER_WITHIN:
            if not self._armed and self.ctx.bus.last.get("rc_link") == WAIT_CENTER:
                print("[swc] SWC centered - flicks now count")
                self._status("connected")
            self._armed = True
        elif self._armed and (value > UP_ABOVE or value < DOWN_BELOW):
            self._armed = False               # one turn per flick
            up = value > UP_ABOVE
            direction = UP_DIRECTION if up else -UP_DIRECTION
            self.servo.turn(direction * TURN_DEG, "SWC up" if up else "SWC down")
