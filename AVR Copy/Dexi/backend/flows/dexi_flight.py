"""DEXI flight through DroneBlocks' offboard manager (the only flight path).

Every flight action in this dashboard goes through here, and from here only to
DroneBlocks' own interface on the drone:

    /dexi/flight/command   (dexi_interfaces/srv/FlightCommand)   one step, replies when done
    /dexi/offboard_manager (dexi_interfaces/msg/OffboardNavCommand)  used only for emergency land

Nothing here publishes /fmu/in/* (vehicle_command, offboard_control_mode,
trajectory_setpoint). The manager running on the drone does that.

The sequence copies DroneBlocks' examples/python/simple_flight.py:

    arm -> offboard_takeoff <height> -> ... fly_forward <m> ... -> land -> disarm

and its emergency_land(): if airborne, land; then disarm, ignoring failures.
Commands and fields: github.com/DroneBlocks/dexi_offboard README.md and
github.com/DroneBlocks/dexi_interfaces srv/FlightCommand.srv.

Safety on top of what the manager already checks (it refuses arm if PX4 does,
and refuses offboard_takeoff if the height estimate is off on the ground):
  * nothing is sent unless DEXI_ENABLE_LIVE_MISSION=1 (bench-test first);
  * nothing but land/disarm is sent unless PX4 reports preflight checks passing,
    a live QGroundControl link, and valid local position (read-only telemetry);
  * one step at a time: a second click while a step is running is refused;
  * every step has a timeout, and a reply that never comes is reported as failed;
  * Emergency Land publishes `land` on /dexi/offboard_manager, which the manager
    acts on even while a /dexi/flight/command step is still running.
The RC transmitter (kill switch / mode switch) stays the manual override.
"""
from dataclasses import dataclass
import threading

from dexi import FLIGHT_COMMANDS
from flows.apriltag_autonomous_mission import MissionFlightInterface

VEHICLE_STATUS = "/fmu/out/vehicle_status"
VEHICLE_STATUS_TYPE = "px4_msgs/msg/VehicleStatus"
VEHICLE_POSITION = "/fmu/out/vehicle_local_position"
VEHICLE_POSITION_TYPE = "px4_msgs/msg/VehicleLocalPosition"
ARMED = 2

# Dashboard buttons -> (DroneBlocks command, config field holding its value).
MANUAL_BUTTONS = {
    "arm": ("arm", None),
    "takeoff": ("offboard_takeoff", "takeoff_height_m"),
    "forward": ("fly_forward", "manual_step_m"),
    "backward": ("fly_backward", "manual_step_m"),
    "left": ("fly_left", "manual_step_m"),
    "right": ("fly_right", "manual_step_m"),
    "up": ("fly_up", "manual_step_m"),
    "down": ("fly_down", "manual_step_m"),
    "yaw_left": ("yaw_left", "manual_yaw_deg"),
    "yaw_right": ("yaw_right", "manual_yaw_deg"),
    "land": ("land", None),
    "disarm": ("disarm", None),
}
# Always allowed, even when the health gate is closed or a step is running.
SAFE_COMMANDS = {"land", "disarm", "stop_velocity"}


@dataclass
class FlightConfig:
    enabled: bool = False                # DEXI_ENABLE_LIVE_MISSION=1
    takeoff_height_m: float = 1.2446     # 49 in
    forward_distance_m: float = 4.572    # 15 ft, mission maximum
    forward_hop_m: float = 0.5           # mission flies forward in hops so it can stop
    manual_step_m: float = 0.5           # dashboard arrow buttons
    manual_yaw_deg: float = 15.0         # same step DroneBlocks' keyboard_teleop uses
    arm_timeout_s: float = 10.0
    takeoff_timeout_s: float = 30.0
    move_timeout_s: float = 15.0
    land_timeout_s: float = 60.0         # simple_flight.py uses 60 s for land
    reply_grace_s: float = 5.0           # extra wait for the service reply itself
    # "Forward 1 s": set_velocity_body then stop_velocity. 0.3 m/s is the speed
    # DroneBlocks' examples/python/velocity_control_demo.py uses (~0.3 m in 1 s).
    timed_forward_speed_mps: float = 0.3
    timed_forward_s: float = 1.0
    min_airborne_height_m: float = 0.3   # velocity moves only when this far above the start


class DexiFlight(MissionFlightInterface):
    """Mission flight backend + dashboard flight buttons, DroneBlocks commands only."""

    name = "DEXI Flight (DroneBlocks offboard manager)"
    ENABLED = True

    def __init__(self, ctx, dexi, ros, config=None, logger=print):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        self.config = config or FlightConfig()
        self._logger = logger
        self._lock = threading.RLock()
        self._status = None
        self._position = None
        self._subscribed = False
        self._busy = None          # command name of the step waiting for its reply
        self._flying = False       # set before takeoff, cleared after land (simple_flight.py)
        self._moving = False       # mission forward hops still wanted
        self._publish_readiness()

    # -- telemetry (read-only) ---------------------------------------------
    def start(self):
        if self._subscribed:
            return
        self.ros.subscribe(VEHICLE_STATUS, self._on_status,
                           message_type=VEHICLE_STATUS_TYPE, throttle_rate=200)
        self.ros.subscribe(VEHICLE_POSITION, self._on_position,
                           message_type=VEHICLE_POSITION_TYPE, throttle_rate=200)
        self._subscribed = True

    def _on_status(self, payload):
        with self._lock:
            self._status = payload or {}
            self._publish_readiness()

    def _on_position(self, payload):
        with self._lock:
            self._position = payload or {}
            self._publish_readiness()

    def readiness_reason(self):
        if not self.config.enabled:
            return "live flight disabled (set DEXI_ENABLE_LIVE_MISSION=1 only after bench test)"
        if not self._status:
            return "waiting for vehicle status"
        checks = (
            ("pre_flight_checks_pass", True, "PX4 preflight checks failed"),
            ("gcs_connection_lost", False, "QGroundControl connection is lost"),
        )
        for key, expected, reason in checks:
            if self._status.get(key) is not expected:
                return reason
        if not self._position:
            return "waiting for local position"
        if not (self._position.get("xy_valid") is True and
                self._position.get("z_valid") is True):
            return "local XY/Z position is not valid"
        return "READY"

    def _publish_readiness(self):
        reason = self.readiness_reason()
        self.ctx.set("live_mission_ready", reason == "READY")
        self.ctx.set("live_mission_status", reason)
        self.ctx.bus.emit("live_mission_ready", "READY" if reason == "READY" else "BLOCKED")
        self.ctx.bus.emit("live_mission_status", reason)
        pos, st = self._position or {}, self._status or {}
        self.ctx.bus.emit(
            "live_vehicle",
            f"armed={st.get('arming_state') == ARMED} nav_state={st.get('nav_state')} "
            f"x={pos.get('x', 0):.2f} y={pos.get('y', 0):.2f} z={pos.get('z', 0):.2f}")

    # -- one DroneBlocks step -------------------------------------------------
    def _step(self, command, value, timeout, completed, **ned):
        """Send one /dexi/flight/command step. completed(success, message) runs
        exactly once. Returns False (and does not call completed) if refused.
        ned = north/east/down/yaw for goto_ned / set_velocity_body."""
        if command not in FLIGHT_COMMANDS:
            self._log(f"[FLIGHT] Refused {command}: not a DroneBlocks command")
            return False
        with self._lock:
            if not self.config.enabled:
                self._log(f"[FLIGHT] Refused {command}: {self.readiness_reason()}")
                return False
            if command not in SAFE_COMMANDS:
                reason = self.readiness_reason()
                if reason != "READY":
                    self._log(f"[FLIGHT] Refused {command}: {reason}")
                    return False
                if self._busy:
                    self._log(f"[FLIGHT] Refused {command}: still running {self._busy}")
                    return False
            self._busy = command
            self.ctx.bus.emit("flight_step", f"{command} {value:g}…" if value else f"{command}…")

        fired = threading.Event()

        def finish(success, message):
            if fired.is_set():
                return
            fired.set()
            timer.cancel()
            with self._lock:
                if self._busy == command:
                    self._busy = None
            word = "OK" if success else "FAILED"
            self._log(f"[FLIGHT] {command} {value:g}: {word} ({message})")
            self.ctx.bus.emit("flight_step", f"{command}: {word} - {message}")
            completed(bool(success), str(message))

        def reply(result):
            result = result or {}
            finish(result.get("success") is True,
                   result.get("message") or "manager gave no message")

        timer = threading.Timer(float(timeout) + self.config.reply_grace_s,
                                lambda: finish(False, f"no reply within {timeout:g} s"))
        timer.daemon = True
        timer.start()
        sent = self.dexi.flight(command, value, timeout, callback=reply, **ned)
        if sent is False:
            timer.cancel()
            with self._lock:
                if self._busy == command:
                    self._busy = None
            self._log(f"[FLIGHT] Refused {command}: not connected to rosbridge")
            self.ctx.bus.emit("flight_step", f"{command}: not sent (rosbridge down)")
            return False
        self._log(f"[FLIGHT] Sent {command} value={value:g} timeout={timeout:g}s")
        return True

    # -- MissionFlightInterface -------------------------------------------
    def takeoff(self, completed=None):
        """arm, then offboard_takeoff to takeoff_height_m (simple_flight.py steps 1-2)."""
        completed = completed or (lambda *_: None)
        cfg = self.config

        def after_arm(ok, message):
            if not ok:
                completed(False, f"arm failed: {message}")
                return
            self._flying = True   # set before the call: a failed takeoff may still leave the ground
            if not self._step("offboard_takeoff", cfg.takeoff_height_m,
                              cfg.takeoff_timeout_s, completed):
                completed(False, "offboard_takeoff refused")

        return self._step("arm", 0.0, cfg.arm_timeout_s, after_arm)

    def start_forward_motion(self, completed=None):
        """fly_forward in forward_hop_m hops up to forward_distance_m.

        The manager's service runs one step at a time, so a single 4.5 m
        fly_forward would hold up `land` until it finished. Hops keep each step
        short so stop_motion()/land() take effect within one hop.
        """
        completed = completed or (lambda *_: None)
        cfg = self.config
        travelled = [0.0]
        with self._lock:
            self._moving = True

        def next_hop(ok=True, message=""):
            if not ok:
                with self._lock:
                    self._moving = False
                completed(False, message)
                return
            with self._lock:
                if not self._moving:
                    completed(True, "forward motion stopped")
                    return
            remaining = cfg.forward_distance_m - travelled[0]
            if remaining <= 0.01:
                with self._lock:
                    self._moving = False
                completed(True, f"flew {travelled[0]:.2f} m forward")
                return
            hop = min(cfg.forward_hop_m, remaining)

            def hop_done(ok, message):
                if ok:
                    travelled[0] += hop
                next_hop(ok, message)

            if not self._step("fly_forward", hop, cfg.move_timeout_s, hop_done):
                with self._lock:
                    self._moving = False
                completed(False, "fly_forward refused")

        with self._lock:
            if self.readiness_reason() != "READY" or self._busy:
                self._moving = False
                self._log("[FLIGHT] Refused forward motion: "
                          f"{self._busy and 'still running ' + self._busy or self.readiness_reason()}")
                return False
        threading.Thread(target=next_hop, daemon=True).start()
        return True

    def stop_motion(self):
        """No new forward hops; the current one (at most forward_hop_m) finishes."""
        with self._lock:
            self._moving = False
        self._log("[FLIGHT] Forward motion stop requested")

    def land(self, completed=None):
        """land (returns on touchdown), then disarm (simple_flight.py steps 4-5)."""
        completed = completed or (lambda *_: None)
        self.stop_motion()

        def after_land(ok, message):
            if not ok:
                completed(False, f"land not confirmed: {message}")
                return
            self._flying = False

            def after_disarm(ok, disarm_message):
                completed(ok, f"landed ({message}); disarm: {disarm_message}")

            if not self._step("disarm", 0.0, self.config.arm_timeout_s, after_disarm):
                completed(False, "landed, but disarm could not be sent")

        return self._step("land", 0.0, self.config.land_timeout_s, after_land)

    def abort(self):
        """emergency_land(): immediate land on the topic, then land+disarm steps."""
        return self.emergency_land()

    def emergency_land(self):
        self.stop_motion()
        if not self.config.enabled:
            self._log("[FLIGHT] Emergency land: live flight disabled, nothing sent")
            return False
        self._log("[FLIGHT] EMERGENCY LAND")
        self.dexi.emergency_land()            # /dexi/offboard_manager {command: land}
        return self.land()                    # confirm touchdown, then disarm

    # -- timed velocity move ---------------------------------------------------
    def forward_for(self, seconds=None, speed=None):
        """Fly forward at `speed` m/s for `seconds`, then stop and hold.

        DroneBlocks' own pattern (velocity_control_demo.py): set_velocity_body
        (north = forward m/s, body frame), wait, stop_velocity (holds position).
        The manager keeps a velocity until told to stop, so the stop is sent on
        a timer here, and if it is not confirmed the drone is landed.
        """
        seconds = float(seconds or self.config.timed_forward_s)
        speed = float(speed or self.config.timed_forward_speed_mps)
        with self._lock:
            pos, st = self._position or {}, self._status or {}
            airborne = (st.get("arming_state") == ARMED and
                        pos.get("z", 0.0) <= -self.config.min_airborne_height_m)
        if self.config.enabled and self.readiness_reason() == "READY" and not airborne:
            self._log("[FLIGHT] Refused forward 1 s: take off first")
            self.ctx.bus.emit("flight_step", "Forward 1 s: refused, take off first")
            return False

        def stopped(ok, message):
            if not ok:
                self._log(f"[FLIGHT] stop_velocity not confirmed ({message}); landing")
                self.dexi.offboard_manager("stop_velocity")
                self.emergency_land()

        def send_stop():
            if not self._step("stop_velocity", 0.0, self.config.arm_timeout_s, stopped):
                stopped(False, "stop_velocity could not be sent")

        def started(ok, message):
            if not ok:
                send_stop()           # make sure no velocity is left latched
                return
            with self._lock:
                self._busy = "forward 1 s"   # no other move until the stop is sent
            t = threading.Timer(seconds, send_stop)
            t.daemon = True
            t.start()

        return self._step("set_velocity_body", 0.0, self.config.arm_timeout_s, started,
                          north=speed, east=0.0, down=0.0, yaw=0.0)

    # -- dashboard buttons ----------------------------------------------------
    def manual(self, button):
        """One dashboard button -> one DroneBlocks command."""
        if button not in MANUAL_BUTTONS:
            self._log(f"[FLIGHT] Unknown button {button!r}")
            return False
        command, field = MANUAL_BUTTONS[button]
        value = getattr(self.config, field) if field else 0.0
        timeouts = {"arm": self.config.arm_timeout_s, "disarm": self.config.arm_timeout_s,
                    "offboard_takeoff": self.config.takeoff_timeout_s,
                    "land": self.config.land_timeout_s}
        if command == "offboard_takeoff":
            self._flying = True
        return self._step(command, value, timeouts.get(command, self.config.move_timeout_s),
                          lambda *_: None)

    def _log(self, message):
        self._logger(message)

    def stop(self):
        self.stop_motion()
