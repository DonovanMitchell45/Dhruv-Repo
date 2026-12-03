"""Guarded live-flight adapter for DEXI's existing offboard manager.

This module never publishes raw ``/fmu/in/*`` topics.  It uses only the
existing ``/dexi/execute_blockly_command`` service and refuses every command
until current PX4 health telemetry is acceptable.  It must be enabled with
``DEXI_ENABLE_LIVE_MISSION=1`` after bench testing with the actual manager.
"""
from dataclasses import dataclass
import math
import threading

from flows.apriltag_autonomous_mission import MissionFlightInterface


MANAGER_SERVICE = "/dexi/execute_blockly_command"
MANAGER_SERVICE_TYPE = "dexi_interfaces/srv/ExecuteBlocklyCommand"
VEHICLE_STATUS = "/fmu/out/vehicle_status"
VEHICLE_STATUS_TYPE = "px4_msgs/msg/VehicleStatus"
VEHICLE_POSITION = "/fmu/out/vehicle_local_position"
VEHICLE_POSITION_TYPE = "px4_msgs/msg/VehicleLocalPosition"
ARMED = 2
DISARMED = 1


@dataclass
class LiveMissionConfig:
    enabled: bool = False
    takeoff_height_m: float = 1.2446       # 49 inches
    forward_distance_m: float = 4.572      # 15 feet
    forward_speed_mps: float = 0.5
    no_tag_timeout_s: float = 10.0
    command_timeout_s: float = 15.0
    land_confirm_timeout_s: float = 30.0
    # The service request has no speed field.  This must be set to 0.5 only
    # after the manager itself is configured and verified at that speed.
    verified_manager_speed_mps: float = 0.0


class DexiOffboardManagerMission(MissionFlightInterface):
    """Asynchronous service adapter with independent PX4 health gating."""

    name = "DEXI Live Mission Safety Gate"
    ENABLED = True

    def __init__(self, ctx, ros, config=None, logger=print):
        self.ctx = ctx
        self.ros = ros
        self.config = config or LiveMissionConfig()
        self._logger = logger
        self._lock = threading.RLock()
        self._status = None
        self._position = None
        self._subscribed = False
        self._airborne = False
        self._landing_callback = None
        self._landing_timer = None
        self._publish_readiness()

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
            if self._landing_callback and self._arming_state() == DISARMED:
                callback, self._landing_callback = self._landing_callback, None
                self._cancel_landing_timer()
                callback(True, "PX4 reports disarmed after landing")
            self._publish_readiness()

    def _on_position(self, payload):
        with self._lock:
            self._position = payload or {}
            self._publish_readiness()

    def readiness_reason(self):
        if not self.config.enabled:
            return "live mode disabled (set DEXI_ENABLE_LIVE_MISSION=1 only after bench test)"
        if not math.isclose(self.config.verified_manager_speed_mps,
                            self.config.forward_speed_mps, abs_tol=0.001):
            return "manager forward speed is not confirmed at 0.5 m/s"
        if not self._status:
            return "waiting for vehicle status"
        checks = (
            ("pre_flight_checks_pass", True, "PX4 preflight checks failed"),
            ("gcs_connection_lost", False, "QGroundControl connection is lost"),
            ("heading_good_for_control", True, "heading is not valid for control"),
            ("dead_reckoning", False, "PX4 is dead reckoning"),
        )
        for key, expected, reason in checks:
            if self._status.get(key) is not expected:
                return reason
        if self._arming_state() != ARMED:
            return "vehicle must be armed by the operator before Takeoff"
        if not self._position:
            return "waiting for local position"
        if not (self._position.get("xy_valid") is True and
                self._position.get("z_valid") is True):
            return "local XY/Z position is not valid"
        return "READY"

    def _arming_state(self):
        return self._status.get("arming_state") if self._status else None

    def _publish_readiness(self):
        reason = self.readiness_reason()
        self.ctx.set("live_mission_ready", reason == "READY")
        self.ctx.set("live_mission_status", reason)
        self.ctx.bus.emit("live_mission_ready", "READY" if reason == "READY" else "BLOCKED")
        self.ctx.bus.emit("live_mission_status", reason)
        pos, st = self._position or {}, self._status or {}
        self.ctx.bus.emit(
            "live_vehicle",
            f"armed={st.get('arming_state') == ARMED} "
            f"x={pos.get('x', 0):.2f} y={pos.get('y', 0):.2f} z={pos.get('z', 0):.2f}")

    def _request(self, command, parameter, timeout, completed):
        reason = self.readiness_reason()
        if reason != "READY" and command != "land":
            self._log(f"[LIVE] Refused {command}: {reason}")
            return False
        request = {
            "command": command, "parameter": float(parameter), "timeout": float(timeout),
            "north": 0.0, "east": 0.0, "down": 0.0, "yaw": 0.0,
            "index": 0, "r": 0, "g": 0, "b": 0,
        }
        fired = threading.Event()

        def finish(success, message):
            if not fired.is_set():
                fired.set()
                completed(bool(success), str(message))

        def response(result):
            result = result or {}
            finish(result.get("success") is True,
                   result.get("message", "manager did not provide a message"))

        def timed_out():
            finish(False, f"{command} service response timed out")

        timer = threading.Timer(float(timeout) + 2.0, timed_out)
        timer.daemon = True
        timer.start()
        sent = self.ros.call_service(MANAGER_SERVICE, MANAGER_SERVICE_TYPE, request, response)
        if sent is False:   # rosbridge down: nothing left the dashboard
            timer.cancel()
            self._log(f"[LIVE] Refused {command}: not connected to rosbridge")
            return False
        self._log(f"[LIVE] Requested {command}: parameter={parameter}, timeout={timeout}s")
        return True

    def takeoff(self, completed=None):
        def done(success, message):
            if success:
                self._airborne = True
            if completed:
                completed(success, message)
        return self._request("takeoff", self.config.takeoff_height_m,
                             self.config.command_timeout_s, done)

    def start_forward_motion(self, completed=None):
        # The manager API accepts distance and timeout, not speed.  The speed
        # gate above makes that external configuration explicit.
        return self._request("fly_forward", self.config.forward_distance_m,
                             self.config.no_tag_timeout_s,
                             completed or (lambda *_: None))

    def forward_step(self, distance_m=0.5):
        """Manual dashboard nudge: same readiness gates as the mission, but a short hop."""
        def done(success, message):
            self._log(f"[LIVE] Forward {distance_m} m {'done' if success else 'failed'}: {message}")
        return self._request("fly_forward", distance_m,
                             self.config.command_timeout_s, done)

    def stop_motion(self):
        # Do not guess an unsupported "stop" command.  Land is the documented
        # bounded fail-safe command and is issued by the mission immediately.
        self._log("[LIVE] Forward motion cancellation requested; landing follows")

    def land(self, completed=None):
        def landed_command(success, message):
            if not success:
                if completed:
                    completed(False, message)
                return
            with self._lock:
                self._landing_callback = completed
                self._cancel_landing_timer()
                self._landing_timer = threading.Timer(
                    self.config.land_confirm_timeout_s,
                    lambda: self._landing_timed_out(message))
                self._landing_timer.daemon = True
                self._landing_timer.start()
        return self._request("land", 0.0, self.config.command_timeout_s, landed_command)

    def _landing_timed_out(self, message):
        with self._lock:
            callback, self._landing_callback = self._landing_callback, None
            if callback:
                callback(False, f"land command accepted but disarm was not confirmed: {message}")

    def _cancel_landing_timer(self):
        if self._landing_timer:
            self._landing_timer.cancel()
            self._landing_timer = None

    def abort(self):
        # A mission abort uses land instead of an unverified raw PX4 mode change.
        return self.land()

    def _log(self, message):
        self._logger(message)
