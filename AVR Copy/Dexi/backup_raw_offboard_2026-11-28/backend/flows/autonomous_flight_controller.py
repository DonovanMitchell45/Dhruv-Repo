"""Autonomous Flight Controller for DEXI.

Hover controller with altitude adjustment and emergency stop.
Designed for drones launching from elevated platforms to scan AprilTags below.

Configuration:
- target_altitude_m: target hover altitude in meters (default 2.0m)
- altitude_adjustment_m: altitude adjustment step (default 0.5m)
- enable_autonomous: dashboard toggle to enable/disable (default False)

Safety:
- Only activates when explicitly enabled via dashboard AND drone is armed
- Hovers at target altitude when armed
- Altitude adjustment via +0.5m / -0.5m buttons
- Anti-drift: hover pose (x, y, yaw) is latched on arming and defended every
  tick; drift, speed and tilt are measured continuously and countered
  preventively (position error + velocity damping) before drift can build up
- Forward button nudges the held pose forward along the current heading
- Emergency stop immediately disarms and kills all control
- Designed for launch from elevated platform (no ground takeoff)
"""
import math
import threading
import time
from dataclasses import dataclass


def wrap_pi(angle):
    """Wrap an angle to [-pi, pi]."""
    return (angle + math.pi) % (2 * math.pi) - math.pi

# PX4 constants
OFFBOARD_NAV_STATE = 14
ARMING_STATE_ARMED = 2
ARMING_STATE_DISARMED = 1
LOOP_HZ = 10.0
ESTOP_RETRY_SECONDS = 10.0
ESTOP_RETRY_INTERVAL = 0.2

# ROS topics
OFFBOARD_CONTROL_MODE = ("/fmu/in/offboard_control_mode",
                         "px4_msgs/msg/OffboardControlMode")
TRAJECTORY_SETPOINT = ("/fmu/in/trajectory_setpoint",
                       "px4_msgs/msg/TrajectorySetpoint")
VEHICLE_STATUS_TOPIC = "/fmu/out/vehicle_status"
VEHICLE_STATUS_TYPE = "px4_msgs/msg/VehicleStatus"
VEHICLE_LOCAL_POSITION_TOPIC = "/fmu/out/vehicle_local_position"
VEHICLE_LOCAL_POSITION_TYPE = "px4_msgs/msg/VehicleLocalPosition"
VEHICLE_ATTITUDE_TOPIC = "/fmu/out/vehicle_attitude"
VEHICLE_ATTITUDE_TYPE = "px4_msgs/msg/VehicleAttitude"
APRILTAG_DETECTIONS_TOPIC = "/apriltag_detections"
APRILTAG_DETECTIONS_TYPE = "apriltag_msgs/msg/AprilTagDetectionArray"


@dataclass
class AutonomousConfig:
    """Configuration for autonomous flight controller."""
    target_altitude_m: float = 2.0
    altitude_adjustment_m: float = 0.5
    max_velocity_z: float = 1.0  # Max vertical velocity in m/s
    debug_logging: bool = True
    # Forward motion
    forward_step_m: float = 0.5      # distance per button press
    forward_speed_mps: float = 0.4   # speed the held pose slides forward at
    # Anti-drift
    drift_kp: float = 0.6            # extra push back toward held pose (m per m of error)
    drift_kd: float = 0.5            # velocity damping (m per m/s of unwanted speed)
    max_lead_m: float = 0.3          # cap on the corrective offset added to the setpoint
    yaw_kp: float = 1.5              # yaw lead per rad of yaw error
    max_yaw_lead_rad: float = 0.25
    drift_warn_m: float = 0.15       # log when horizontal drift exceeds this
    yaw_warn_rad: float = 0.1
    tilt_limit_deg: float = 15.0     # above this, stop adding lead (don't fight a tipping craft)
    # This controller publishes directly to PX4's /fmu/in/* topics.  It is
    # deliberately off by default because DEXI already has a separate
    # px4_offboard_manager that owns those topics on the aircraft.
    # Set this only in a simulator/test harness; production control must go
    # through a validated adapter for that manager.
    allow_raw_px4_control: bool = False


class AutonomousFlightController:
    """Hover controller triggered by arming when enabled via dashboard.

    States:
    - DISABLED: Controller not active (dashboard toggle off)
    - IDLE: Enabled but waiting for arming
    - HOVER: Armed and hovering at target altitude
    - ABORTED: Mission aborted by user or error
    - ESTOPPED: Kill switch used; re-enable via dashboard to resume
    """

    name = "Autonomous Flight Controller"
    # Never start this raw-PX4 flow from the normal DEXI application.  It is
    # retained for simulation coverage and for a future, reviewed integration.
    ENABLED = False

    def __init__(self, ctx, dexi, ros, config=None, logger=print):
        self.ctx = ctx
        self.dexi = dexi
        self.ros = ros
        self.config = config or AutonomousConfig()
        self._logger = logger

        # State management
        self._lock = threading.RLock()
        self._enabled = False
        self._state = "DISABLED"
        self._subscribed = False
        self._estop_requested = False

        # Vehicle state
        self._arming_state = None
        self._current_x = 0.0
        self._current_y = 0.0
        self._current_z = 0.0
        self._current_heading = 0.0
        self._current_flight_mode = None

        # Flight control
        self._offboard_running = {"heartbeat": False, "setpoints": False}
        self._offboard_threads = {}
        self._target_x = 0.0
        self._target_y = 0.0
        self._target_z = 0.0
        self._target_heading = 0.0
        self._target_altitude = 0.0  # Fixed altitude to maintain (NED z)
        self._launch_z = 0.0         # NED z where hover started; target height is measured from here

        # Anti-drift: held pose (reference) and live measurements
        self._ref_x = 0.0
        self._ref_y = 0.0
        self._ref_heading = 0.0
        self._goal = None            # (x, y) the reference is sliding toward, or None
        self._ref_vx = 0.0
        self._ref_vy = 0.0
        self._vx = 0.0
        self._vy = 0.0
        self._roll = 0.0
        self._pitch = 0.0
        self._drift_m = 0.0
        self._yaw_err = 0.0
        self._drift_warned = False

        # AprilTag logging
        self._detected_tags = []

        # Initialize context variables
        ctx.set("autonomous_enabled", False)
        ctx.set("autonomous_state", "DISABLED")
        ctx.set("autonomous_target_altitude", self.config.target_altitude_m)
        ctx.set("autonomous_detected_tags", [])
        ctx.set("autonomous_drift_m", 0.0)
        ctx.set("autonomous_tilt_deg", 0.0)

    @property
    def state(self):
        return self._state

    @property
    def detected_tags(self):
        return tuple(self._detected_tags)

    def start(self):
        """Subscribe to ROS topics when the flow starts."""
        if self._subscribed:
            return
        self.ros.subscribe(VEHICLE_STATUS_TOPIC, self._on_vehicle_status,
                           message_type=VEHICLE_STATUS_TYPE, throttle_rate=100)
        self.ros.subscribe(VEHICLE_LOCAL_POSITION_TOPIC, self._on_local_position,
                           message_type=VEHICLE_LOCAL_POSITION_TYPE, throttle_rate=100)
        self.ros.subscribe(VEHICLE_ATTITUDE_TOPIC, self._on_attitude,
                           message_type=VEHICLE_ATTITUDE_TYPE, throttle_rate=100)
        self.ros.subscribe(APRILTAG_DETECTIONS_TOPIC, self._on_apriltag,
                           message_type=APRILTAG_DETECTIONS_TYPE)
        self._subscribed = True
        self._log("[AUTO] Subscribed to vehicle status, position, and AprilTag topics")

    # -- Dashboard entry points -------------------------------------------
    def set_enabled(self, enabled):
        """Enable or disable autonomous mode via dashboard toggle."""
        with self._lock:
            if enabled and not self.config.allow_raw_px4_control:
                self._enabled = False
                self._set_state("HARDWARE_GATE")
                self.ctx.set("autonomous_enabled", False)
                self.ctx.bus.emit("autonomous_enabled", False)
                self._log(
                    "[AUTO] Refusing raw PX4 control: use the validated "
                    "DEXI offboard manager adapter after preflight checks."
                )
                return False
            if enabled and not self._enabled:
                self._enabled = True
                self._set_state("IDLE")
                self._log("[AUTO] Autonomous mode ENABLED via dashboard")
            elif not enabled and self._enabled:
                self._enabled = False
                self._stop_offboard()
                self._set_state("DISABLED")
                self._reset_mission()
                self._log("[AUTO] Autonomous mode DISABLED via dashboard")
            self.ctx.set("autonomous_enabled", self._enabled)
            self.ctx.bus.emit("autonomous_enabled", self._enabled)
            return self._enabled

    def adjust_altitude_up(self):
        """Increase target altitude by adjustment step."""
        with self._lock:
            self.config.target_altitude_m += self.config.altitude_adjustment_m
            self.ctx.set("autonomous_target_altitude", self.config.target_altitude_m)
            self.ctx.bus.emit("autonomous_target_altitude", self.config.target_altitude_m)
            self._log(f"[AUTO] Altitude increased to {self.config.target_altitude_m}m")
            self._apply_target_altitude()

    def adjust_altitude_down(self):
        """Decrease target altitude by adjustment step."""
        with self._lock:
            self.config.target_altitude_m = max(0.0, self.config.target_altitude_m - self.config.altitude_adjustment_m)
            self.ctx.set("autonomous_target_altitude", self.config.target_altitude_m)
            self.ctx.bus.emit("autonomous_target_altitude", self.config.target_altitude_m)
            self._log(f"[AUTO] Altitude decreased to {self.config.target_altitude_m}m")
            self._apply_target_altitude()

    def set_target_altitude(self, altitude_m):
        """Set target altitude directly from slider."""
        with self._lock:
            self.config.target_altitude_m = float(altitude_m)
            self.ctx.set("autonomous_target_altitude", altitude_m)
            self.ctx.bus.emit("autonomous_target_altitude", altitude_m)
            self._log(f"[AUTO] Target altitude set to {altitude_m}m")
            self._apply_target_altitude()

    def _apply_target_altitude(self):
        """Turn the target height (m above launch) into the NED z setpoint.

        Always measured from the z recorded when hover started, never from the
        current z, so changing the slider / +-0.5 buttons mid-flight gives exactly
        that height above launch instead of that much *more* than wherever the
        drone happens to be (which also compounded on every slider event).
        """
        self._target_altitude = self._launch_z - self.config.target_altitude_m

    def move_forward(self):
        """Slide the held pose forward by forward_step_m along the held heading.

        Repeated presses queue up (the goal extends from the previous goal).
        Heading and altitude stay locked; the anti-drift layer keeps working.
        """
        with self._lock:
            if self._state != "HOVER" or self._estop_requested:
                self._log("[AUTO] Cannot move forward: not hovering")
                return False
            gx, gy = self._goal or (self._ref_x, self._ref_y)
            step = self.config.forward_step_m
            self._goal = (gx + step * math.cos(self._ref_heading),
                          gy + step * math.sin(self._ref_heading))
            self._log(f"[AUTO] Forward {step}m -> goal "
                      f"({self._goal[0]:.2f}, {self._goal[1]:.2f})")
            return True

    def abort(self):
        """Manually abort the autonomous mission."""
        with self._lock:
            if self._state in ("DISABLED", "IDLE"):
                self._log("[AUTO] Cannot abort: not currently running")
                return False
            self._log("[AUTO] Manual ABORT requested")
            self._stop_offboard()
            self._set_state("ABORTED")
            self._reset_mission()
            self._set_state("IDLE")
            return True

    def emergency_stop(self):
        """Kill switch: force-disarm and keep retrying until PX4 confirms.

        The disarm goes out first and without taking self._lock, so a busy
        control loop can never delay it. No mode switch is sent: a force-disarm
        works in any mode, and a bad mode command only gets in the way.
        """
        self._log("[AUTO] EMERGENCY STOP - force disarm")
        self._estop_requested = True   # stops the setpoint/heartbeat loops at once
        for name in self._offboard_running:
            self._offboard_running[name] = False
        self._send_force_disarm()
        threading.Thread(target=self._estop_retry_loop, daemon=True).start()

        if self._lock.acquire(timeout=1.0):
            try:
                self._enabled = False   # nothing may re-arm hover after a stop
                self._offboard_threads.clear()
                self._set_state("ESTOPPED")
                self._reset_mission()
            finally:
                self._lock.release()
        return True

    def _send_force_disarm(self):
        try:
            self.dexi.force_disarm()
        except Exception as exc:  # never let one failed publish abort the retries
            self._log(f"[AUTO] force disarm publish failed: {exc}")

    def _estop_retry_loop(self):
        """Resend the force-disarm until vehicle_status reports DISARMED."""
        deadline = time.time() + ESTOP_RETRY_SECONDS
        while time.time() < deadline:
            if self._arming_state == ARMING_STATE_DISARMED:
                self._log("[AUTO] EMERGENCY STOP confirmed: vehicle disarmed")
                self._estop_requested = False
                return
            time.sleep(ESTOP_RETRY_INTERVAL)
            self._send_force_disarm()
        self._log("[AUTO] EMERGENCY STOP NOT CONFIRMED - use the RC/hardware kill switch")
        self._estop_requested = False

    # -- ROS subscriptions -----------------------------------------------
    def _on_vehicle_status(self, payload):
        """Monitor vehicle status for arming state changes."""
        payload = payload or {}
        arming_state = payload.get("arming_state")
        nav_state = payload.get("nav_state")
        # Always record these (lock-free) so the e-stop can confirm a disarm.
        self._arming_state = arming_state
        self._current_flight_mode = nav_state

        with self._lock:
            if not self._enabled or self._estop_requested:
                return

            # State machine transitions based on arming
            if self._state == "IDLE" and arming_state == ARMING_STATE_ARMED:
                self._log("[AUTO] ARMING detected - starting hover control")
                self._set_state("HOVER")
                self._start_hover_control()

            elif self._state == "HOVER" and arming_state == ARMING_STATE_DISARMED:
                self._log("[AUTO] Disarmed - stopping hover control")
                self._stop_offboard()
                self._set_state("IDLE")

    def _on_local_position(self, payload):
        """Track current position for setpoint calculations."""
        with self._lock:
            payload = payload or {}
            self._current_x = payload.get("x", self._current_x)
            self._current_y = payload.get("y", self._current_y)
            self._current_z = payload.get("z", self._current_z)
            self._current_heading = payload.get("heading", self._current_heading)
            self._vx = payload.get("vx", self._vx)
            self._vy = payload.get("vy", self._vy)

    def _on_attitude(self, payload):
        """Track roll/pitch from the attitude quaternion (w, x, y, z)."""
        q = (payload or {}).get("q")
        if not q or len(q) < 4:
            return
        w, x, y, z = q[:4]
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        with self._lock:
            self._roll, self._pitch = roll, pitch

    def _on_apriltag(self, payload):
        """Log AprilTag detections during hover."""
        with self._lock:
            if self._state != "HOVER":
                return

            detections = (payload or {}).get("detections", []) or []
            for detection in detections:
                if isinstance(detection, dict):
                    tag_id = detection.get("id")
                    if isinstance(tag_id, int):
                        self._detected_tags.append({
                            "id": tag_id,
                            "timestamp": time.time(),
                            "x": self._current_x,
                            "y": self._current_y,
                            "z": self._current_z,
                        })
                        self._log(f"[AUTO] Detected AprilTag ID={tag_id} at "
                                 f"({self._current_x:.2f}, {self._current_y:.2f}, {self._current_z:.2f})")
                        self._publish_detected_tags()

    # -- Autonomous sequence -----------------------------------------------
    def _start_hover_control(self):
        """Initialize offboard mode and start hovering at target altitude."""
        # Initialize setpoints to current position
        self._target_x = self._current_x
        self._target_y = self._current_y
        self._target_z = self._current_z
        self._target_heading = self._current_heading
        # Latch the pose to defend against drift
        self._ref_x = self._current_x
        self._ref_y = self._current_y
        self._ref_heading = self._current_heading
        self._goal = None
        self._drift_warned = False
        # Set target altitude (negative because Z is down in NED frame)
        self._launch_z = self._current_z
        self._apply_target_altitude()

        # Start offboard heartbeat
        self._spawn_thread("heartbeat", self._heartbeat_loop)

        # Wait briefly for offboard mode to be ready
        threading.Event().wait(0.5)

        # Switch to offboard mode
        self.dexi.set_mode(1, 6)  # custom_mode=6 for offboard
        self._log("[AUTO] Switched to offboard mode")

        # Start control loop
        self._spawn_thread("setpoints", self._setpoint_loop)

        self._log(f"[AUTO] Hovering at {self.config.target_altitude_m}m altitude")

    # -- Offboard control loops -------------------------------------------
    def _heartbeat_loop(self):
        """Publish offboard heartbeat at 10 Hz."""
        while self._offboard_running["heartbeat"]:
            if self._estop_requested:
                break
            self.ros.publish(*OFFBOARD_CONTROL_MODE, {"position": True})
            threading.Event().wait(1.0 / LOOP_HZ)

    def _setpoint_loop(self):
        """Publish trajectory setpoints at 10 Hz."""
        while self._offboard_running["setpoints"]:
            with self._lock:
                self._step(1.0 / LOOP_HZ)

                # Only publish if in offboard mode (never during an e-stop)
                if (self._current_flight_mode == OFFBOARD_NAV_STATE
                        and not self._estop_requested):
                    self.ros.publish(*TRAJECTORY_SETPOINT, {
                        "position": [self._target_x, self._target_y, self._target_z],
                        "yaw": self._target_heading,
                    })

            threading.Event().wait(1.0 / LOOP_HZ)

    def _step(self, dt):
        """One control tick (caller holds the lock): update the setpoint.

        The setpoint is built from the *latched* pose, never from the current
        position, so any drift shows up as an error that is pushed back on.
        """
        if self._state != "HOVER":
            return
        cfg = self.config

        # 1. Slide the held pose toward the forward goal (if any)
        self._ref_vx = self._ref_vy = 0.0
        if self._goal is not None:
            dx, dy = self._goal[0] - self._ref_x, self._goal[1] - self._ref_y
            dist = math.hypot(dx, dy)
            step = cfg.forward_speed_mps * dt
            if dist <= step:
                self._ref_x, self._ref_y = self._goal
                self._goal = None
            else:
                self._ref_vx, self._ref_vy = (dx / dist * cfg.forward_speed_mps,
                                              dy / dist * cfg.forward_speed_mps)
                self._ref_x += dx / dist * step
                self._ref_y += dy / dist * step

        # 2. Measure unwanted motion relative to the held pose
        ex, ey = self._ref_x - self._current_x, self._ref_y - self._current_y
        uvx, uvy = self._vx - self._ref_vx, self._vy - self._ref_vy   # unwanted velocity
        yaw_err = wrap_pi(self._ref_heading - self._current_heading)
        tilt_deg = math.degrees(max(abs(self._roll), abs(self._pitch)))
        self._drift_m, self._yaw_err = math.hypot(ex, ey), yaw_err
        for key, val in (("autonomous_drift_m", round(self._drift_m, 2)),
                         ("autonomous_tilt_deg", round(tilt_deg, 1))):
            self.ctx.set(key, val)
            self.ctx.bus.emit(key, val)

        drifting = self._drift_m > cfg.drift_warn_m or abs(yaw_err) > cfg.yaw_warn_rad
        if drifting and not self._drift_warned:
            self._log(f"[AUTO] DRIFT detected: {self._drift_m:.2f}m, "
                      f"yaw {math.degrees(yaw_err):.1f}deg - correcting")
        self._drift_warned = drifting

        # 3. Preventive correction: push back on position error and damp speed
        lead_x = cfg.drift_kp * ex - cfg.drift_kd * uvx
        lead_y = cfg.drift_kp * ey - cfg.drift_kd * uvy
        lead_yaw = max(-cfg.max_yaw_lead_rad, min(cfg.max_yaw_lead_rad, cfg.yaw_kp * yaw_err))
        if tilt_deg > cfg.tilt_limit_deg:
            lead_x = lead_y = 0.0      # already leaning hard: don't ask for more
        mag = math.hypot(lead_x, lead_y)
        if mag > cfg.max_lead_m:
            lead_x, lead_y = lead_x / mag * cfg.max_lead_m, lead_y / mag * cfg.max_lead_m

        self._target_x = self._ref_x + lead_x
        self._target_y = self._ref_y + lead_y
        self._target_heading = self._ref_heading + lead_yaw

        # Altitude: hold fixed target with a rate limit to avoid full throttle
        altitude_error = self._target_altitude - self._current_z
        max_step = cfg.max_velocity_z * dt
        if abs(altitude_error) > max_step:
            self._target_z = self._current_z + (max_step if altitude_error > 0 else -max_step)
        else:
            self._target_z = self._target_altitude

    def _spawn_thread(self, name, target):
        """Start a daemon thread for offboard control."""
        if self._offboard_running.get(name):
            return
        self._offboard_running[name] = True
        t = threading.Thread(target=target, daemon=True)
        t.start()
        self._offboard_threads[name] = t

    def _stop_offboard(self):
        """Stop all offboard control threads."""
        for name in self._offboard_running:
            self._offboard_running[name] = False
        self._offboard_threads.clear()
        self._log("[AUTO] Offboard control threads stopped")

    # -- Helpers -----------------------------------------------------------
    def _reset_mission(self):
        """Reset mission state for next run."""
        self._detected_tags = []
        self._publish_detected_tags()

    def _set_state(self, state):
        """Update and publish state."""
        self._state = state
        self.ctx.set("autonomous_state", state)
        self.ctx.bus.emit("autonomous_state", state)
        self._log(f"[AUTO] State: {state}")

    def _publish_detected_tags(self):
        """Publish detected tags to dashboard."""
        tag_ids = [tag["id"] for tag in self._detected_tags]
        self.ctx.set("autonomous_detected_tags", tag_ids)
        self.ctx.bus.emit("autonomous_detected_tags", ", ".join(map(str, tag_ids)) or "None")

    def _log(self, message):
        """Log message if debug logging is enabled."""
        if self.config.debug_logging:
            self._logger(message)

    def stop(self):
        """Shutdown hook."""
        with self._lock:
            self._stop_offboard()
