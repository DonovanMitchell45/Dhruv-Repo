"""Safe AprilTag checkpoint mission for DEXI.

This flow intentionally separates three responsibilities:

* the existing ``april_tag_yolo_scanner`` remains the dashboard/LED feature;
* this controller records real AprilTag IDs and owns the mission state machine;
* ``MissionFlightInterface`` represents flight actions without coupling this
  mission to PX4.  ``main.py`` supplies only ``DryRunFlightController``.

The default backend is logging-only. A separately validated PX4 adapter can
implement ``MissionFlightInterface`` without changing the AprilTag state
machine in this module.
"""
from dataclasses import dataclass, field
from enum import Enum
import threading


# ---------------------------------------------------------------------------
# Mission configuration -- Phase 1's seven checkpoint route, in field order.
# Keep these values here so the mission does not spread configuration literals
# across the controller, dashboard, or tests.
REQUIRED_TAG_IDS = [0, 1, 2, 3, 4, 5, 6]
IGNORE_DUPLICATE_IDS = True
MIN_DETECTIONS_PER_TAG = 1
MISSION_DEBUG_LOGGING = True
DRY_RUN_MODE = True

APRILTAG_DETECTIONS_TOPIC = "/apriltag_detections"
APRILTAG_DETECTIONS_TYPE = "apriltag_msgs/msg/AprilTagDetectionArray"


class MissionState(str, Enum):
    """States published to the dashboard as their string values."""

    IDLE = "IDLE"
    TAKEOFF = "TAKEOFF"
    SEARCHING = "SEARCHING"
    TAG_DETECTED = "TAG_DETECTED"
    MISSION_COMPLETE = "MISSION_COMPLETE"
    LANDING = "LANDING"
    ABORTED = "ABORTED"


@dataclass
class MissionConfig:
    """Configuration injected into a mission controller.

    ``required_tag_ids`` defaults to the single, clearly marked configuration
    list above.  Tests and a future mission launcher can inject their own list
    without changing module-level production configuration.
    """

    required_tag_ids: tuple = field(default_factory=lambda: tuple(REQUIRED_TAG_IDS))
    ignore_duplicate_ids: bool = IGNORE_DUPLICATE_IDS
    min_detections_per_tag: int = MIN_DETECTIONS_PER_TAG
    debug_logging: bool = MISSION_DEBUG_LOGGING
    dry_run: bool = DRY_RUN_MODE
    no_tag_timeout_s: float = 10.0


class MissionFlightInterface:
    """Flight actions the mission may request; implementations own safety.

    The state machine deliberately has no access to ``Dexi`` or
    ``PX4RawOffboard``.  That keeps this mission testable and prevents merely
    starting the dashboard from commanding a vehicle.
    """

    def takeoff(self, completed=None):
        raise NotImplementedError

    def start_forward_motion(self, completed=None):
        raise NotImplementedError

    def stop_motion(self):
        raise NotImplementedError

    def land(self, completed=None):
        raise NotImplementedError

    def abort(self):
        raise NotImplementedError


class DryRunFlightController(MissionFlightInterface):
    """Logging-only flight implementation used by ``main.py`` and tests."""

    def __init__(self, logger=print):
        self.actions = []
        self._logger = logger

    def _record(self, action):
        self.actions.append(action)
        self._logger(f"[MISSION][DRY-RUN] {action.replace('_', ' ')} requested")

    def takeoff(self, completed=None):
        self._record("takeoff")
        if completed:
            completed(True, "dry-run takeoff")

    def start_forward_motion(self, completed=None):
        self._record("start_forward_motion")

    def stop_motion(self):
        self._record("stop_motion")

    def land(self, completed=None):
        self._record("land")
        if completed:
            completed(True, "dry-run landing")

    def abort(self):
        self._record("abort")


def extract_apriltag_ids(payload):
    """Return integer IDs from the known AprilTagDetectionArray payload shape.

    rosbridge supplies dictionaries such as ``{"detections": [{"id": 2}]}``.
    Invalid entries, booleans, strings, and malformed payloads are ignored so a
    bad detector message cannot interrupt the mission callback.
    """
    if not isinstance(payload, dict):
        return []
    detections = payload.get("detections")
    if not isinstance(detections, (list, tuple)):
        return []

    ids = []
    seen_in_message = set()
    for detection in detections:
        if not isinstance(detection, dict):
            continue
        tag_id = detection.get("id")
        if type(tag_id) is not int or tag_id in seen_in_message:
            continue
        seen_in_message.add(tag_id)
        ids.append(tag_id)
    return ids


class AprilTagAutonomousMission:
    """Record configured checkpoints while a safe straight-path mission runs."""

    name = "AprilTag Autonomous Mission"
    ENABLED = True  # Subscribing is safe; forward motion needs explicit start.

    def __init__(self, ctx, ros, flight_controller, config=None, logger=print):
        self.ctx = ctx
        self.ros = ros
        self.flight = flight_controller
        self.config = config or MissionConfig()
        self._logger = logger
        self._lock = threading.RLock()
        self._subscribed = False
        self._state = MissionState.IDLE
        self._state_history = [MissionState.IDLE]
        self._detected_ids = []
        self._detected_set = set()
        self._candidate_counts = {}
        self._required_ids = ()
        self._completed = False
        self._no_tag_timer = None
        self._publish_state()
        self._publish_progress()

    @property
    def state(self):
        return self._state

    @property
    def state_history(self):
        return tuple(self._state_history)

    @property
    def detected_ids(self):
        """Accepted, unique IDs in the order the mission recorded them."""
        return tuple(self._detected_ids)

    @property
    def is_complete(self):
        return self._completed

    def start(self):
        """Subscribe once.  This alone never takes off or starts movement."""
        if self._subscribed:
            return
        self.ros.subscribe(APRILTAG_DETECTIONS_TOPIC, self._on_apriltag,
                           message_type=APRILTAG_DETECTIONS_TYPE)
        self._subscribed = True

    # -- explicit dashboard entry points ---------------------------------
    def start_mission(self):
        """Run the safe start sequence after a deliberate user action."""
        with self._lock:
            if not self._validate_config():
                return False
            if self._state in (MissionState.TAKEOFF, MissionState.SEARCHING,
                               MissionState.TAG_DETECTED, MissionState.LANDING):
                self._log("[MISSION] Already running; start request ignored")
                return False

            self._reset_progress()
            self._completed = False
            self._log("[MISSION] Starting (DRY-RUN)" if self.config.dry_run
                      else "[MISSION] Starting")
            self._set_state(MissionState.TAKEOFF)
            accepted = self.flight.takeoff(self._on_takeoff_complete)
            if accepted is False:
                self._set_state(MissionState.ABORTED)
                self._log("[MISSION] Takeoff request refused")
                return False
            return True

    def abort_mission(self):
        """Request a safe stop through the injected flight interface."""
        with self._lock:
            if self._state == MissionState.ABORTED:
                return False
            self.flight.stop_motion()
            self.flight.abort()
            self._cancel_no_tag_timer()
            self._set_state(MissionState.ABORTED)
            self._log("[MISSION] Aborted")
            return True

    def reset_mission(self):
        """Clear recorded checkpoints without requesting any flight action."""
        with self._lock:
            if self._state in (MissionState.TAKEOFF, MissionState.SEARCHING,
                               MissionState.TAG_DETECTED, MissionState.LANDING):
                self._log("[MISSION] Cannot reset while running; abort first")
                return False
            self._completed = False
            self._reset_progress()
            self._set_state(MissionState.IDLE)
            self._log("[MISSION] Reset to IDLE")
            return True

    # -- ROS subscription -------------------------------------------------
    def _on_apriltag(self, payload):
        """Process a detector callback independently of the LED scanner."""
        with self._lock:
            if self._state != MissionState.SEARCHING:
                return

            tag_ids = extract_apriltag_ids(payload)
            if not tag_ids:
                self._log("[APRILTAG] No valid IDs in detection payload", debug=True)
                return

            for tag_id in tag_ids:
                self._log(f"[APRILTAG] Detected ID={tag_id}")
                if tag_id not in self._required_ids:
                    self._log(f"[MISSION] Unknown/unconfigured ID={tag_id}; ignoring")
                    continue
                if tag_id in self._detected_set:
                    self._handle_duplicate(tag_id)
                    continue

                count = self._candidate_counts.get(tag_id, 0) + 1
                self._candidate_counts[tag_id] = count
                if count < self.config.min_detections_per_tag:
                    self._log("[MISSION] ID=%s seen %s/%s times; waiting for confirmation" %
                              (tag_id, count, self.config.min_detections_per_tag))
                    continue

                self._set_state(MissionState.TAG_DETECTED)
                self._detected_set.add(tag_id)
                self._detected_ids.append(tag_id)
                self._log(f"[MISSION] Recorded new tag: {tag_id}")
                self._publish_progress()
                self._cancel_no_tag_timer()

                if self._detected_set == set(self._required_ids):
                    self._complete_mission()
                    break

                # A tag event is transient: resume the predetermined path.
                self._set_state(MissionState.SEARCHING)

    # -- state and safety helpers ----------------------------------------
    def _complete_mission(self):
        self._completed = True
        self._log("[MISSION] All required tags found")
        self._set_state(MissionState.MISSION_COMPLETE)
        self._begin_landing("route complete")

    def _on_takeoff_complete(self, success, message=""):
        """Start searching only after the flight backend accepts takeoff."""
        with self._lock:
            if self._state != MissionState.TAKEOFF:
                return
            if not success:
                self._set_state(MissionState.ABORTED)
                self._log(f"[MISSION] Takeoff failed: {message}")
                return
            self._set_state(MissionState.SEARCHING)
            self._start_no_tag_timer()
            accepted = self.flight.start_forward_motion(self._on_forward_complete)
            if accepted is False:
                self._begin_landing("forward command refused")

    def _on_forward_complete(self, success, message=""):
        with self._lock:
            if self._state == MissionState.SEARCHING and not self._completed:
                self._begin_landing("maximum distance reached" if success else
                                    f"forward command failed: {message}")

    def _start_no_tag_timer(self):
        self._cancel_no_tag_timer()
        timeout = float(self.config.no_tag_timeout_s)
        if timeout > 0:
            self._no_tag_timer = threading.Timer(timeout, self._on_no_tag_timeout)
            self._no_tag_timer.daemon = True
            self._no_tag_timer.start()

    def _cancel_no_tag_timer(self):
        if self._no_tag_timer:
            self._no_tag_timer.cancel()
            self._no_tag_timer = None

    def _on_no_tag_timeout(self):
        with self._lock:
            if self._state == MissionState.SEARCHING and not self._detected_ids:
                self._begin_landing("no AprilTag detected before timeout")

    def _begin_landing(self, reason):
        if self._state == MissionState.LANDING:
            return
        self._cancel_no_tag_timer()
        self._log(f"[MISSION] Landing: {reason}")
        self.flight.stop_motion()
        self._set_state(MissionState.LANDING)
        accepted = self.flight.land(self._on_land_complete)
        if accepted is False:
            self._set_state(MissionState.ABORTED)
            self._log("[MISSION] Landing command refused")

    def _on_land_complete(self, success, message=""):
        with self._lock:
            if self._state != MissionState.LANDING:
                return
            if not success:
                self._set_state(MissionState.ABORTED)
                self._log(f"[MISSION] Landing was not confirmed: {message}")
                return
            self._set_state(MissionState.MISSION_COMPLETE)
            self._log("[MISSION] Landing and disarm confirmed; manual handoff ready")

    def _handle_duplicate(self, tag_id):
        if self.config.ignore_duplicate_ids:
            self._log(f"[MISSION] Already recorded ID={tag_id}; ignoring duplicate")
        else:
            # Never re-record a checkpoint: the mission requirement is unique
            # IDs.  This setting merely makes repeated observations visible.
            self._log(f"[MISSION] Duplicate ID={tag_id} observed; not re-recorded")

    def _validate_config(self):
        try:
            required_ids = tuple(self.config.required_tag_ids)
        except TypeError:
            self._log("[MISSION] Cannot start: required_tag_ids must be iterable")
            return False
        if not required_ids:
            self._log("[MISSION] Cannot start: REQUIRED_TAG_IDS is empty; configure it first")
            return False
        if any(type(tag_id) is not int for tag_id in required_ids):
            self._log("[MISSION] Cannot start: every required tag ID must be an integer")
            return False
        if len(set(required_ids)) != len(required_ids):
            self._log("[MISSION] Cannot start: REQUIRED_TAG_IDS contains duplicates")
            return False
        if self.config.min_detections_per_tag < 1:
            self._log("[MISSION] Cannot start: min_detections_per_tag must be at least 1")
            return False
        self._required_ids = required_ids
        return True

    def _reset_progress(self):
        self._detected_ids = []
        self._detected_set = set()
        self._candidate_counts = {}
        self._publish_progress()

    def _set_state(self, state):
        self._state = state
        self._state_history.append(state)
        self._publish_state()
        self._log(f"[MISSION] State: {state.value}")

    def _publish_state(self):
        self.ctx.set("mission_state", self._state.value)
        self.ctx.bus.emit("mission_state", self._state.value)

    def _publish_progress(self):
        detected = list(self._detected_ids)
        total = len(self._required_ids)
        progress = f"{len(detected)}/{total}"
        self.ctx.set("mission_detected_ids", detected)
        self.ctx.set("mission_progress", progress)
        self.ctx.bus.emit("mission_detected_ids", ", ".join(map(str, detected)) or "None")
        self.ctx.bus.emit("mission_progress", progress)
        if total:
            self._log(f"[MISSION] Progress: {progress}")

    def _log(self, message, debug=False):
        if not debug or self.config.debug_logging:
            self._logger(message)

    def stop(self):
        """Shutdown hook: an active mission is stopped through the safe adapter."""
        if self._state in (MissionState.TAKEOFF, MissionState.SEARCHING,
                           MissionState.TAG_DETECTED, MissionState.LANDING):
            self.abort_mission()
