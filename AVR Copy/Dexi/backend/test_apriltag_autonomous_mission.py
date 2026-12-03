"""Self-checks for the safe AprilTag checkpoint mission.

Run from ``Dexi/backend`` with:
    python test_apriltag_autonomous_mission.py
"""
from context import Bus, FlowContext
from flows.apriltag_autonomous_mission import (
    AprilTagAutonomousMission,
    DryRunFlightController,
    MissionConfig,
    MissionState,
    extract_apriltag_ids,
)


class FakeRos:
    def __init__(self):
        self.subs = {}

    def subscribe(self, name, callback, message_type="", throttle_rate=0):
        self.subs[name] = callback


def make_mission(required_ids=(1, 2, 3, 4), minimum=1):
    logs = []
    flight = DryRunFlightController(logger=logs.append)
    mission = AprilTagAutonomousMission(
        FlowContext(Bus()), FakeRos(), flight,
        MissionConfig(required_tag_ids=required_ids,
                      min_detections_per_tag=minimum),
        logger=logs.append)
    mission.start()
    return mission, flight, logs


# Phase 1's production configuration has all seven field checkpoints.
assert MissionConfig().required_tag_ids == (0, 1, 2, 3, 4, 5, 6)

# 1. The mission is idle until an explicit start action.
mission, flight, logs = make_mission()
assert mission.state == MissionState.IDLE
assert flight.actions == []

# 2. Start goes through TAKEOFF and reaches the forward SEARCHING state.
assert mission.start_mission() is True
assert mission.state == MissionState.SEARCHING
assert MissionState.TAKEOFF in mission.state_history
assert flight.actions == ["takeoff", "start_forward_motion"]

# 3. A configured integer ID is stored as the actual tag ID.
mission._on_apriltag({"detections": [{"id": 1}]})
assert mission.detected_ids == (1,)
assert mission.state == MissionState.SEARCHING

# 4. Repeated detections never record the same checkpoint twice.
mission._on_apriltag({"detections": [{"id": 1}]})
assert mission.detected_ids == (1,)
assert any("Already recorded ID=1" in line for line in logs)

# 5. IDs outside the configured mission are ignored.
mission._on_apriltag({"detections": [{"id": 99}]})
assert mission.detected_ids == (1,)

# 6. Several detections in one payload are processed safely and uniquely.
mission._on_apriltag({"detections": [{"id": 2}, {"id": 3}, {"id": 2}]})
assert mission.detected_ids == (1, 2, 3)

# 7/8. Completion waits for every configured ID, then requests stop and land.
assert mission.is_complete is False
mission._on_apriltag({"detections": [{"id": 4}]})
assert mission.is_complete is True
assert mission.state == MissionState.MISSION_COMPLETE
assert flight.actions == ["takeoff", "start_forward_motion", "stop_motion", "land"]

# Confirmation count is configured, rather than hard-coded.
confirmed, _, _ = make_mission(required_ids=(7,), minimum=2)
confirmed.start_mission()
confirmed._on_apriltag({"detections": [{"id": 7}]})
assert confirmed.detected_ids == () and not confirmed.is_complete
confirmed._on_apriltag({"detections": [{"id": 7}]})
assert confirmed.detected_ids == (7,) and confirmed.is_complete

# 9. Abort asks the dry-run controller for a safe stop and enters ABORTED.
aborted, abort_flight, _ = make_mission(required_ids=(1,))
aborted.start_mission()
assert aborted.abort_mission() is True
assert aborted.state == MissionState.ABORTED
assert abort_flight.actions == ["takeoff", "start_forward_motion", "stop_motion", "abort"]

# 10. Empty and malformed messages do not crash or change mission progress.
safe, _, _ = make_mission(required_ids=(1,))
safe.start_mission()
for payload in (None, {}, {"detections": None}, {"detections": "bad"},
                {"detections": [None, {}, {"id": "1"}, {"id": True}]}):
    safe._on_apriltag(payload)
assert safe.detected_ids == () and safe.state == MissionState.SEARCHING
assert extract_apriltag_ids({"detections": [{"id": 2}, {"id": 2}, {"id": "3"}]}) == [2]

print("PASS: AprilTag autonomous mission self-checks")
