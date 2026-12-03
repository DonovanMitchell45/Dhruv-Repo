"""Simulations for the live manager adapter; no PX4 hardware is contacted."""
from context import Bus, FlowContext
from flows.dexi_offboard_manager_mission import (
    DexiOffboardManagerMission, LiveMissionConfig, MANAGER_SERVICE,
)


class FakeRos:
    connected = True

    def __init__(self):
        self.subs = {}
        self.calls = []

    def subscribe(self, name, callback, **_kwargs):
        self.subs[name] = callback

    def call_service(self, name, service_type, request, callback):
        self.calls.append((name, service_type, request))
        callback({"success": True, "message": "accepted", "execution_time": 0.1})


ros = FakeRos()
adapter = DexiOffboardManagerMission(
    FlowContext(Bus()), ros,
    LiveMissionConfig(enabled=True, verified_manager_speed_mps=0.5),
    logger=lambda _message: None,
)
adapter.start()
assert adapter.takeoff() is False  # no telemetry means no movement request
assert ros.calls == []

status = {
    "pre_flight_checks_pass": True, "gcs_connection_lost": False,
    "heading_good_for_control": True, "dead_reckoning": False,
    "arming_state": 2,
}
ros.subs["/fmu/out/vehicle_status"](status)
ros.subs["/fmu/out/vehicle_local_position"]({"xy_valid": True, "z_valid": True})
assert adapter.readiness_reason() == "READY"

takeoff = []
assert adapter.takeoff(lambda success, message: takeoff.append((success, message))) is True
assert takeoff == [(True, "accepted")]
assert ros.calls[-1][0] == MANAGER_SERVICE
assert ros.calls[-1][2]["command"] == "takeoff"
assert ros.calls[-1][2]["parameter"] == 1.2446

forward = []
assert adapter.start_forward_motion(lambda success, message: forward.append((success, message))) is True
assert forward == [(True, "accepted")]
assert ros.calls[-1][2]["command"] == "fly_forward"
assert ros.calls[-1][2]["parameter"] == 4.572
assert ros.calls[-1][2]["timeout"] == 10.0

assert adapter.forward_step() is True   # dashboard Forward button path
assert ros.calls[-1][0] == MANAGER_SERVICE
assert ros.calls[-1][2]["command"] == "fly_forward"
assert ros.calls[-1][2]["parameter"] == 0.5
ros.call_service = lambda *a: False      # rosbridge down
assert adapter.forward_step() is False
ros.calls.clear()
del ros.call_service

landing = []
assert adapter.land(lambda success, message: landing.append((success, message))) is True
assert ros.calls[-1][2]["command"] == "land"
assert landing == []  # manager acceptance alone is not landing confirmation
status["arming_state"] = 1
ros.subs["/fmu/out/vehicle_status"](status)
assert landing and landing[0][0] is True
print("PASS: guarded DEXI manager mission adapter")
