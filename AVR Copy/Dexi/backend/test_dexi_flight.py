"""Checks for flows/dexi_flight.py: only DroneBlocks commands, in DroneBlocks' order.

    python test_dexi_flight.py      (no PX4, no ROS: a fake rosbridge answers)
"""
from context import Bus, FlowContext
from dexi import Dexi, FLIGHT_COMMAND_SERVICE, FLIGHT_COMMAND_TYPE, FLIGHT_COMMANDS, \
    OFFBOARD_MANAGER_TOPIC
from flows.dexi_flight import DexiFlight, FlightConfig


class FakeRos:
    """Answers every /dexi/flight/command step with success, like the manager."""
    connected = True

    def __init__(self):
        self.subs = {}
        self.calls = []        # (service, type, request)
        self.published = []    # (topic, msg)
        self.fail = set()      # commands to answer with success=False

    def subscribe(self, name, callback, **_kwargs):
        self.subs[name] = callback

    def publish(self, name, _type, msg):
        self.published.append((name, msg))

    def call_service(self, name, service_type, request, callback):
        self.calls.append((name, service_type, request))
        ok = request["command"] not in self.fail
        callback({"success": ok, "message": "Target reached" if ok else "rejected",
                  "execution_time": 0.1})
        return True

    def commands(self):
        return [(c[2]["command"], c[2]["value"]) for c in self.calls]


def make(enabled=True):
    ros = FakeRos()
    flight = DexiFlight(FlowContext(Bus()), Dexi(ros), ros,
                        FlightConfig(enabled=enabled), logger=lambda _m: None)
    flight.start()
    return ros, flight


def healthy(ros):
    ros.subs["/fmu/out/vehicle_status"]({"pre_flight_checks_pass": True,
                                         "gcs_connection_lost": False, "arming_state": 1})
    ros.subs["/fmu/out/vehicle_local_position"]({"xy_valid": True, "z_valid": True})


# 1. disabled -> nothing at all is sent, not even land
ros, flight = make(enabled=False)
healthy(ros)
assert flight.takeoff() is False and flight.manual("land") is False
assert flight.emergency_land() is False
assert ros.calls == [] and ros.published == []

# 2. enabled but no telemetry -> movement refused
ros, flight = make()
assert flight.takeoff() is False and flight.manual("forward") is False
assert ros.calls == []

# 3. healthy: the mission takeoff is arm -> offboard_takeoff 1.2446 (simple_flight.py)
healthy(ros)
assert flight.readiness_reason() == "READY"
done = []
assert flight.takeoff(lambda ok, msg: done.append(ok)) is True
assert ros.commands() == [("arm", 0.0), ("offboard_takeoff", 1.2446)], ros.commands()
assert done == [True]
assert all(c[0] == FLIGHT_COMMAND_SERVICE and c[1] == FLIGHT_COMMAND_TYPE for c in ros.calls)

# 4. forward motion = fly_forward hops of 0.5 m up to 4.572 m
import time
ros.calls.clear()
fwd = []
assert flight.start_forward_motion(lambda ok, msg: fwd.append((ok, msg))) is True
for _ in range(100):
    if fwd:
        break
    time.sleep(0.01)
hops = [v for c, v in ros.commands()]
assert {c for c, _ in ros.commands()} == {"fly_forward"}
assert abs(sum(hops) - 4.572) < 1e-4 and max(hops) <= 0.5 + 1e-6, hops
assert fwd and fwd[0][0] is True

# 5. land -> disarm, in that order
ros.calls.clear()
landed = []
assert flight.land(lambda ok, msg: landed.append(ok)) is True
assert ros.commands() == [("land", 0.0), ("disarm", 0.0)]
assert landed == [True]

# 6. every dashboard button sends a real DroneBlocks command
ros.calls.clear()
for button in ("arm", "takeoff", "forward", "backward", "left", "right", "up", "down",
               "yaw_left", "yaw_right", "land", "disarm"):
    assert flight.manual(button) is True, button
sent = ros.commands()
assert [c for c, _ in sent] == ["arm", "offboard_takeoff", "fly_forward", "fly_backward",
                                "fly_left", "fly_right", "fly_up", "fly_down",
                                "yaw_left", "yaw_right", "land", "disarm"]
assert all(c in FLIGHT_COMMANDS for c, _ in sent)
assert dict(sent)["yaw_left"] == 15.0 and dict(sent)["fly_forward"] == 0.5
assert flight.manual("self_destruct") is False

# 6b. Forward 1 s: set_velocity_body north=0.3, then stop_velocity ~1 s later
ros.calls.clear()
assert flight.forward_for(1.0) is False            # on the ground (z=0): refused
ros.subs["/fmu/out/vehicle_status"]({"pre_flight_checks_pass": True,
                                     "gcs_connection_lost": False, "arming_state": 2})
ros.subs["/fmu/out/vehicle_local_position"]({"xy_valid": True, "z_valid": True, "z": -1.2})
t0 = time.time()
assert flight.forward_for(1.0) is True
assert ros.calls[-1][2]["command"] == "set_velocity_body"
assert ros.calls[-1][2]["north"] == 0.3 and ros.calls[-1][2]["east"] == 0.0
assert flight.manual("forward") is False           # busy until the stop
while ros.calls[-1][2]["command"] != "stop_velocity" and time.time() - t0 < 3:
    time.sleep(0.02)
assert ros.calls[-1][2]["command"] == "stop_velocity" and 0.9 < time.time() - t0 < 1.5
assert flight.manual("forward") is True            # free again
healthy(ros)

# 7. a failed arm stops the takeoff (no offboard_takeoff after it)
ros.calls.clear()
ros.fail = {"arm"}
res = []
flight.takeoff(lambda ok, msg: res.append((ok, msg)))
assert ros.commands() == [("arm", 0.0)] and res[0][0] is False
ros.fail = set()

# 8. GCS link lost -> movement refused, but land/disarm still go out
ros.subs["/fmu/out/vehicle_status"]({"pre_flight_checks_pass": True, "gcs_connection_lost": True})
ros.calls.clear()
assert flight.manual("forward") is False
assert flight.manual("land") is True and flight.manual("disarm") is True
assert [c for c, _ in ros.commands()] == ["land", "disarm"]

# 9. emergency land: immediate `land` on /dexi/offboard_manager, then land + disarm steps
ros.calls.clear()
assert flight.emergency_land() is True
assert ros.published == [(OFFBOARD_MANAGER_TOPIC, {"command": "land", "distance_or_degrees": 0.0,
                                                   "north": 0.0, "east": 0.0, "down": 0.0,
                                                   "yaw": 0.0})]
assert [c for c, _ in ros.commands()] == ["land", "disarm"]

# 10. rosbridge down -> reported as not sent
ros.call_service = lambda *a: False
healthy(ros)
assert flight.manual("forward") is False

# 11. nothing in the flight path publishes PX4 input topics
assert not any(t.startswith("/fmu/in/") for t, _ in ros.published)
print("PASS: DEXI flight uses only DroneBlocks offboard-manager commands")
