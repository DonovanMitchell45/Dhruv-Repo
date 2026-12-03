"""Virtual flights: does the drone reach the height you set, and does Forward work
while it is still climbing?

Goes through the real arm -> hover path (_on_vehicle_status), then drives the
control loop synchronously at 10 Hz of simulated time. The simulated craft starts
on a platform at z = -0.7 (NED, i.e. 0.7 m above the local origin) so the check
is "height above where it launched", which is what the slider means.
"""
import math
import flows.autonomous_flight_controller as afc
from flows.autonomous_flight_controller import AutonomousFlightController
from context import Bus, FlowContext

DT = 0.1
LAUNCH_Z = -0.7            # NED z of the launch platform (up is negative)


class FakeDexi:
    def set_mode(self, *a): pass
    def force_disarm(self): pass


class FakeROS:
    def subscribe(self, *a, **k): pass
    def publish(self, *a, **k): pass


class Quad:
    """Follows the setpoint like a lagged PX4 position loop (all three axes)."""
    def __init__(self):
        self.x = self.y = 0.0
        self.z = LAUNCH_Z
        self.vx = self.vy = self.vz = 0.0

    def step(self, sx, sy, sz, dt=DT):
        for axis, sp in (("x", sx), ("y", sy), ("z", sz)):
            pos, vel = getattr(self, axis), getattr(self, "v" + axis)
            vel += (2.0 * (sp - pos) - 2.5 * vel) * dt
            setattr(self, "v" + axis, vel)
            setattr(self, axis, pos + vel * dt)

    @property
    def height(self):
        return LAUNCH_Z - self.z          # metres above the launch platform


class Flight:
    def __init__(self, height=2.0):
        self.q = Quad()
        self.c = AutonomousFlightController(
            FlowContext(Bus()), FakeDexi(), FakeROS(),
            afc.AutonomousConfig(target_altitude_m=height, debug_logging=False,
                                allow_raw_px4_control=True))   # simulator opt-in (main's safety gate)
        self.c._spawn_thread = lambda *a: None        # we drive the loop ourselves
        self.c._current_flight_mode = afc.OFFBOARD_NAV_STATE
        self.c.set_enabled(True)
        self.sense()

    def sense(self):
        c, q = self.c, self.q
        c._current_x, c._current_y, c._current_z = q.x, q.y, q.z
        c._current_heading = 0.0
        c._vx, c._vy = q.vx, q.vy

    def arm(self):
        self.c._on_vehicle_status({"arming_state": afc.ARMING_STATE_ARMED, "nav_state": 14})

    def fly(self, seconds, at=None):
        """at: {step_index: callable} actions to run at that tick."""
        for i in range(int(seconds / DT)):
            if at and i in at:
                at[i]()
            self.sense()
            self.c._step(DT)
            self.q.step(self.c._target_x, self.c._target_y, self.c._target_z)


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  [{detail}]" if detail else ""))
    assert cond, name


# 1. The set height is the height reached, measured above the launch point.
for h in (1.0, 2.0, 3.5):
    f = Flight(h); f.arm(); f.fly(120)
    check(f"1 target {h} m -> reaches it", abs(f.q.height - h) < 0.05, f"{f.q.height:.3f}m")

# 2. Slider moved BEFORE arming still counts.
f = Flight(2.0); f.c.set_target_altitude(3.0); f.arm(); f.fly(120)
check("2 slider before arming -> 3.0 m", abs(f.q.height - 3.0) < 0.05, f"{f.q.height:.3f}m")

# 3. Slider moved IN FLIGHT: the new number is the new height above launch.
f = Flight(2.0); f.arm(); f.fly(60)
f.c.set_target_altitude(3.0); f.fly(120)
check("3 slider 2 -> 3 m in flight", abs(f.q.height - 3.0) < 0.05, f"{f.q.height:.3f}m")
f.c.set_target_altitude(1.0); f.fly(120)
check("3 slider 3 -> 1 m in flight", abs(f.q.height - 1.0) < 0.05, f"{f.q.height:.3f}m")

# 4. +0.5 / -0.5 buttons in flight.
f = Flight(2.0); f.arm(); f.fly(60)
f.c.adjust_altitude_up(); f.fly(60)
check("4 +0.5 button -> 2.5 m", abs(f.q.height - 2.5) < 0.05, f"{f.q.height:.3f}m")
f.c.adjust_altitude_down(); f.c.adjust_altitude_down(); f.fly(60)
check("4 -0.5 x2 -> 1.5 m", abs(f.q.height - 1.5) < 0.05, f"{f.q.height:.3f}m")

# 5. Slider dragged repeatedly in flight must not compound.
f = Flight(2.0); f.arm(); f.fly(60)
for _ in range(5):
    f.c.set_target_altitude(2.5); f.fly(1)
f.fly(120)
check("5 repeated slider events don't compound", abs(f.q.height - 2.5) < 0.05, f"{f.q.height:.3f}m")

# 6. Forward works while still climbing (does not wait for the target height).
f = Flight(1.0); f.arm()
pressed = {}
def press():
    pressed["ok"] = f.c.move_forward(); pressed["h"] = f.q.height
f.fly(0.5, at={2: press})
check("6 forward accepted during climb", pressed.get("ok") is True and pressed["h"] < 0.2,
      f"accepted={pressed.get('ok')} at height {pressed.get('h', 0):.2f}m")
f.fly(10)
check("6 it moved forward while still climbing", f.q.x > 0.4 and f.q.height < 0.9,
      f"x {f.q.x:.2f}m while only {f.q.height:.2f}m up")
f.fly(120)
check("6 forward finished: 0.5 m and still the right height",
      abs(f.q.x - 0.5) < 0.05 and abs(f.q.height - 1.0) < 0.05,
      f"x {f.q.x:.3f}m, height {f.q.height:.3f}m")

# 7. Forward is still refused when the drone is not flying (not armed / e-stopped).
f = Flight(2.0)
check("7 forward refused before arming", f.c.move_forward() is False)
f.arm(); f.fly(3); f.c.emergency_stop()
check("7 forward refused after e-stop", f.c.move_forward() is False)
print("ALL PASSED")
