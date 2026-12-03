"""Virtual flight sims for the anti-drift hover layer and forward button.

A point-mass quad (position + yaw, lag-limited response to the position
setpoint) is flown with wind gusts, constant wind, sensor-ish velocity noise
and yaw torque disturbances. The controller's _step() is driven synchronously
at 10 Hz of simulated time, so the whole file runs in about a second.
"""
import math, random
import flows.autonomous_flight_controller as afc
from flows.autonomous_flight_controller import AutonomousFlightController, wrap_pi
from context import Bus, FlowContext

DT = 0.1


class FakeDexi:
    def set_mode(self, *a): pass
    def force_disarm(self): pass


class FakeROS:
    def subscribe(self, *a, **k): pass
    def publish(self, *a, **k): pass


class SimQuad:
    """Position/yaw follow the setpoint like a sluggish PX4 loop, plus disturbances."""
    def __init__(self, wind=(0, 0), gust=0.0, yaw_dist=0.0, seed=1):
        self.x = self.y = 0.0; self.vx = self.vy = 0.0
        self.yaw = 0.3; self.rng = random.Random(seed)
        self.wind, self.gust, self.yaw_dist = wind, gust, yaw_dist

    def step(self, sp_x, sp_y, sp_yaw, dt=DT):
        # PD position loop (what PX4 does), with wind as an acceleration disturbance
        ax = 2.0 * (sp_x - self.x) - 2.5 * self.vx + self.wind[0] + self.rng.gauss(0, self.gust)
        ay = 2.0 * (sp_y - self.y) - 2.5 * self.vy + self.wind[1] + self.rng.gauss(0, self.gust)
        self.vx += ax * dt; self.vy += ay * dt
        self.x += self.vx * dt; self.y += self.vy * dt
        # yaw loop with random torque disturbance
        self.yaw += 1.5 * wrap_pi(sp_yaw - self.yaw) * dt + self.rng.gauss(0, self.yaw_dist) * dt


def fly(quad, seconds, press_forward_at=()):
    c = AutonomousFlightController(FlowContext(Bus()), FakeDexi(), FakeROS(),
                                   afc.AutonomousConfig(debug_logging=False))
    c._enabled = True; c._state = "HOVER"
    c._current_x, c._current_y, c._current_heading = quad.x, quad.y, quad.yaw
    c._target_altitude = c._current_z = -2.0
    c._start_hover_control = None
    c._ref_x, c._ref_y, c._ref_heading = quad.x, quad.y, quad.yaw
    x0, y0, yaw0 = quad.x, quad.y, quad.yaw
    worst = worst_yaw = 0.0
    for i in range(int(seconds / DT)):
        if i in press_forward_at: c.move_forward()
        c._current_x, c._current_y, c._current_heading = quad.x, quad.y, quad.yaw
        c._vx, c._vy = quad.vx, quad.vy
        c._step(DT)
        quad.step(c._target_x, c._target_y, c._target_heading)
        if not press_forward_at:
            worst = max(worst, math.hypot(quad.x - x0, quad.y - y0))
            worst_yaw = max(worst_yaw, abs(wrap_pi(quad.yaw - yaw0)))
    return c, worst, worst_yaw


def baseline_drift(quad, seconds):
    """Same sim, setpoint = current position (the old behaviour: nothing is defended)."""
    x0, y0, worst = quad.x, quad.y, 0.0
    for _ in range(int(seconds / DT)):
        quad.step(quad.x, quad.y, quad.yaw)
        worst = max(worst, math.hypot(quad.x - x0, quad.y - y0))
    return worst


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  [{detail}]" if detail else ""))
    assert cond, name


# 1. calm air: no movement, no turning
_, d, yw = fly(SimQuad(), 30)
check("1 calm: no drift, no turn", d < 0.01 and yw < 0.01, f"drift {d:.3f}m yaw {math.degrees(yw):.2f}deg")

# 2. constant wind: old behaviour runs away, new one holds
old = baseline_drift(SimQuad(wind=(0.4, -0.3)), 30)
_, d, yw = fly(SimQuad(wind=(0.4, -0.3)), 30)
check("2 wind: drift bounded and far below old behaviour", d < 0.35 and d < old / 5,
      f"new {d:.2f}m vs old {old:.1f}m")

# 3. gusts + yaw disturbance over 2 minutes
c, d, yw = fly(SimQuad(wind=(0.2, 0.2), gust=0.6, yaw_dist=0.3), 120)
check("3 gusts: stays within 0.5m", d < 0.5, f"{d:.2f}m")
check("3 gusts: yaw holds within 8deg", yw < math.radians(8), f"{math.degrees(yw):.1f}deg")

# 4. initial shove (someone bumps it at 1.5 m/s)
q = SimQuad(); q.vx = 1.5
_, d, _ = fly(q, 20)
check("4 shove: recovers", math.hypot(q.x, q.y) < 0.05, f"final {math.hypot(q.x, q.y):.3f}m, peak {d:.2f}m")

# 5. forward button: moves 0.5m along heading, doesn't turn, then holds
q = SimQuad(); x0, y0, yaw0 = q.x, q.y, q.yaw
c, _, _ = fly(q, 15, press_forward_at=(5,))
fwd = (q.x - x0) * math.cos(yaw0) + (q.y - y0) * math.sin(yaw0)
side = -(q.x - x0) * math.sin(yaw0) + (q.y - y0) * math.cos(yaw0)
check("5 forward: moved 0.5m forward", abs(fwd - 0.5) < 0.05, f"{fwd:.3f}m")
check("5 forward: no sideways slip / no turn", abs(side) < 0.05 and abs(wrap_pi(q.yaw - yaw0)) < 0.02,
      f"side {side:.3f}m")
check("5 forward: stops and holds", math.hypot(q.vx, q.vy) < 0.01 and c._goal is None)

# 6. three presses queue to 1.5m, in wind
q = SimQuad(wind=(0.0, 0.3)); x0, y0, yaw0 = q.x, q.y, q.yaw
fly(q, 25, press_forward_at=(5, 6, 7))
fwd = (q.x - x0) * math.cos(yaw0) + (q.y - y0) * math.sin(yaw0)
check("6 forward x3 in wind: ~1.5m", abs(fwd - 1.5) < 0.2, f"{fwd:.3f}m")

# 7. forward refused when not hovering
c = AutonomousFlightController(FlowContext(Bus()), FakeDexi(), FakeROS(), afc.AutonomousConfig(debug_logging=False))
check("7 forward ignored when not hovering", c.move_forward() is False)

# 8. tilt guard stops adding lead
c, _, _ = fly(SimQuad(), 1)
c._roll = math.radians(30); c._current_x = -1.0; c._step(DT)
check("8 over-tilt: no extra lead", abs(c._target_x - c._ref_x) < 1e-9)
print("ALL PASSED")
