"""Harder virtual flights: seed sweeps, latency, noisy sensors, yaw wrap, stops."""
import math, random, statistics
import flows.autonomous_flight_controller as afc
from flows.autonomous_flight_controller import AutonomousFlightController, wrap_pi
from context import Bus, FlowContext
from test_hover_drift import SimQuad, FakeDexi, FakeROS, DT


def run(quad, seconds, delay=0, noise=0.0, forward=(), kill_at=None, seed=0):
    rng = random.Random(seed)
    c = AutonomousFlightController(FlowContext(Bus()), FakeDexi(), FakeROS(),
                                   afc.AutonomousConfig(debug_logging=False))
    c._enabled = True; c._state = "HOVER"; c._target_altitude = c._current_z = -2.0
    c._ref_x, c._ref_y, c._ref_heading = quad.x, quad.y, quad.yaw
    x0, y0, yaw0 = quad.x, quad.y, quad.yaw
    q = [(c._ref_x, c._ref_y, c._ref_heading)] * (delay + 1)   # command latency
    worst = wyaw = 0.0
    for i in range(int(seconds / DT)):
        if i in forward: c.move_forward()
        if i == kill_at: c._estop_requested = True
        c._current_x = quad.x + rng.gauss(0, noise); c._current_y = quad.y + rng.gauss(0, noise)
        c._current_heading = quad.yaw + rng.gauss(0, noise / 3)
        c._vx = quad.vx + rng.gauss(0, noise); c._vy = quad.vy + rng.gauss(0, noise)
        c._step(DT)
        q.append((c._target_x, c._target_y, c._target_heading))
        quad.step(*q.pop(0))
        if not forward:
            worst = max(worst, math.hypot(quad.x - x0, quad.y - y0))
            wyaw = max(wyaw, abs(wrap_pi(quad.yaw - yaw0)))
    return c, worst, wyaw


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  [{detail}]" if detail else ""))
    assert cond, name


# A. 200 random seeds, gusty wind
res = [run(SimQuad(wind=(0.3, -0.2), gust=0.6, yaw_dist=0.3, seed=s), 60)[1:] for s in range(200)]
d = max(r[0] for r in res); y = max(r[1] for r in res)
check("A 200 seeds: worst drift < 0.6m", d < 0.6, f"worst {d:.2f}m mean {statistics.mean(r[0] for r in res):.2f}m")
check("A 200 seeds: worst yaw < 12deg", y < math.radians(12), f"worst {math.degrees(y):.1f}deg")

# B. strong steady wind (1.0 m/s^2)
_, d, _ = run(SimQuad(wind=(1.0, 0.7)), 60)
check("B strong wind stays bounded (<1m)", d < 1.0, f"{d:.2f}m")

# C. sensor noise 5cm
_, d, yw = run(SimQuad(wind=(0.2, 0.2), gust=0.3), 60, noise=0.05)
check("C noisy sensors: still < 0.4m", d < 0.4, f"{d:.2f}m")

# D. command latency 0.3 s (3 ticks) must not go unstable
_, d, _ = run(SimQuad(wind=(0.3, 0.0), gust=0.3), 60, delay=3)
check("D 0.3s latency: stable", d < 0.6, f"{d:.2f}m")

# E. heading near +-pi: wrap must not spin the drone
q = SimQuad(gust=0.2, yaw_dist=0.2); q.yaw = math.pi - 0.02
_, d, yw = run(q, 60)
check("E yaw wrap at pi: no spin", yw < math.radians(12), f"{math.degrees(yw):.1f}deg")

# F. forward at heading pi facing the opposite way, plus noise
q = SimQuad(); q.yaw = math.pi - 0.05; x0, y0, h = q.x, q.y, q.yaw
run(q, 15, forward=(5,), noise=0.03)
fwd = (q.x - x0) * math.cos(h) + (q.y - y0) * math.sin(h)
check("F forward at yaw~pi: 0.5m", abs(fwd - 0.5) < 0.08, f"{fwd:.3f}m")

# G. 20 forward presses spam: bounded by queued goal, holds afterwards
q = SimQuad(); x0, y0, h = q.x, q.y, q.yaw
run(q, 60, forward=tuple(range(5, 25)))
fwd = (q.x - x0) * math.cos(h) + (q.y - y0) * math.sin(h)
check("G 20 presses = 10m, no overshoot", abs(fwd - 10.0) < 0.3, f"{fwd:.2f}m")

# H. forward speed never exceeds limit (no lunging)
q = SimQuad(); sp = 0.0; c = AutonomousFlightController(FlowContext(Bus()), FakeDexi(), FakeROS(), afc.AutonomousConfig(debug_logging=False))
c._enabled = True; c._state = "HOVER"; c._target_altitude = c._current_z = -2.0; c._ref_heading = 0.0
c.move_forward(); px = 0
for _ in range(100):
    c._step(DT); sp = max(sp, abs(c._ref_x - px) / DT); px = c._ref_x
check("H reference speed <= 0.4m/s", sp <= 0.4 + 1e-9, f"{sp:.3f}")

# I. e-stop mid-forward: forward refused afterwards
c.emergency_stop = None
c._estop_requested = True
check("I forward refused during e-stop", c.move_forward() is False)
print("ALL PASSED")
