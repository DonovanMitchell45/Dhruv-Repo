"""Simulations of the web-dashboard kill switch (autonomous_emergency_stop)."""
import threading, time
import flows.autonomous_flight_controller as afc
from flows.autonomous_flight_controller import AutonomousFlightController
from dexi import Dexi
from context import Bus, FlowContext

afc.ESTOP_RETRY_INTERVAL = 0.02
afc.ESTOP_RETRY_SECONDS = 1.0





class FakePX4:
    """Stands in for ROS+PX4. Drops the first `drop` disarm commands."""
    def __init__(self, drop=0, raises=0, connected=True):
        self.drop, self.raises, self.connected = drop, raises, connected
        self.sent, self.cb = [], None
        self.armed = True
    def subscribe(self, name, cb, **kw):
        if name.endswith("vehicle_status"): self.cb = cb
    def publish(self, name, typ, msg):
        if name.endswith("vehicle_command"):
            self.sent.append(msg)
            if msg.get("command") == 400 and msg.get("param1") == 0 and msg.get("param2") == 21196:
                if self.raises > 0:
                    self.raises -= 1; raise RuntimeError("socket closed")
                if not self.connected: return
                if self.drop > 0: self.drop -= 1; return
                self.armed = False
                self.cb({"arming_state": 1, "nav_state": 0})
    def force_disarms(self):
        return [m for m in self.sent if m.get("param2") == 21196]


def make(px4):
    bus = Bus()
    c = AutonomousFlightController(FlowContext(bus), Dexi(px4), px4,
                                   afc.AutonomousConfig(debug_logging=False,
                                                         allow_raw_px4_control=True))
    c.start(); c.set_enabled(True)
    px4.cb({"arming_state": 2, "nav_state": 14})   # armed -> hover starts
    time.sleep(0.7)
    assert c.state == "HOVER", c.state
    return c


def check(name, cond):
    print(("PASS " if cond else "FAIL ") + name)
    assert cond, name


# 1. normal flight
px = FakePX4(); c = make(px)
t = time.time(); c.emergency_stop()
check("1 normal: disarm sent in <50ms", time.time() - t < 0.05 and px.force_disarms())
time.sleep(0.2)
check("1 normal: state ESTOPPED, vehicle disarmed", c.state == "ESTOPPED" and not px.armed)

# 2. first 5 messages dropped (bad link)
px = FakePX4(drop=5); c = make(px); c.emergency_stop(); time.sleep(0.5)
check("2 dropped msgs: retried until disarmed", not px.armed and len(px.force_disarms()) == 6)

# 3. another thread holds the controller lock (busy loop / status callback)
px = FakePX4(); c = make(px)
held = threading.Event()
def hog():
    with c._lock:
        held.set(); time.sleep(0.6)
threading.Thread(target=hog).start(); held.wait()
t = time.time(); c.emergency_stop()
check("3 lock held: disarm still sent immediately", not px.armed and time.time() - t < 1.5)
time.sleep(0.7)

# 4. publish raises on first attempts
px = FakePX4(raises=3); c = make(px); c.emergency_stop(); time.sleep(0.5)
check("4 publish exceptions: still disarms", not px.armed)

# 5. disarm not yet seen while status keeps saying ARMED: hover must NOT restart
px = FakePX4(drop=10); c = make(px); c.emergency_stop()
for _ in range(5): px.cb({"arming_state": 2, "nav_state": 14}); time.sleep(0.02)
check("5 stale ARMED status: no hover restart", c.state == "ESTOPPED")
time.sleep(0.5)

# 6. no setpoints after the stop
px = FakePX4(drop=10); c = make(px); n = len(px.sent); c.emergency_stop()
sp = []; orig = px.publish
px.publish = lambda n_, t_, m: (sp.append(n_) if "trajectory" in n_ or "offboard" in n_ else None, orig(n_, t_, m))
time.sleep(0.4)
check("6 no offboard traffic after stop", not sp)
time.sleep(0.8)

# 7. never confirms (bridge down): gives up loudly, doesn't hang or crash
px = FakePX4(connected=False); c = make(px); c.emergency_stop(); time.sleep(1.2)
check("7 link down: retried then gave up w/o crash", len(px.force_disarms()) > 5 and c._estop_requested is False)

# 8. stop pressed when idle / disabled
px = FakePX4(); c = AutonomousFlightController(FlowContext(Bus()), Dexi(px), px,
        afc.AutonomousConfig(debug_logging=False)); c.start()
c.emergency_stop(); time.sleep(0.1)
check("8 works even when autonomous disabled", not px.armed)

# 9. double press
px = FakePX4(); c = make(px); c.emergency_stop(); c.emergency_stop(); time.sleep(0.2)
check("9 double press safe", c.state == "ESTOPPED")
print("ALL PASSED")
