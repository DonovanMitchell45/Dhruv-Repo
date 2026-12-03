"""End-to-end run of the REAL dashboard backend against the virtual DEXI drone.

    py Dexi/sim/test_sim_e2e.py

Starts the simulator (rosbridge + virtual QGC), starts the real `main.build()` stack
(RosBridge -> flows -> Flask dashboard) pointed at it, then drives it only through
the dashboard's HTTP /action endpoint and the virtual QGC, like a user would.
"""
import json
import os
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "backend"))

SIM_PORT, QGC_PORT, UI_PORT = 19090, 19091, 18881
os.environ.update({
    "ROS2_WEBSOCKET_URL": f"ws://127.0.0.1:{SIM_PORT}",
    "DEXI_ENABLE_LIVE_MISSION": "1",
    "DEXI_UI_PORT": str(UI_PORT),
    "DEXI_NO_BROWSER": "1",
})
os.environ["DEXI_LOG_DIR"] = tempfile.mkdtemp(prefix="dexi_actionlog_")
os.environ.pop("DEXI_PI_URL", None)

import dexi_sim  # noqa: E402
import main  # noqa: E402


def post(url, payload=None):
    req = urllib.request.Request(url, data=json.dumps(payload or {}).encode(),
                                 headers={"Content-Type": "application/json"})
    return urllib.request.urlopen(req, timeout=5).read()


def qgc(action, payload=None):
    return json.loads(post(f"http://127.0.0.1:{QGC_PORT}/{action}", payload))


def state():
    return json.loads(urllib.request.urlopen(f"http://127.0.0.1:{QGC_PORT}/state", timeout=5).read())


def click(action, value=None):
    post(f"http://127.0.0.1:{UI_PORT}/action", {"action": action, "value": value})


def wait_for(cond, what, timeout=15.0):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for: {what} (state={state()})")


results = []


def check(name, cond):
    results.append((name, bool(cond)))
    print(("PASS  " if cond else "FAIL  ") + name)
    if not cond:
        raise AssertionError(name)


vehicle, stop_sim = dexi_sim.start_in_thread("127.0.0.1", SIM_PORT, QGC_PORT)
ros, tabs, dash = main.build()
bus = dash.bus
live = tabs[2]
ros.start()
for tab in tabs:
    if getattr(tab, "ENABLED", True):
        tab.start()
threading.Thread(target=lambda: dash.app.run(host="127.0.0.1", port=UI_PORT, threaded=True),
                 daemon=True).start()
wait_for(lambda: ros.connected, "rosbridge connected to simulator")
wait_for(lambda: bus.last.get("live_mission_status") not in (None, "waiting for vehicle status"),
         "telemetry flowing")

try:
    # 1. QGC link lost: movement buttons are refused and the drone does not move
    qgc("gcs_lost", {"value": True})
    wait_for(lambda: bus.last["live_mission_ready"] == "BLOCKED", "gate blocked on GCS loss")
    click("flight", "arm")
    click("flight", "takeoff")
    time.sleep(0.6)
    check("Arm/Takeoff refused while QGC link is lost", not state()["armed"] and state()["z"] == 0.0)
    qgc("gcs_lost", {"value": False})
    wait_for(lambda: bus.last["live_mission_ready"] == "READY", "gate READY")

    # 2. Arm button -> /dexi/flight/command {command: arm}
    click("flight", "arm")
    wait_for(lambda: state()["armed"], "armed by the manager")
    check("Arm button armed the drone through the manager", state()["armed"])

    # 3. Forward on the ground: the manager refuses it, the drone does not move
    click("flight", "forward")
    time.sleep(0.6)
    check("Forward on the ground does not move", state()["x"] == 0.0)

    # 4. Takeoff button -> offboard_takeoff 1.2446 m
    click("flight", "takeoff")
    wait_for(lambda: state()["pending"] is None and state()["z"] < -1.2, "offboard_takeoff")
    check("Takeoff button climbed to 1.2446 m", abs(state()["z"] + 1.2446) < 0.02)

    # 5. Forward button flies 0.5 m north; a click while it runs is refused
    click("flight", "forward")
    click("flight", "forward")          # refused: one step at a time
    wait_for(lambda: state()["pending"] is None and state()["x"] > 0.4, "forward 0.5 m")
    time.sleep(0.3)
    check("Forward moved 0.5 m and the double click was refused", abs(state()["x"] - 0.5) < 0.02)
    click("flight", "forward")
    wait_for(lambda: state()["pending"] is None and state()["x"] > 0.9, "second forward")
    check("second Forward -> 1.0 m", abs(state()["x"] - 1.0) < 0.02)

    # 6. AprilTag scanner: tag 0 sits at x=1.5 (0.5 m ahead) -> yellow
    click("scan_apriltag_enable", True)
    wait_for(lambda: bus.last.get("apriltag_status") == "yellow", "apriltag detected")
    check("AprilTag seen by simulated camera (id 0 -> yellow)", bus.last["apriltag_status"] == "yellow")
    wait_for(lambda: state()["led"] == "yellow" or "yellow" in str(state()["led"]), "LED ring set", 5)
    check("LED ring commanded through DEXI service", True)

    # 7. laser GPIO
    click("laser_on")
    wait_for(lambda: state()["gpio"], "gpio written", 5)
    check("laser_on reached the GPIO service", True in state()["gpio"].values())

    # 5b. Forward 1 s: set_velocity_body 0.3 m/s, then stop_velocity after 1 s
    click("flight_forward_1s")
    time.sleep(2.0)
    x1 = state()["x"]
    time.sleep(0.5)
    check("Forward 1 s moved ~0.3 m and then held still",
          0.2 < x1 - 1.0 < 0.45 and abs(state()["x"] - x1) < 1e-6)
    x0 = state()["x"]

    # 8. Emergency Land in the middle of a move: lands at once, then disarms
    click("flight", "up")
    time.sleep(0.2)
    click("flight_emergency_land")
    wait_for(lambda: not state()["armed"], "emergency land + disarm", 30)
    check("EMERGENCY LAND landed and disarmed", not state()["armed"] and abs(state()["z"]) < 0.01)

    # 9. Mission path: takeoff (arm + offboard_takeoff), forward hops, land + disarm
    done = []
    check("mission takeoff sent", live.takeoff(lambda ok, msg: done.append((ok, msg))) is True)
    wait_for(lambda: done, "mission takeoff", 20)
    check("mission takeoff: armed and at 1.2446 m", done[0][0] and abs(state()["z"] + 1.2446) < 0.02)
    land = []
    live.land(lambda ok, msg: land.append((ok, msg)))
    wait_for(lambda: land, "land confirmed", 30)
    check("mission land: landed and disarmed", land[0][0] and not state()["armed"] and abs(state()["z"]) < 0.01)

    # 10. the action log recorded the clicks, the wire requests and the replies
    log = json.loads(urllib.request.urlopen(
        f"http://127.0.0.1:{UI_PORT}/actionlog?n=500&format=json", timeout=5).read())
    clicks = [e for e in log if e["kind"] == "dashboard_action" and e["action"] == "flight"]
    check("log has every flight click", len(clicks) == 9)
    reqs = [e for e in log if e["kind"] == "ros_service_request"
            and e["service"] == "/dexi/flight/command"]
    check("every flight request went to /dexi/flight/command",
          reqs and all(e["type"] == "dexi_interfaces/srv/FlightCommand" for e in reqs))
    fwd = [e for e in reqs if e["request"].get("command") == "fly_forward"]
    check("log has the fly_forward wire request (value 0.5)", fwd and fwd[0]["request"]["value"] == 0.5)
    pubs = [e for e in log if e["kind"] == "ros_publish"]
    check("emergency land was published on /dexi/offboard_manager",
          any(e["topic"] == "/dexi/offboard_manager" and e["message"]["command"] == "land" for e in pubs))
    check("nothing was published to PX4 /fmu/in/* by the dashboard",
          not any(e["topic"].startswith("/fmu/in/") for e in pubs))
    resp = [e for e in log if e["kind"] == "ros_service_response" and "Target reached" in str(e["response"].get("message"))
            or e["kind"] == "ros_service_response" and "complete" in str(e["response"].get("message"))]
    check("log has the manager's reply with timing", resp and max(e["seconds"] for e in resp) > 0)
    check("log is also on disk (jsonl)", any(f.endswith(".jsonl") for f in os.listdir(os.environ["DEXI_LOG_DIR"])))
    print("\n--- action log as the operator sees it ---")
    print(urllib.request.urlopen(f"http://127.0.0.1:{UI_PORT}/actionlog?n=500", timeout=5).read().decode())

    # 11. rosbridge down -> flight buttons report refusal instead of pretending
    ros._client.close()
    time.sleep(0.5)
    check("call_service reports failure when offline",
          ros.call_service("/dexi/flight/command", "x", {}, None) is False)
finally:
    stop_sim()

print(f"\n{sum(ok for _, ok in results)}/{len(results)} simulator checks passed")
sys.exit(0)
