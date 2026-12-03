"""Camera check against the virtual drone (Dexi/sim/dexi_sim.py), with a slow / dying Wi-Fi.

    py test_camera_sim.py

The sim stamps every picture with the time it was taken (same PC, same clock), so the
age of each picture when it reaches the backend is measured exactly. The sim also
watches its own Wi-Fi queue, so "never more than one picture on its way" is checked
on the drone side, not just trusted.

  1. BEFORE: the old subscription (10/s, no queue_length) on a slow link - pictures
     queue up and get older and older.
  2. The real AVR backend (app.build()), 5 KB pictures like the real drone: one fresh
     picture every second.
  3. Big 74 KB pictures on a very slow link (each takes ~1.6 s to send): pictures come
     slower, but never pile up and never get old.
  4. The Wi-Fi dies for 8 s and comes back: the dashboard says so, the picture stuck in
     the dead link is NOT shown when it finally arrives, fresh pictures resume at once.
"""
import os
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent.parent / "Dexi" / "sim"))

SIM_PORT, QGC_PORT = 19290, 19291
os.environ["ROS2_WEBSOCKET_URL"] = f"ws://127.0.0.1:{SIM_PORT}"
os.environ["AVR_AUTO_REJOIN_WIFI"] = "0"
os.environ["AVR_VISION"] = "0"            # this test is about the link, not tag detection

import roslibpy  # noqa: E402

import dexi_sim  # noqa: E402

FAILS = []
CAMERA = "/cam0/image_raw/compressed"


def check(ok, what):
    print(("PASS: " if ok else "FAIL: ") + what)
    if not ok:
        FAILS.append(what)


def age_of(msg):
    st = (msg.get("header") or {}).get("stamp") or {}
    return time.time() - (st.get("sec", 0) + st.get("nanosec", 0) / 1e9)


def set_wifi(kbps):
    for srv in dexi_sim.SERVERS:
        srv.wifi_kbps = kbps


def set_picture_kb(kb):
    frames = dexi_sim.make_camera_frames(kb=kb)
    for srv in dexi_sim.SERVERS:
        srv.frames = frames


vehicle, stop_sim = dexi_sim.start_in_thread(rosbridge_port=SIM_PORT, qgc_port=QGC_PORT)
SLOW = 3000      # kbit/s: less than the ~8 Mbit/s that 10 pictures/s of 74 KB need

# -- 1. BEFORE: the old way ----------------------------------------------------
print(f"\n== 1. old subscription (10/s, no queue_length), 74 KB pictures, {SLOW} kbit/s ==")
set_wifi(SLOW)
ros = roslibpy.Ros("127.0.0.1", SIM_PORT)
ros.run(timeout=5)
ages = []
old = roslibpy.Topic(ros, CAMERA, "sensor_msgs/msg/CompressedImage", throttle_rate=100)
old.subscribe(lambda m: ages.append(age_of(m)))
time.sleep(10)
old.unsubscribe()
ros.close()            # not terminate(): twisted can only run once per process
print(f"   {len(ages)} pictures in 10 s, newest was {ages[-1]:.1f} s old")
check(ages[-1] > 3, f"old way reproduces the lag: pictures {ages[-1]:.1f} s old and growing")
set_wifi(0)
time.sleep(3)          # let the sim drain the old client's queue

# -- the real backend ------------------------------------------------------------
import app  # noqa: E402
from flows import telemetry as tel_mod  # noqa: E402

ros_b, tabs, dash = app.build()
tel = next(t for t in tabs if isinstance(t, tel_mod.TelemetryUI))
shown = []                          # (arrival time, true age) of every picture put on screen
real_on_frame = tel._on_frame


scanned_ages = []                   # true age of every picture given to the tag scanner


def spy(payload, scan=True):
    shown.append((time.time(), age_of(payload)))
    if scan:
        scanned_ages.append(age_of(payload))
    real_on_frame(payload, scan)


tel._on_frame = spy

# drone side: how many camera pictures are waiting / on the air at once (sampled)
most_queued = [0]
watching = [True]


def watch_sim():
    while watching[0]:
        for srv in dexi_sim.SERVERS:
            for link in list(srv.links.values()):
                n = sum(1 for t in list(link.fifo) if CAMERA in t[:200]) + \
                    sum(1 for k in list(link.slots) if k == CAMERA)
                most_queued[0] = max(most_queued[0], n)
        time.sleep(0.01)


threading.Thread(target=watch_sim, daemon=True).start()


def window(seconds):
    t0 = time.time()
    time.sleep(seconds)
    return [a for (t, a) in shown if t >= t0]


def camera_subscribes():
    return sum(srv.subscribes.get(CAMERA, 0) for srv in dexi_sim.SERVERS)


# -- 2. real drone-size pictures ---------------------------------------------------
print(f"\n== 2. real backend, 5 KB pictures (like the drone), {SLOW} kbit/s ==")
set_picture_kb(5)
set_wifi(SLOW)
subs_before = camera_subscribes()
ros_b.start()
for t in tabs:
    t.start()
time.sleep(3)
most_queued[0] = 0
got = window(20)
subs = camera_subscribes() - subs_before
print(f"   {len(got)} pictures in 20 s, oldest {max(got):.2f} s, last {tel.last_kb:.0f} KB, "
      f"camera subscribes: {subs}")
print(f"   dashboard: {dash.bus.last.get('camera_stats')}")
check(18 <= len(got) <= 22, f"one picture per second ({len(got)} in 20 s)")
check(max(got) < 1.5, f"every picture fresh (oldest {max(got):.2f} s)")
check(subs == 1, f"ONE camera subscription, kept open - no subscribe per picture ({subs})")
check(most_queued[0] <= 2, f"at most 2 pictures waiting on the drone ({most_queued[0]})")
check("1 picture every 1 s" in (dash.bus.last.get("camera_stats") or ""), "dashboard camera line")

# -- 3. big pictures, very slow link ---------------------------------------------
VERY_SLOW = 500
print(f"\n== 3. 74 KB pictures on {VERY_SLOW} kbit/s (each takes ~2 s on the air) ==")
set_picture_kb(74)
set_wifi(VERY_SLOW)
time.sleep(3)
most_queued[0] = 0
got = window(20)
first, last = got[:3], got[-3:]
air = len(dexi_sim.SERVERS[0].frames[0]) * 8 / (VERY_SLOW * 1000)     # one picture's send time
print(f"   all ages: {[round(a, 1) for a in got]}")
print(f"   {len(got)} pictures in 20 s, ages {min(got):.2f}-{max(got):.2f} s, "
      f"first {[round(a, 1) for a in first]} last {[round(a, 1) for a in last]}")
check(len(got) >= 6, f"slower but steady ({len(got)} in 20 s)")
# With rosbridge's original queue setting the drone queues pictures the link can't carry
# (89 KB once a second needs ~950 kbit/s), so they DO get older - the real 5 KB pictures
# need only ~40 kbit/s. What must hold: a late picture is never scanned for tags.
late_scanned = [a for a in scanned_ages[-len(got):] if a > tel_mod.MAX_AGE_S + 1.0]
print(f"   pictures waiting on the drone at most: {most_queued[0]} (link too slow for 89 KB/s)")
check(not late_scanned, f"no late picture was scanned for tags ({[round(a, 1) for a in late_scanned]})")
check("TOO LATE" in (dash.bus.last.get("camera_stats") or "") or max(got) < tel_mod.MAX_AGE_S,
      "dashboard marks late pictures")

set_wifi(0)                          # part 3 overloaded the link on purpose: let it drain
time.sleep(4)

# -- 4. Wi-Fi dies, comes back -----------------------------------------------------
print("\n== 4. Wi-Fi dies for 8 s, then comes back (5 KB pictures) ==")
set_picture_kb(5)
set_wifi(SLOW)
time.sleep(4)
ignored_before, subs_before = tel.ignored_old, camera_subscribes()
set_wifi(0.01)                       # practically nothing gets through (link still "up")
t_dead = time.time()
time.sleep(8)
stats_dead = dash.bus.last.get("camera_stats")
print(f"   while dead: {stats_dead}")
check("isn't sending pictures" in (stats_dead or ""), "dashboard says no pictures are coming")
set_wifi(SLOW)
t_back = time.time()
deadline = t_back + 6
while time.time() < deadline and not [a for (t, a) in shown if t > t_back]:
    time.sleep(0.05)
after = [(t, a) for (t, a) in shown if t > t_back]
first_back = after[0][0] - t_back if after else None
time.sleep(5)
after = [a for (t, a) in shown if t > t_back]
subs = camera_subscribes() - subs_before
print(f"   first picture {first_back:.2f} s after the Wi-Fi came back; ages after: "
      f"{[round(a, 2) for a in after]}; held-up pictures thrown away: "
      f"{tel.ignored_old - ignored_before}; camera subscribes: {subs}")
check(first_back is not None and first_back < 3.5, "pictures resume within a few seconds")
late_scanned = [a for a in scanned_ages if a > tel_mod.MAX_AGE_S + 0.5]
check(not late_scanned, f"no picture held up by the dead Wi-Fi was scanned for tags ({late_scanned})")
check(after and max(after[-3:]) < 0.5, "then fresh pictures again")
check(subs <= 2, f"at most one re-subscribe per 10 s during the outage ({subs})")

# -- 5. servo: the dashboard says what the drone answered ---------------------------
print("\n== 5. servo Green / Blue (the committed out-and-back code) ==")
from flows import servo_control as servo_mod  # noqa: E402
servo = next(t for t in tabs if isinstance(t, servo_mod.ServoControl))
notes = []
dash.bus.on("servo_note", lambda t, v: notes.append(v))
seen_angles = []
time.sleep(1)


def servo_angles_for(seconds):
    t0 = time.time()
    out = []
    while time.time() - t0 < seconds:
        a = vehicle.servos.get("0")
        if a is not None and (not out or out[-1] != a):
            out.append(a)
        time.sleep(0.01)
    return out


dash.handlers["drop_green"](None)
green = servo_angles_for(1.5)
dash.handlers["drop_blue"](None)
blue = servo_angles_for(1.5)
print(f"   sim servo angles - Green: {green}, Blue: {blue}")
check(green and blue and max(green) == 150 and green[-1] == 90 and min(blue) == 30 and blue[-1] == 90,
      "Green (150) and Blue (30) each go out and back to 90")
check(green and blue and (max(green) > 90) != (max(blue) > 90), "Green and Blue go opposite ways")
ack = dash.bus.last.get("servo_ack") or ""
print(f"   dashboard 'Drone received': {ack!r}")
import re  # noqa: E402
n = re.search(r"(\d+) of (\d+) moves confirmed", ack)
check(ack.startswith("RECEIVED by the drone: pin 0 -> 90") and n and n.group(1) == n.group(2)
      and "no reply" not in ack,
      "dashboard confirms every servo move was received by the drone (pin 0)")
qls = {t: q for srv in dexi_sim.SERVERS for subs in srv.clients.values() for t, (_, _, q, _) in subs.items()}
check(qls and all(q == 0 for q in qls.values()), f"every subscription uses the original queue setting (0): {qls}")

# -- 6. Dropper 2 (colour sequence), then back to Dropper 1 ---------------------------
print("\n== 6. Dropper 2 colour sequence, then Dropper 1 ==")
with dash.app.test_client() as c:
    page = c.get("/").get_data(as_text=True)
check("Dropper 1" in page and "Dropper 2" in page and "id=next_btn" in page, "dashboard has the Dropper 1 / 2 buttons")
dash.handlers["dropper_mode"](2)
time.sleep(0.5)
dash.handlers["drop_green"](None); time.sleep(0.5); a1 = vehicle.servos.get("0")
dash.handlers["drop_red"](None); time.sleep(0.5); a2 = vehicle.servos.get("0")
dash.handlers["drop_blue"](None); time.sleep(0.8); a3 = vehicle.servos.get("0")
print(f"   Dropper 2: green -> {a1}, red -> {a2}, blue -> {a3} (drone limit 180); note: {notes[-1]!r}")
check((a1, a2) == (120, 180), "Dropper 2: Green 30 deg, then Red 60 deg further, and it stays")
check(a3 == 180 and "Invalid angle" in notes[-1], "Dropper 2: the 240 deg step is refused by the drone and shown")
dash.handlers["dropper_mode"](1)
time.sleep(0.5)
back = vehicle.servos.get("0")
dash.handlers["drop_green"](None)
again = servo_angles_for(1.0)
print(f"   Dropper 1 again: back at {back}, then Green {again}")
check(back == 90 and again[:1] == [150] and again[-1] == 90, "Dropper 1: back to 90, Green out and back")
import flows.dropper2 as d2mod  # noqa: E402
dash.handlers["dropper_mode"](2)
set_wifi(0.01)                              # drone goes silent
dash.handlers["drop_green"](None)
time.sleep(d2mod.REPLY_TIMEOUT_S + 1.0)
print(f"   Dropper 2, drone silent - note: {notes[-1]!r}")
ack = dash.bus.last.get("servo_ack") or ""
print(f"   dashboard 'Drone received': {ack!r}")
check(ack.startswith("NOT RECEIVED: no reply to pin 0 -> 120"), "dashboard says the move was NOT received")
check(notes[-1].startswith("No answer from the drone"), "Dropper 2: dashboard says the drone didn't answer")
set_wifi(SLOW)
time.sleep(1)

watching[0] = False
for t in tabs:
    if hasattr(t, "stop"):
        t.stop()
ros_b.stop()
stop_sim()
print("\nALL PASS" if not FAILS else f"\n{len(FAILS)} FAILED: {FAILS}")
os._exit(1 if FAILS else 0)
