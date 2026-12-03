"""Slow servo test: is it the servo/wiring, or the dashboard code?

Sends /dexi/servo_control to PIN 0 (the same call the dashboard's Green/Blue buttons
send), one angle every HOLD_S seconds, and prints the drone's answer to each:

    90 -> 30 -> 150 -> 90 (2 s each - plenty of time for any servo to get there)

    py servo_test.py                  # drone at ws://192.168.4.1:9090
    py servo_test.py 1                # same, on pin 1
    set ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090 & py servo_test.py   (simulator)

Close the dashboard first (only one program should drive the servo).
If every line says "drone answered OK" but the servo doesn't move, the code and Wi-Fi are
fine - the problem is power / wiring / which servo header it's plugged into.
"""
import os
import sys
import threading
import time

import roslibpy

URL = os.environ.get("ROS2_WEBSOCKET_URL", "ws://192.168.4.1:9090")
PIN = int(sys.argv[1]) if len(sys.argv) > 1 else 0
ANGLES = (90, 30, 150, 90)
HOLD_S = 2.0


def rosapi(ros, name, srv_type, args):
    """One rosapi call; None if the drone doesn't offer it."""
    done, out = threading.Event(), {}
    roslibpy.Service(ros, name, srv_type).call(
        roslibpy.ServiceRequest(args), lambda r: (out.update(dict(r)), done.set()),
        lambda e: done.set())
    done.wait(3.0)
    return out or None


def check_drone(ros):
    """Is the servo program running on the drone, and which program answers?"""
    services = (rosapi(ros, "/rosapi/services", "rosapi/Services", {}) or {}).get("services")
    if services is None:
        print("(the drone didn't list its services - skipping that check)")
        return
    servo_svcs = [s for s in services if "servo" in s.lower()]
    print(f"servo services on the drone: {servo_svcs or 'NONE'}")
    if "/dexi/servo_control" not in services:
        print("PROBLEM: /dexi/servo_control is not running on the drone - the servo program "
              "isn't started, so no move can reach the servo")
    node = rosapi(ros, "/rosapi/service_node", "rosapi/ServiceNode",
                  {"service": "/dexi/servo_control"})
    if node and node.get("node"):
        print(f"/dexi/servo_control is answered by the drone program: {node['node']}")


def watch_servo_topics(ros):
    """Subscribe to any servo/PWM topic the drone publishes, to see the position it reports."""
    topics = (rosapi(ros, "/rosapi/topics", "rosapi/Topics", {}) or {})
    found = {}
    for name, mtype in zip(topics.get("topics", []), topics.get("types", [])):
        if any(k in name.lower() for k in ("servo", "pwm", "actuator")):
            msgs = found[name] = []
            roslibpy.Topic(ros, name, mtype).subscribe(lambda m, msgs=msgs: msgs.append(m))
    print(f"servo read-back topics: {list(found) or 'none (the drone publishes no servo position)'}\n")
    return found


def main():
    host, port = URL.split("//")[-1].split(":")
    ros = roslibpy.Ros(host=host, port=int(port))
    print(f"connecting to {URL} ...")
    try:
        ros.run(timeout=5)
    except Exception as exc:
        print(f"NOT CONNECTED: {exc}  (is the laptop on the drone's Wi-Fi?)")
        return 1
    check_drone(ros)
    readback = watch_servo_topics(ros)
    svc = roslibpy.Service(ros, "/dexi/servo_control", "dexi_interfaces/srv/ServoControl")
    bad = 0
    for angle in ANGLES:
        done, reply = threading.Event(), {}
        t0 = time.monotonic()
        svc.call(roslibpy.ServiceRequest({"pin": PIN, "angle": angle}),
                 lambda r: (reply.update(ok=dict(r)), done.set()),
                 lambda e: (reply.update(err=str(e)), done.set()))
        done.wait(3.0)
        ms = (time.monotonic() - t0) * 1000
        if "ok" in reply and reply["ok"].get("success", True) is not False:
            print(f"pin {PIN} -> {angle:3d} deg: drone answered OK in {ms:.0f} ms "
                  f"({reply['ok'].get('message', '')}) - watch the servo")
        else:
            bad += 1
            print(f"pin {PIN} -> {angle:3d} deg: PROBLEM - "
                  + (reply.get("err") or (reply.get("ok") or {}).get("message") or "no answer in 3 s"))
        time.sleep(HOLD_S)
        for topic, msgs in readback.items():
            print(f"      read-back {topic}: {msgs[-1] if msgs else '(nothing published)'}")
    ros.close()
    print("\n" + ("Drone accepted every move. Servo didn't move? -> power / wiring / header, "
                  "not the code." if not bad else f"{bad} move(s) not accepted - see above."))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
