"""Which kind of servo is this: POSITIONAL (angle) or CONTINUOUS (speed)?

The servo has no feedback wire, so no program can read its type from the signal. This
sends 4 test commands (the same /dexi/servo_control call the dashboard uses), asks you
what the horn did after each one, and prints a verdict from your answers.

    py servo_identify.py              # drone at ws://192.168.4.1:9090, pin 0
    py servo_identify.py 1            # pin 1
    set ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090 & py servo_identify.py   (simulator)

Close the dashboard / main.py first (only one program should drive the servo).
Mark the horn with tape or a pen so you can see whether it turns and where it stops.
"""
import os
import sys
import threading
import time

import roslibpy

URL = os.environ.get("ROS2_WEBSOCKET_URL", "ws://192.168.4.1:9090")
PIN = int(sys.argv[1]) if len(sys.argv) > 1 else 0
SETTLE_S = 4.0

# (angle, what a POSITIONAL servo does, what a CONTINUOUS servo does)
STEPS = (
    (90, "turns to the middle and holds",              "stands still (90 = stop, maybe a slow creep)"),
    (30, "turns to one side, STOPS and holds there",   "spins one way and KEEPS spinning"),
    (150, "turns to the other side, STOPS and holds",  "spins the other way and KEEPS spinning"),
    (90, "returns to the middle and holds",            "stops spinning"),
)


def send(svc, angle):
    done, reply = threading.Event(), {}
    svc.call(roslibpy.ServiceRequest({"pin": PIN, "angle": angle}),
             lambda r: (reply.update(ok=dict(r)), done.set()),
             lambda e: (reply.update(err=str(e)), done.set()))
    done.wait(3.0)
    if "ok" in reply and reply["ok"].get("success", True) is not False:
        print(f"  drone accepted {angle} deg")
        return True
    print(f"  PROBLEM: {reply.get('err') or (reply.get('ok') or {}).get('message') or 'no answer in 3 s'}")
    return False


def ask(question):
    while True:
        a = input(f"  {question} [y/n]: ").strip().lower()
        if a in ("y", "n"):
            return a == "y"


def main():
    host, port = URL.split("//")[-1].split(":")
    ros = roslibpy.Ros(host=host, port=int(port))
    print(f"connecting to {URL} ...")
    try:
        ros.run(timeout=5)
    except Exception as exc:
        print(f"NOT CONNECTED: {exc}")
        return 1
    svc = roslibpy.Service(ros, "/dexi/servo_control", "dexi_interfaces/srv/ServoControl")

    keeps_spinning = 0      # answers that say "still moving after SETTLE_S"
    holds_position = 0      # answers that say "moved and stopped"
    for n, (angle, positional, continuous) in enumerate(STEPS, 1):
        print(f"\nTest {n}/{len(STEPS)}: sending {angle} deg")
        print(f"  positional servo: {positional}")
        print(f"  continuous servo: {continuous}")
        if not send(svc, angle):
            ros.close()
            return 1
        time.sleep(SETTLE_S)
        if angle == 90:
            if ask("Is the horn completely STILL now?"):
                holds_position += 1
            else:
                keeps_spinning += 1
        else:
            if ask("Is the horn still turning (not stopped yet)?"):
                keeps_spinning += 1
            else:
                holds_position += 1
    ros.close()

    print("\n" + "=" * 60)
    if keeps_spinning >= 3:
        print("VERDICT: CONTINUOUS-ROTATION servo.")
        print("  The angle is a SPEED + DIRECTION, not a position: 90 = stop, below 90 = one")
        print("  way, above 90 = the other, further from 90 = faster. It can't go 'to 90 deg'")
        print("  or 'move 30 deg' - turn it for a measured TIME, then send 90 to stop.")
        print("  If it creeps at 90, the centre is slightly off: try 88-92 until it stops.")
    elif holds_position >= 3:
        print("VERDICT: POSITIONAL servo - angles work as positions; 'move 30 deg' is fine.")
    else:
        print("VERDICT: unclear - mixed answers. Repeat with the horn marked, and check the")
        print("  servo's power supply (a weak supply can make a positional servo jitter).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
