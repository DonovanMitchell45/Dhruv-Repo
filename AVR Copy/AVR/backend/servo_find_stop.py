"""Find the value that makes your continuous servo STAND STILL.

Type an angle and press Enter; it is sent to the servo. Start at 90 and walk it up or down
(88, 89, 91 ...) until the horn is completely still. Type q to quit. Then run with that value:

    set AVR_SERVO_STOP=<value>      (Windows; export AVR_SERVO_STOP=<value> on Linux)

Close the dashboard / main.py first (only one program should drive the servo).
    py servo_find_stop.py [pin]
"""
import os
import sys
import threading

import roslibpy

URL = os.environ.get("ROS2_WEBSOCKET_URL", "ws://192.168.4.1:9090")
PIN = int(sys.argv[1]) if len(sys.argv) > 1 else 0


def main():
    host, port = URL.split("//")[-1].split(":")
    ros = roslibpy.Ros(host=host, port=int(port))
    try:
        ros.run(timeout=5)
    except Exception as exc:
        print(f"NOT CONNECTED: {exc}")
        return 1
    svc = roslibpy.Service(ros, "/dexi/servo_control", "dexi_interfaces/srv/ServoControl")
    print("Type an angle (0-180) + Enter. q = quit.")
    while True:
        text = input("angle> ").strip().lower()
        if text == "q":
            break
        try:
            angle = int(text)
        except ValueError:
            continue
        done = threading.Event()
        svc.call(roslibpy.ServiceRequest({"pin": PIN, "angle": angle}),
                 lambda r: (print(f"  sent {angle}"), done.set()),
                 lambda e: (print(f"  PROBLEM: {e}"), done.set()))
        done.wait(3.0)
    ros.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
