"""Start the Ball Dropper on the Pi:   python run_ball_dropper.py

Connects to rosbridge (same ROS2_WEBSOCKET_URL as the rest of AVR, default
ws://127.0.0.1:9090), then runs until Ctrl+C. Needs `roslibpy` (AVR/backend/requirements.txt).

NOTE: AVR/backend/flows/color_dropper.py also uses the right switch. Don't run it at
the same time as this (i.e. not via backend/main.py), or both will move servos.
"""
import os
import signal
import sys
import threading

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend"))
from rosbridge import RosBridge  # noqa: E402  (AVR/backend/rosbridge.py)

from ball_dropper import BallDropper  # noqa: E402


def main():
    ros = RosBridge()
    ros.start()
    dropper = BallDropper(ros)
    dropper.start()

    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: done.set())
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    done.wait()
    dropper.stop()
    ros.stop()


if __name__ == "__main__":
    main()
