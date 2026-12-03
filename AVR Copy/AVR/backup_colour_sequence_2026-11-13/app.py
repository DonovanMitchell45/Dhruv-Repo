"""AVR flow, ported from Node-RED. THE PROGRAM (start_dashboard.bat runs this file).

    py app.py                   # dashboard on http://127.0.0.1:1880/
    ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 py app.py
    AVR_LOCAL_HW=1 py app.py    # drive Pi servos/LEDs directly, not via DEXI ROS

(main.py next to this file only forwards to it, so "py main.py" still works; it is safe to delete.)

Ports the 5 enabled tabs of flows.json: LED Demo, April Tag Scanner,
Flash LED New, Container Pusher Motors, Telemetry UI.
"""
import os
import signal

import runlog

# Started without the BAT (e.g. "py main.py")? Then look for the drone on its own hotspot, not on this laptop.
if __name__ == "__main__" and not os.environ.get("ROS2_WEBSOCKET_URL"):
    os.environ["ROS2_WEBSOCKET_URL"] = "ws://192.168.4.1:9090"

# start the run log before the other imports, so even a startup crash
# (e.g. a missing package) ends up in backend/logs/
LOG_PATH = runlog.setup() if __name__ == "__main__" else None

from context import Bus, FlowContext
from dashboard import Dashboard
from dexi import Dexi
from rosbridge import RosBridge
from flows.april_tag import AprilTagScanner
# Controller (RC transmitter) code is commented out: the funnel is driven only
# from this computer's dashboard.
# from flows.color_dropper import ColorDropper, PusherSignal
from flows.container_pusher import ContainerPusher
from flows.flash_led import FlashLed
from flows.led_demo import LedDemo
from flows.servo_control import ServoControl
# from flows.switch_control import SwitchControl
from flows.telemetry import TelemetryUI
from flows.vision_pipeline import VisionPipeline


def build():
    bus = Bus()
    ros = RosBridge()
    dexi = Dexi(ros)

    led_demo = LedDemo(FlowContext(bus), dexi)
    flash = FlashLed(FlowContext(bus), dexi)
    april = AprilTagScanner(FlowContext(bus), ros, flash)
    container = ContainerPusher(FlowContext(bus), dexi, ros)
    telemetry = TelemetryUI(FlowContext(bus), ros)
    vision = VisionPipeline(FlowContext(bus), april)     # finds April tags in the camera pictures
    april.vision = vision
    telemetry.frame_sink = vision.submit
    # dropper = ColorDropper(FlowContext(bus), ros, aux=PusherSignal(container))   # controller switches
    servo = ServoControl(FlowContext(bus), dexi, ros)
    # switch = SwitchControl(FlowContext(bus), ros, servo)   # SWC on the controller turns the servo
    tabs = [led_demo, flash, april, container, telemetry, vision, servo]   # (dropper, switch: controller, off)

    handlers = {
        "led_demo_purple": lambda v: led_demo.action("led_demo_purple"),
        "led_demo_teal": lambda v: led_demo.action("led_demo_teal"),
        "led_demo_off": lambda v: led_demo.action("led_demo_off"),
        "flash_red": lambda v: flash.set_color_toggle("red", v),
        "flash_green": lambda v: flash.set_color_toggle("green", v),
        "flash_blue": lambda v: flash.set_color_toggle("blue", v),
        "flash_magenta": lambda v: flash.set_color_toggle("magenta", v),
        "flash_master_off": lambda v: flash.master_off(),
        "flash_period": lambda v: flash.set_period(int(v)),
        "apriltag_enable": lambda v: april.set_enabled(bool(v)),
        "servo_extend": lambda v: container.set_extended(True),
        "servo_retract": lambda v: container.set_extended(False),
        # Colour sequence: the first press (Green or Blue) turns 30 deg that way and
        # locks the direction; after that each colour is 60 deg further the same way
        # (green, red, blue... or blue, red, green...). The funnel stays where it lands.
        "drop_green": lambda v: servo.pick_color("green"),
        "drop_blue": lambda v: servo.pick_color("blue"),
        "drop_red": lambda v: servo.pick_color("red"),
        "drop_hold_ms": lambda v: servo.set_drop_hold(v), # how long it stays open (fixed)
        "drop_hold_auto": lambda v: servo.set_drop_auto(),# ...or the fastest it can be (default)
        "drop_deg": lambda v: servo.set_drop_deg(v),      # Move size: 30 or 60 deg
        "servo_flip": lambda v: servo.set_flip(bool(v)),  # servo mounted the other way round
    }

    dash = Dashboard(bus, handlers,
                     host=os.environ.get("AVR_UI_HOST", "127.0.0.1"),
                     port=int(os.environ.get("AVR_UI_PORT", "1880")))
    runlog.watch_bus(bus)
    return ros, tabs, dash


def main():
    print(f"[run] ===== AVR backend starting, log: {LOG_PATH} =====")
    ros, tabs, dash = build()
    print(f"[run] dashboard  : http://{dash.host}:{dash.port}/")
    print(f"[run] drone      : ws://{ros.host}:{ros.port}"
          + ("" if os.environ.get("ROS2_WEBSOCKET_URL") else "  (default - ROS2_WEBSOCKET_URL not set)"))
    print(f"[run] hardware   : " + ("Pi pins directly (AVR_LOCAL_HW=1)" if os.environ.get("AVR_LOCAL_HW") == "1"
                                    else "through the drone's DEXI software"))
    print(f"[run] flows      : " + ", ".join(getattr(t, "name", type(t).__name__) for t in tabs))
    ros.start()
    for tab in tabs:
        tab.start()

    def shutdown(*_):
        print("[run] ===== AVR backend stopping =====")
        for tab in tabs:
            if hasattr(tab, "stop"):
                tab.stop()
        ros.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    print(f"AVR dashboard: http://{dash.host}:{dash.port}/  (ROS {ros.host}:{ros.port})")
    dash.run()


if __name__ == "__main__":
    main()
