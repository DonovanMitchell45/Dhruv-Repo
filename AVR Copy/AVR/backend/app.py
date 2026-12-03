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
import servo_guard                     # continuous servo: auto-stop watchdog, stop on exit
from rosbridge import RosBridge
from flows.april_tag import AprilTagScanner
# Controller (RC transmitter) code is commented out: the funnel is driven only
# from this computer's dashboard.
# from flows.color_dropper import ColorDropper, PusherSignal
from flows.container_pusher import ContainerPusher
from flows.flash_led import FlashLed
from flows.led_demo import LedDemo
from flows.servo_control import ServoControl
from flows.dropper2 import ColourSequence, DropperSwitch
# from flows.switch_control import SwitchControl
from flows.telemetry import TelemetryUI
from flows.vision_pipeline import VisionPipeline


class ServoReceipts:
    """Shows, for every /dexi/servo_control call, whether the drone's servo program
    RECEIVED it. Its reply ("Servo position updated successfully") comes from the servo
    program on the Pi itself, so a reply = received and accepted. No reply in
    rosbridge.REPLY_WAIT_S = not confirmed. (A 3-wire hobby servo has no feedback wire, so
    nothing on the drone can report whether the horn physically turned.)"""

    def __init__(self, bus):
        self.bus = bus
        self.sent = self.received = self.missing = 0

    def __call__(self, service, request, outcome, detail, ms):
        if service != "/dexi/servo_control":
            return
        move = f"pin {request.get('pin')} -> {request.get('angle')}°"
        if outcome == "sent":
            self.sent += 1
            return
        if outcome == "ok":
            self.received += 1
            text = f"RECEIVED by the drone: {move} in {ms:.0f} ms"
        elif outcome == "late":
            self.received += 1
            self.missing -= 1
            text = f"RECEIVED LATE by the drone: {move} after {ms:.0f} ms (Wi-Fi slow)"
        elif outcome == "fail":
            self.received += 1
            text = f"REFUSED by the drone: {move} - {detail}"
        else:
            self.missing += 1
            text = (f"NOT RECEIVED: no reply to {move} after {ms / 1000:.0f} s "
                    f"(Wi-Fi / drone frozen?)")
        self.bus.emit("servo_ack", f"{text} · {self.received} of {self.sent} moves confirmed"
                      + (f", {self.missing} with no reply" if self.missing else ""))


def build():
    bus = Bus()
    ros = RosBridge()
    # Every servo command goes through the guard: on a continuous-rotation pin
    # (AVR_SERVO_CONTINUOUS_PINS, default 0) a spin is auto-stopped after
    # AVR_SERVO_MAX_SPIN_S, and a stop the drone didn't confirm is re-sent.
    dexi = servo_guard.GuardedDexi(Dexi(ros), ros,
                                   on_event=lambda text: bus.emit("servo_note", text))

    led_demo = LedDemo(FlowContext(bus), dexi)
    flash = FlashLed(FlowContext(bus), dexi)
    april = AprilTagScanner(FlowContext(bus), ros, flash)
    container = ContainerPusher(FlowContext(bus), dexi, ros)
    telemetry = TelemetryUI(FlowContext(bus), ros)
    vision = VisionPipeline(FlowContext(bus), april)     # finds April tags in the camera pictures
    april.vision = vision
    telemetry.frame_sink = vision.submit
    # dropper = ColorDropper(FlowContext(bus), ros, aux=PusherSignal(container))   # controller switches
    servo = ServoControl(FlowContext(bus), dexi, ros)                 # Dropper 1 (original)
    ros.on_reply = ServoReceipts(bus)        # dashboard: was each servo move RECEIVED by the drone?
    droppers = DropperSwitch(servo, ColourSequence(servo, ros),          # + Dropper 2
                             mode=2 if os.environ.get("AVR_DROPPER") == "2" else 1)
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
        # Dropper 1 (default, Arduino servo): the ORIGINAL code, flows/servo_control.py -
        # Green = servo.drop_one(-1) (60 deg left and back), Blue = servo.drop_one(+1).
        # Dropper 2 (TD-8135MG): colour sequence, flows/dropper2.py.
        "dropper_mode": lambda v: droppers.set_mode(v),
        "drop_green": lambda v: droppers.press("green"),
        "drop_blue": lambda v: droppers.press("blue"),
        "drop_red": lambda v: droppers.press("red"),
        "drop_hold_ms": lambda v: servo.set_drop_hold(v), # how long it stays open (fixed)
        "drop_hold_auto": lambda v: servo.set_drop_auto(),# ...or the fastest it can be (default)
        "drop_deg": lambda v: servo.set_drop_deg(v),      # Move size: 30 or 60 deg
        "servo_flip": lambda v: servo.set_flip(bool(v)),  # servo mounted the other way round
        "tui_capture": lambda v: telemetry.capture(),     # Capture photo (freeze frame)
        "servo_stop": lambda v: servo.release(),          # Stop servo: cut power, unconditionally
        "servo_move": lambda v: servo.move_step(),        # ~30 deg from wherever it is, stop, power off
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
        servo_guard.shutdown_all()     # stop any spinning servo BEFORE the drone link closes
        ros.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    print(f"AVR dashboard: http://{dash.host}:{dash.port}/  (ROS {ros.host}:{ros.port})")
    dash.run()


if __name__ == "__main__":
    main()
