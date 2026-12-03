"""DEXI flow, ported from Node-RED. Entry point.

    python main.py                 # dashboard on http://127.0.0.1:1881/ (opens a browser)
    ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python main.py
    DEXI_PI_URL=http://192.168.4.1:8080 python main.py  # LED/GPIO via pi_agent.py on the Pi
    DEXI_ALL=1 python main.py       # also start optional backup tabs
    DEXI_ENABLE_LIVE_MISSION=1 python main.py  # let the dashboard send flight commands

Ports the tabs of "DEXI FINAL BACKUP DECEMBER 5.json". Enabled: April Tag/YOLO
Scanner, Flash LED Controller, Telemetry UI, Laser. Optional backup flows start
only with DEXI_ALL=1.

Flight: every flight command goes through flows/dexi_flight.py to DroneBlocks'
offboard manager on the drone (/dexi/flight/command). This program never
publishes PX4 /fmu/in/* topics itself.
"""
import os
import signal
import threading
import webbrowser

from context import Bus, FlowContext
from dashboard import Dashboard
from dexi import Dexi
from rosbridge import RosBridge
from flows.april_tag_yolo_scanner import AprilTagYoloScanner, apriltag_detections
from flows.apriltag_autonomous_mission import AprilTagAutonomousMission, \
    DryRunFlightController, MissionConfig
from flows.dexi_flight import DexiFlight, FlightConfig
from flows.avr_mission1 import AvrMission1
from flows.flash_led_controller import FlashLedController
from flows.laser import Laser
from flows.laser_demo import LaserDemo
from flows.px4_telemetry import PX4Telemetry
from flows.telemetry_ui import TelemetryUI


def build():
    bus = Bus()
    ros = RosBridge()
    dexi = Dexi(ros)

    flash = FlashLedController(FlowContext(bus), dexi)
    scanner = AprilTagYoloScanner(FlowContext(bus), ros, flash)
    # Latch the AprilTag colour: keep the last scanned colour until a different
    # tag is scanned, then switch to the new colour immediately.  "No tag" and
    # "multiple tags" (both black) no longer turn the LED off.
    _orig_apriltag = scanner._on_apriltag

    def _latched_apriltag(payload):
        _status, color = apriltag_detections(payload)
        if color == "black":
            scanner.ctx.bus.emit("apriltag_status", _status)
            return
        _orig_apriltag(payload)

    scanner._on_apriltag = _latched_apriltag
    live_enabled = os.environ.get("DEXI_ENABLE_LIVE_MISSION") == "1"
    # The ONLY flight path: DroneBlocks' offboard manager (/dexi/flight/command).
    live_flight = DexiFlight(FlowContext(bus), dexi, ros,
                             FlightConfig(enabled=live_enabled))
    flight = live_flight if live_enabled else DryRunFlightController()
    mission = AprilTagAutonomousMission(
        FlowContext(bus), ros, flight,
        MissionConfig(dry_run=not live_enabled))
    telemetry = TelemetryUI(FlowContext(bus), ros)
    laser = Laser(FlowContext(bus), dexi)
    laser_demo = LaserDemo(FlowContext(bus), dexi)
    px4_tel = PX4Telemetry(FlowContext(bus), ros)
    avr = AvrMission1(FlowContext(bus), dexi, ros)

    tabs = [flash, scanner, live_flight, mission, telemetry, laser, laser_demo,
            px4_tel, avr]

    handlers = {
        # April Tag / YOLO Scanner
        "scan_apriltag_enable": lambda v: scanner.set_apriltag_enabled(bool(v)),
        "scan_yolo_enable": lambda v: scanner.set_yolo_enabled(bool(v)),
        "scan_threshold": lambda v: scanner.set_threshold(int(v)),
        # AprilTag checkpoint mission -- explicit actions; no automatic start.
        "mission_start": lambda v: mission.start_mission(),
        "mission_abort": lambda v: mission.abort_mission(),
        "mission_reset": lambda v: mission.reset_mission(),
        # DEXI flight buttons -> DroneBlocks offboard manager (flows/dexi_flight.py).
        # value = arm, takeoff, forward, backward, left, right, up, down,
        #         yaw_left, yaw_right, land, disarm
        "flight": lambda v: live_flight.manual(str(v)),
        "flight_forward_1s": lambda v: live_flight.forward_for(1.0),
        "flight_emergency_land": lambda v: live_flight.emergency_land(),
        # Flash LED Controller
        "flash_red": lambda v: flash.set_color_toggle("manual_red_state", "red", bool(v)),
        "flash_green": lambda v: flash.set_color_toggle("manual_green_state", "green", bool(v)),
        "flash_blue": lambda v: flash.set_color_toggle("manual_blue_state", "blue", bool(v)),
        "flash_magenta": lambda v: flash.set_color_toggle("manual_aura_state", "magenta", bool(v)),
        "flash_period": lambda v: flash.set_period(int(v)),
        "flash_master_off": lambda v: flash.master_off(),
        "flash_restart": lambda v: flash.restart(),
        # Laser
        "laser_toggle": lambda v: laser.set_toggle(bool(v)),
        "laser_on": lambda v: laser.laser_on(),
        "laser_off": lambda v: laser.laser_off(),
        "laser_fire": lambda v: laser.fire_repeatedly(),
        # Telemetry UI
        "tui_capture": lambda v: telemetry.capture(),
    }

    dash = Dashboard(bus, handlers,
                     host=os.environ.get("DEXI_UI_HOST", "127.0.0.1"),
                     port=int(os.environ.get("DEXI_UI_PORT", "1881")))
    return ros, tabs, dash


def main():
    ros, tabs, dash = build()
    run_all = os.environ.get("DEXI_ALL") == "1"
    ros.start()
    if os.environ.get("DEXI_ENABLE_LIVE_MISSION") == "1":
        print("[main] LIVE flight: commands go to DroneBlocks' /dexi/flight/command once the health gate is READY.")
    else:
        print("[main] Flight is DRY-RUN. Set DEXI_ENABLE_LIVE_MISSION=1 only after the bench test.")
    for tab in tabs:
        if getattr(tab, "ENABLED", True) or run_all:
            tab.start()
        else:
            print(f"[main] {tab.name}: widgets only (DEXI_ALL=1 to run it)")

    def shutdown(*_):
        for tab in tabs:
            if hasattr(tab, "stop"):
                tab.stop()
        ros.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    open_host = "127.0.0.1" if dash.host in ("0.0.0.0", "") else dash.host
    url = f"http://{open_host}:{dash.port}/"
    print(f"DEXI dashboard: {url}  (ROS {ros.host}:{ros.port})")
    if os.environ.get("DEXI_NO_BROWSER") != "1":
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()
    dash.run()


if __name__ == "__main__":
    main()
