"""Self-checks for the ported logic. Run: python test_dexi.py  (no framework)."""
import time

import dexi as dexi_mod
from context import Bus, FlowContext
from dexi import Dexi, flight_command, led_ring_color, offboard_nav_command, write_gpio
from flows.april_tag_yolo_scanner import apriltag_detections, yolo_detections, \
    AprilTagYoloScanner
from flows.avr_mission1 import AvrMission1
from flows.flash_led_controller import FlashLedController
from flows.laser import Laser
from flows.telemetry_ui import convert_to_timestamp, round_voltage


class FakeDexi:
    def __init__(self):
        self.calls = []

    def led_color(self, c):
        self.calls.append(("led", c))

    def gpio(self, pin, state, board="dexi5"):
        self.calls.append(("gpio", pin, state))



class FakeRos:
    def __init__(self):
        self.subs = {}
        self.published = []

    def subscribe(self, name, cb, message_type="", throttle_rate=0):
        self.subs[name] = cb

    def publish(self, name, mtype, msg):
        self.published.append((name, msg))

    def call_dexi(self, payload, cb=None):
        pass


def ctx():
    return FlowContext(Bus())


# -- dexi request builders --------------------------------------------------
assert led_ring_color("magenta")["serviceRequest"] == {"color": "magenta"}
assert write_gpio("21", "true")["serviceRequest"] == {"pin": 21, "state": True, "board": "dexi5"}
# DroneBlocks FlightCommand.srv fields, exactly
assert flight_command("offboard_takeoff", 1.5)["serviceName"] == "/dexi/flight/command"
assert flight_command("offboard_takeoff", 1.5)["serviceType"] == "dexi_interfaces/srv/FlightCommand"
assert flight_command("fly_forward", 2, timeout=10)["serviceRequest"] == {
    "command": "fly_forward", "value": 2.0, "north": 0.0, "east": 0.0, "down": 0.0,
    "yaw": 0.0, "timeout": 10.0}
try:
    flight_command("fly_back", 1)     # not a DroneBlocks name (it's fly_backward)
    raise AssertionError("unknown command was accepted")
except ValueError:
    pass
# OffboardNavCommand.msg fields, exactly
assert offboard_nav_command("land") == {"command": "land", "distance_or_degrees": 0.0,
                                        "north": 0.0, "east": 0.0, "down": 0.0, "yaw": 0.0}

# -- Dexi routing: DEXI_PI_URL sends LED/GPIO to the Pi agent, not rosbridge --
sent = []
dexi_mod._post = lambda base, payload: sent.append((base, payload))
d = Dexi(FakeRos())
d.pi_url = "http://192.168.4.1:8080"
d.led_color("red")
d.gpio("21", True)
assert sent == [("http://192.168.4.1:8080", {"cmd": "led", "color": "red"}),
                ("http://192.168.4.1:8080", {"cmd": "gpio", "pin": 21, "state": True})], sent

# -- april tag "get detections" -------------------------------------------
assert apriltag_detections({"detections": []}) == ("no april tags detected", "black")
assert apriltag_detections({"detections": [{"id": 0}]}) == ("yellow", "yellow")
assert apriltag_detections({"detections": [{"id": 2}]}) == ("green", "green")
assert apriltag_detections({"detections": [{"id": 5}]}) == ("orange", "orange")
assert apriltag_detections({"detections": [{"id": 1}, {"id": 2}]}) == ("multiple april tags detected", "black")

# -- yolo "get detections" ----------------------------------------------
s, c = yolo_detections({"detections": [{"class_name": "car", "confidence": 0.9},
                                       {"class_name": "tree", "confidence": 0.99}]}, 0.3)
assert c == "red" and s.startswith("Detected: car"), (s, c)
s, c = yolo_detections({"detections": [{"class_name": "car", "confidence": 0.5}]}, 0.9)
assert c == "black" and s.startswith("Not confident enough"), (s, c)
assert yolo_detections({"detections": []}, 0.3) == ("No valid objects detected", "black")

# -- telemetry function nodes -------------------------------------------
assert convert_to_timestamp({"time_remaining_s": 3661}) == "1 hrs, 1 min, 1 sec"
assert round_voltage({"voltage_v": 12.3456}) == 12.35

# -- laser: GPIO pins + fire toggle ------------------------------------
d = FakeDexi()
laser = Laser(ctx(), d)
laser.set_toggle(True)
laser.set_toggle(False)
assert d.calls == [("gpio", 21, True), ("gpio", 24, False)], d.calls

# -- flash controller: arbitration + flashing --------------------------
d = FakeDexi()
flash = FlashLedController(ctx(), d)
flash.start()
flash.set_color_toggle("manual_red_state", "red", True)
assert flash.ctx.get("active_led_caller_count") == 1
assert flash.ctx.get("led_loop_state") is True
flash.set_color_toggle("manual_blue_state", "blue", True)
assert flash.pick_color() == "blue"                 # last manual caller wins
flash.set_color_toggle("manual_blue_state", "blue", False)
assert flash.pick_color() == "red"
flash.set_period(20)
time.sleep(0.12)
assert ("led", "red") in d.calls, d.calls
flash.master_off()
time.sleep(0.05)
assert flash.ctx.get("active_led_caller_count") == 0
assert flash.ctx.get("led_loop_state") is False
assert d.calls[-1] == ("led", "black"), d.calls
before = len(d.calls)
time.sleep(0.1)
assert len(d.calls) == before, "flashing should stop after master_off"
flash.stop()

# -- scanner only drives flash when its toggle is on --------------------
class SpyFlash:
    def __init__(self):
        self.seen = []

    def set_external(self, source, color):
        self.seen.append((source, color))


spy = SpyFlash()
sc = AprilTagYoloScanner(ctx(), FakeRos(), spy)
sc._on_apriltag({"detections": [{"id": 1}]})
assert spy.seen == []                                # toggle off
sc.set_apriltag_enabled(True)
sc._on_apriltag({"detections": [{"id": 3}]})
sc._on_apriltag({"detections": []})
assert spy.seen == [("aprilTagState", "blue"), ("aprilTagState", "black")], spy.seen

# -- avr mission: beam arms white, then tag id sets colour -------------
d = FakeDexi()
r = FakeRos()
avr = AvrMission1(ctx(), d, r)
avr.start()
r.subs["/dexi/gpio_input_22"]({"data": True})
assert d.calls[-1] == ("led", "white"), d.calls
r.subs["/detections"]({"detections": [{"id": 1}]})
assert d.calls[-1] == ("led", "red"), d.calls
avr.stop()

print("PASS: all self-checks")
