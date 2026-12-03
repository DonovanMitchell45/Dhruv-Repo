"""DEXI actuator + flight command layer.

Left column: the exact request dicts the DEXI `led` / `write-gpio`
Node-RED nodes built, plus the DroneBlocks offboard-manager flight request.

Right column: a `Dexi` facade the flows call. By default it forwards those to
rosbridge. Set DEXI_PI_URL=http://<pi-ip>:8080 to send LED/GPIO straight to
pi_agent.py on the Pi instead (no ROS needed).

FLIGHT: this module no longer publishes anything to PX4 itself (no
/fmu/in/vehicle_command, no offboard heartbeat, no trajectory setpoints).
Every flight step goes to DroneBlocks' offboard manager, which owns PX4:

    Service  /dexi/flight/command   dexi_interfaces/srv/FlightCommand
    Topic    /dexi/offboard_manager dexi_interfaces/msg/OffboardNavCommand

Source (read 2026-11-28):
  * https://github.com/DroneBlocks/dexi_offboard  README.md ("Or one step at a
    time, waiting for each", "Available Commands") and
    src/px4_offboard_manager.cpp (flightCommandCallback, handleOffboardCommand)
  * https://github.com/DroneBlocks/dexi_interfaces  srv/FlightCommand.srv,
    msg/OffboardNavCommand.msg
  * examples/python/simple_flight.py in dexi_offboard: the arm ->
    offboard_takeoff -> land -> disarm sequence and its emergency_land().
"""
import json
import os
import urllib.request

# -- DroneBlocks offboard manager interface (names copied from the sources above)
FLIGHT_COMMAND_SERVICE = "/dexi/flight/command"
FLIGHT_COMMAND_TYPE = "dexi_interfaces/srv/FlightCommand"
OFFBOARD_MANAGER_TOPIC = "/dexi/offboard_manager"
OFFBOARD_MANAGER_TYPE = "dexi_interfaces/msg/OffboardNavCommand"

# Every command the manager's /dexi/flight/command service accepts
# (px4_offboard_manager.cpp flightCommandCallback). Anything else is refused
# here instead of being sent, so a typo can never reach the aircraft.
FLIGHT_COMMANDS = frozenset({
    "arm", "disarm",
    "start_setpoint_stream", "start_offboard_heartbeat", "stop_offboard_heartbeat",
    "takeoff", "offboard_takeoff", "land",
    "fly_forward", "fly_backward", "fly_left", "fly_right", "fly_up", "fly_down",
    "yaw_left", "yaw_right",
    "goto_ned", "hold_ned", "circle",
    "set_velocity_body", "stop_velocity",
    "switch_offboard_mode", "switch_hold_mode",
})


# -- request builders (1:1 with the DEXI node behaviour) ------------------
def led_ring_color(color):
    return {
        "serviceName": "/dexi/led_service/set_led_ring_color",
        "serviceType": "dexi_interfaces/srv/LEDRingColor",
        "serviceRequest": {"color": color},
    }


def write_gpio(pin, state, board="dexi5"):
    # ponytail: the backup's write-gpio node carried boardtype + pin + state; the
    # gpio service name/type were not in the backup. These match the DEXI image's
    # gpio_writer_service - adjust here if yours differs.
    return {
        "serviceName": "/dexi/gpio_writer_service/write_gpio",
        "serviceType": "dexi_interfaces/srv/GPIOSend",
        "serviceRequest": {"pin": int(pin), "state": bool(state), "board": board},
    }


def flight_command(command, value=0.0, timeout=30.0,
                   north=0.0, east=0.0, down=0.0, yaw=0.0):
    """One dexi_interfaces/srv/FlightCommand request, field for field.

    value   metres or degrees (takeoff height, distance to fly, angle to turn)
    timeout seconds the manager waits for the step to finish; 0 = no limit
    north/east/down/yaw  only for goto_ned / hold_ned / set_velocity_body
    """
    if command not in FLIGHT_COMMANDS:
        raise ValueError(f"not a DroneBlocks offboard-manager command: {command!r}")
    return {
        "serviceName": FLIGHT_COMMAND_SERVICE,
        "serviceType": FLIGHT_COMMAND_TYPE,
        "serviceRequest": {
            "command": command, "value": float(value),
            "north": float(north), "east": float(east), "down": float(down),
            "yaw": float(yaw), "timeout": float(timeout),
        },
    }


def offboard_nav_command(command, distance_or_degrees=0.0):
    """One dexi_interfaces/msg/OffboardNavCommand for /dexi/offboard_manager.

    The topic is fire-and-forget (no reply). Its subscriber is not in the
    manager's service callback group, so a `land` sent here is acted on even
    while a /dexi/flight/command step (e.g. fly_forward) is still running.
    """
    return {"command": command, "distance_or_degrees": float(distance_or_degrees),
            "north": 0.0, "east": 0.0, "down": 0.0, "yaw": 0.0}


class Dexi:
    def __init__(self, ros):
        self.ros = ros
        # DEXI_PI_URL=http://<pi-ip>:8080 -> send LED/GPIO to pi_agent.py on the Pi.
        self.pi_url = os.environ.get("DEXI_PI_URL", "").rstrip("/") or None

    # -- LED ring (`led` node) --------------------------------------------
    def led_color(self, color):
        if self.pi_url:
            _post(self.pi_url, {"cmd": "led", "color": color})
        else:
            self.ros.call_dexi(led_ring_color(color))

    # -- GPIO (`write-gpio` node) --------------------------------------
    def gpio(self, pin, state, board="dexi5"):
        if self.pi_url:
            _post(self.pi_url, {"cmd": "gpio", "pin": int(pin), "state": bool(state)})
        else:
            self.ros.call_dexi(write_gpio(pin, state, board))

    # -- flight (DroneBlocks offboard manager) ----------------------------
    def flight(self, command, value=0.0, timeout=30.0, callback=None, **ned):
        """Send one step to /dexi/flight/command.

        callback(result_dict) gets the manager's reply: {"success", "message",
        "execution_time"} once the step is DONE (the manager replies on
        completion, not on receipt). Returns False if rosbridge is down and
        nothing was sent.
        """
        req = flight_command(command, value, timeout, **ned)
        return self.ros.call_service(req["serviceName"], req["serviceType"],
                                     req["serviceRequest"], callback)

    def offboard_manager(self, command, distance_or_degrees=0.0):
        """Publish one OffboardNavCommand on /dexi/offboard_manager (no reply)."""
        self.ros.publish(OFFBOARD_MANAGER_TOPIC, OFFBOARD_MANAGER_TYPE,
                         offboard_nav_command(command, distance_or_degrees))

    def emergency_land(self):
        """Immediate land through the manager's topic (works while a service
        step is still running). The RC transmitter kill switch is the hard kill."""
        self.offboard_manager("land")


def _post(base_url, payload):
    """Send one hardware command to pi_agent.py. No-op + log on failure so a
    dropped Pi link never wedges the dashboard."""
    try:
        req = urllib.request.Request(
            base_url + "/hw", data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=2).read()
    except Exception as exc:
        print(f"[pi] {payload} -> {exc}")
