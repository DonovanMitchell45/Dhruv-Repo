"""Regression check: normal DEXI startup cannot enable raw PX4 control."""
from context import Bus, FlowContext
from flows.autonomous_flight_controller import AutonomousFlightController


class NoPublishROS:
    def __init__(self):
        self.published = []

    def publish(self, *args):
        self.published.append(args)


controller = AutonomousFlightController(
    FlowContext(Bus()), object(), NoPublishROS(), logger=lambda _message: None
)

assert controller.set_enabled(True) is False
assert controller.state == "HARDWARE_GATE"
assert controller._enabled is False
assert controller.ros.published == []
print("PASS default configuration refuses raw PX4 autonomy")
