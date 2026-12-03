"""Self-checks for servo_guard.py. Run from AVR/backend:  py test_servo_guard.py
No drone, no ROS: a fake link records what would have been sent."""
from servo_guard import GuardedDexi


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeRos:
    """connected / answer can be flipped to simulate Wi-Fi loss and a drone that never replies."""
    def __init__(self):
        self.connected = True
        self.answer = True
        self.sent = []

    def call_dexi(self, payload, callback=None, errback=None, log=True):
        if not self.connected:
            return                                  # same as RosBridge: offline = not sent
        req = payload["serviceRequest"]
        self.sent.append((req["pin"], req["angle"]))
        if self.answer and callback:
            callback({"success": True})


class FakeDexi:
    local = None

    def led_color(self, c):
        return ("led", c)


def make(**kw):
    clock, ros = Clock(), FakeRos()
    g = GuardedDexi(FakeDexi(), ros, continuous_pins={0}, stop_angle=90, max_spin_s=2.0,
                    clock=clock, start_thread=False, **kw)
    return g, ros, clock


def test_passthrough_and_positional_pins():
    g, ros, clock = make()
    assert g.led_color("red") == ("led", "red")
    g.servo(1, 130)                                  # pin 1 is positional: no watchdog
    clock.t += 10
    g._tick()
    assert ros.sent == [(1, 130)]


def test_watchdog_stops_a_forgotten_spin():
    events = []
    g, ros, clock = make(on_event=events.append)
    g.servo(0, 150)                                  # e.g. old Dropper 2 sending a "position"
    clock.t += 1.9
    g._tick()
    assert ros.sent == [(0, 150)]                    # not yet
    clock.t += 0.2
    g._tick()
    assert ros.sent == [(0, 150), (0, 90)]           # watchdog sent stop
    assert events and "Watchdog" in events[0]
    clock.t += 5
    g._tick()
    assert ros.sent[-1] == (0, 90) and len(ros.sent) == 2   # confirmed: not re-sent


def test_normal_spin_then_stop_needs_no_help():
    g, ros, clock = make()
    g.servo(0, 120)
    clock.t += 0.3
    g.servo(0, 90)
    clock.t += 10
    g._tick()
    assert ros.sent == [(0, 120), (0, 90)]


def test_unconfirmed_stop_is_resent_until_confirmed():
    g, ros, clock = make()
    ros.answer = False                               # drone never replies
    g.servo(0, 120)
    g.servo(0, 90)
    clock.t += 0.6
    g._tick()
    clock.t += 0.6
    g._tick()
    assert ros.sent.count((0, 90)) == 3
    ros.answer = True
    clock.t += 0.6
    g._tick()
    n = len(ros.sent)
    clock.t += 5
    g._tick()
    assert len(ros.sent) == n                        # confirmed: stops re-sending


def test_stop_lost_while_link_down_is_sent_on_reconnect():
    g, ros, clock = make()
    g.servo(0, 120)                                  # spinning...
    ros.connected = False                            # ...Wi-Fi drops before the stop
    g.servo(0, 90)                                   # not delivered
    clock.t += 3
    g._tick()
    assert (0, 90) not in ros.sent
    ros.connected = True
    clock.t += 0.6
    g._tick()
    assert ros.sent[-1] == (0, 90)


def test_new_spin_after_stop_is_not_cancelled_by_old_reply():
    g, ros, clock = make()
    ros.answer = False
    g.servo(0, 90)                                   # stop, unconfirmed
    g.servo(0, 60)                                   # new spin right after
    clock.t += 0.6
    g._tick()
    assert ros.sent == [(0, 90), (0, 60)]            # spin not overridden before MAX_SPIN_S
    clock.t += 2.0
    g._tick()
    assert ros.sent[-1] == (0, 90)                   # but the watchdog still ends it


def test_shutdown_sends_stop():
    g, ros, clock = make()
    g.servo(0, 150)
    assert g.shutdown(wait_s=0.2) is True
    assert ros.sent[-1] == (0, 90)


def test_shutdown_reports_unconfirmed():
    g, ros, clock = make()
    ros.answer = False
    g.servo(0, 150)
    assert g.shutdown(wait_s=0.1) is False


if __name__ == "__main__":
    n = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            n += 1
            print(f"ok  {name}")
    print(f"{n} servo guard checks passed")
