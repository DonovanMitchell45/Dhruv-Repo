"""Rotate the bottom plate by sending a servo signal from a Raspberry Pi GPIO pin.

On a laptop (no GPIO pins) it sends the move through the drone instead: a timed spin on
DEXI servo pin 0, then stop. Run on the Pi to drive a GPIO pin directly:
    python3 rotate_plate.py                 # move 120 deg on BCM pin 12
    python3 rotate_plate.py --pin 13        # use a different servo pin
    python3 rotate_plate.py --angle 120 --back   # go 120 deg, then return to 0

Wiring: servo signal wire -> the Pi BCM pin below (physical pin 32 for BCM 12),
servo power -> 5V, servo ground -> Pi ground. Pins 12/13 are the Pi's hardware
PWM pins, so the pulse is steadier than on other pins.

The servo starts at 0 deg and is commanded to ANGLE deg. This assumes the plate
is driven 1:1 by the servo horn (no gearing) and the servo spans 0-180 deg.
"""
import argparse
import time

SERVO_PIN = 12                # BCM pin; matches SERVO_PINS in hardware.py
MIN_PULSE_S = 0.0005          # pulse width at 0 deg   (same as hardware.py)
MAX_PULSE_S = 0.0025          # pulse width at 180 deg (same as hardware.py)
ANGLE = 120
SETTLE_S = 1.0                # time for the servo to reach its target


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pin", type=int, default=SERVO_PIN, help="BCM pin (default 12)")
    ap.add_argument("--angle", type=float, default=ANGLE, help="degrees to rotate (default 120)")
    ap.add_argument("--back", action="store_true", help="return to 0 deg afterwards")
    args = ap.parse_args()
    if not 0 <= args.angle <= 180:
        ap.error("angle must be between 0 and 180 for a standard servo")

    import warnings
    warnings.simplefilter("ignore")           # gpiozero's "falling back" noise on a laptop
    try:
        from gpiozero import AngularServo
        servo = AngularServo(args.pin, min_angle=0, max_angle=180,
                             min_pulse_width=MIN_PULSE_S, max_pulse_width=MAX_PULSE_S,
                             initial_angle=0)
    except Exception as exc:
        # Not on a Raspberry Pi (e.g. this laptop): there are no GPIO pins here, so gpiozero
        # fails with "Unable to load any default pin factory". Go through the drone instead.
        print(f"No GPIO pins on this computer ({type(exc).__name__}) - sending through the drone instead.")
        return via_drone(args.angle)
    try:
        time.sleep(SETTLE_S)                  # make sure we start from 0 deg
        print(f"servo BCM {args.pin}: 0 -> {args.angle:g} deg")
        servo.angle = args.angle
        time.sleep(SETTLE_S)
        if args.back:
            print(f"servo BCM {args.pin}: {args.angle:g} -> 0 deg")
            servo.angle = 0
            time.sleep(SETTLE_S)
    finally:
        servo.detach()                        # stop the pulse so it doesn't buzz
        servo.close()
    return 0


def via_drone(angle):
    """From a laptop: turn the drone's servo (DEXI pin 0, the 360 continuous servo) about
    `angle` degrees by a timed spin, then stop - the same move as the dashboard's Move button."""
    import os
    import threading

    import roslibpy

    import flows.servo_control as sc

    url = os.environ.get("ROS2_WEBSOCKET_URL", "ws://192.168.4.1:9090")
    host, port = url.split("//")[-1].split(":")
    ros = roslibpy.Ros(host=host, port=int(port))
    try:
        ros.run(timeout=5)
    except Exception as exc:
        print(f"NOT CONNECTED to the drone at {url}: {exc}  (is this laptop on the drone's Wi-Fi?)")
        return 1
    svc = roslibpy.Service(ros, "/dexi/servo_control", "dexi_interfaces/srv/ServoControl")

    def send(value):
        done = threading.Event()
        svc.call(roslibpy.ServiceRequest({"pin": sc.SERVO_PIN, "angle": value}),
                 lambda r: done.set(), lambda e: (print(f"  PROBLEM: {e}"), done.set()))
        return done

    seconds = angle * sc.MOVE_S / sc.MOVE_DEG
    print(f"drone servo pin {sc.SERVO_PIN}: spinning about {angle:g} deg ({seconds:.2f} s), then stop")
    try:
        send(sc.STOP_ANGLE + sc.SPIN_DELTA)
        time.sleep(seconds)
    finally:
        send(sc.STOP_ANGLE).wait(3.0)         # always send the stop value
        ros.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
