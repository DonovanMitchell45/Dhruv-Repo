# Servo that won't stop spinning: causes, fixes, bench test

Applies to `AVR\AVR\backend` and `AVR - Copy\AVR\backend` (identical changes).

## Why a correctly wired servo keeps spinning

| # | Cause | How to tell | Fix |
|---|-------|-------------|-----|
| 1 | **It's a continuous-rotation servo** (the DIYmall TD-8135MG **360**). The "angle" is a speed: ~90 = stop, 30/150 = spin. It never "arrives" at an angle. | `py servo_identify.py`: it keeps turning at 30 and 150. | Command it with timed spins + stop (the AVR - Copy's Dropper 2 does). Any code that sends a *position* (120, 150, 180) to it spins it forever. The **main AVR folder's Dropper 2 still sends positions** (`wrap(servo_angle ± deg)`), so on the 360 servo it spins until something sends 90. |
| 2 | **The stop value is wrong.** Neutral is rarely exactly 90 (often 87-93). The drone confirms "90 received" but the servo creeps or spins. Your logs show every stop confirmed by the drone, so this is the most likely cause if it still turns after a stop. | Spins slowly after a stop the drone confirmed (`[ros] OK ... 'angle': 90`). | `py servo_find_stop.py 0` and walk 88, 89, 91, 92... until it's still, then `set AVR_SERVO_STOP=<value>` before `py app.py`. |
| 3 | **No whole number stops it.** DEXI's service only takes integer angles (about 11 µs per step), and the servo's dead band can sit between two steps. | Creeps one way at N and the other way at N+1. | Turn the servo's centring trim pot, if it has one (a small hole by the cable). If not: cut its power with a MOSFET/relay on a GPIO (`AVR_SERVO_POWER_PIN`), or swap to a positional servo. |
| 4 | **The stop never reached the drone.** DEXI's PWM output repeats the LAST pulse forever, so a lost stop (Wi-Fi drop, app closed or Ctrl+C mid-spin) leaves it spinning. | `[ros] NO REPLY` / `(offline) NOT SENT` / `[link] DOWN` near the stop in `backend\logs`. | **Now handled by `servo_guard.py`** (below). |
| 5 | Power or ground. A brown-out reset can make a digital servo restart in a bad state; a floating signal ground gives random pulses. | Jitter, resets when other servos move, or spinning with the signal unplugged. | Servo on its own 5-6 V BEC sized for its stall current (TD-8135MG stalls at 2 A+), and the BEC ground tied to the board's ground. |
| 6 | Wrong PWM frame rate (not 50 Hz) or pulse range. | Only if someone changed the DEXI servo node. | Check the DEXI servo node config. I could not see that node's code in the uploaded DEXI branches, so this is unverified. |

## What changed in the code

* **New `backend\servo_guard.py`** wraps the Dexi facade, so every `dexi.servo()` call from every flow (Dropper 1, 2, the new Dropper 3, the container pusher) goes through it. On continuous pins (default pin 0):
  * **Watchdog.** Any non-stop command is auto-stopped after `AVR_SERVO_MAX_SPIN_S` (default 2.5 s) if nothing else was sent.
  * **Stop is owed until confirmed.** A stop that got no reply, was rejected, or was sent while the link was down is re-sent every 0.5 s, and right away when the link comes back.
  * **Stop on exit.** Ctrl+C or SIGTERM sends stop and waits up to 1.5 s for the drone to confirm before the link closes. If it isn't confirmed, the log says `IT MAY STILL BE SPINNING`.
* **`app.py`** has two small edits: the Dexi object is wrapped in the guard, and `servo_guard.shutdown_all()` runs before `ros.stop()`.
* **New `backend\test_servo_guard.py`** runs 8 offline checks: `py test_servo_guard.py`.

Settings (environment variables, set before `py app.py`):

```
set AVR_SERVO_STOP=91               the value that makes YOUR servo stand still
set AVR_SERVO_CONTINUOUS_PINS=0     pins with a 360 servo; set it empty (set AVR_SERVO_CONTINUOUS_PINS=) if a positional servo is on pin 0
set AVR_SERVO_MAX_SPIN_S=2.5        longest one spin command may run
```

Limits: the guard runs on the laptop. If the laptop dies mid-spin, nothing on the drone stops the servo. The full fix for that is a drone-side timeout in the DEXI servo node, or a power-cut GPIO.

## Bench test (props OFF, battery on a bench supply or a current-limited pack)

1. **Props off.** Mark the servo horn with tape. Clamp the drone down.
2. **Identify the servo:** `py servo_identify.py 0`. It must say CONTINUOUS for the TD-8135MG 360.
3. **Find the stop value:** `py servo_find_stop.py 0`. Write the value down, then `set AVR_SERVO_STOP=<value>`.
4. **Unit checks:** `py test_servo_guard.py`. Expect `8 servo guard checks passed`.
5. **Watchdog test:** start `py app.py`. In another window run `py servo_find_stop.py 0` and type `120` (a spin), then close that window without sending a stop. Within about 2.5 s the app log should show `[guard] WATCHDOG ... stopping it` and the horn should stop.
6. **Lost-link test:** start a spin (Dropper 2 colour), then immediately turn the laptop's Wi-Fi off. The servo stops within 2.5 s only if the stop got through. Otherwise it keeps spinning until Wi-Fi is back. Then `[guard] drone link back - re-sending stop` must appear and the horn must stop. This is the case a power-cut GPIO would cover.
7. **Shutdown test:** start a spin, press Ctrl+C in the app window. The log must show `shutdown -> sending stop` and the horn stops.
8. **Manual override:** confirm the dashboard's Stop servo button (in AVR - Copy) stops it in every state, and that unplugging the servo lead or BEC is reachable without reaching past props.
9. **Then tethered / low hover (props on):** run 5 drops in a row while hovering at 1 m on a tether. Abort to land if the servo doesn't stop within 2.5 s.
