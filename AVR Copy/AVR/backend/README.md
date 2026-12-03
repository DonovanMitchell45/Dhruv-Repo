# AVRCode — Python port of the AVR Node-RED flow

Ports the **5 enabled tabs** of `../flows.json` (LED Demo, April Tag Scanner,
Flash LED New, Container Pusher Motors, Telemetry UI). The 16 disabled demo tabs
were not ported.

```sh
pip install -r requirements.txt
python app.py                              # dashboard: http://127.0.0.1:1880/
ROS2_WEBSOCKET_URL=ws://SIM_IP:9090 python app.py
AVR_LOCAL_HW=1 python app.py               # drive Pi servos/LEDs directly (gpiozero/neopixel)
python test_avr.py                          # self-checks, no framework
```

No rosbridge? The dashboard still runs; ROS service calls become logged no-ops
and subscriptions attach once the bridge appears.

## Layout

| File | Was |
|---|---|
| `rosbridge.py` | DEXI `ros2-websocket-server` / `ros2-subscribe` / `ros2-service-call` (via `roslibpy`) |
| `dexi.py` | DEXI `led` / `led-effect` / `servo` / `write-gpio` request builders + routing |
| `hardware.py` | Raspberry Pi backend for `AVR_LOCAL_HW=1` — calibration knobs at the top |
| `dashboard.py` | the `ui_*` nodes (Flask + SSE) |
| `context.py` | Node-RED `flow.get/set/keys` + dashboard comms bus |
| `flows/led_demo.py` | tab "LED Demo" |
| `flows/flash_led.py` | tab "Flash LED New" — the switch/delay flash loop is now `FlashController` |
| `flows/april_tag.py` | tab "April Tag Scanner" — `link` nodes to Flash LED are a direct call |
| `flows/container_pusher.py` | tab "Container Pusher Motors" — `RC_CONTROL=True` re-enables the RC-aux path |
| `flows/servo_control.py` | the funnel. Dashboard "Dropper 1" (default): Green/Blue 60° out and back. "Dropper 2": colour sequence (30° first, then 60° steps the same way, Red button; the drone refuses angles above 180°). Switching returns the funnel to 90°. Under the buttons: what the drone answered to each move, or "No answer from the drone" |
| `flows/telemetry.py` | tab "Telemetry UI" — `BATTERY=True` re-enables the disabled battery widgets. Camera: ONE subscription kept open, 1 picture per second, newest only on the drone; a picture that arrives over 3 s late is thrown away; if pictures stop while the link is up it re-subscribes, at most every 10 s (never subscribe per picture: on the real drone that stopped the camera after 4 pictures). The line under the picture shows its size, its Wi-Fi delay and how old the picture on screen is. Check: `py test_camera_sim.py` |

## Not carried over

- Node-RED `debug` nodes → `print`.
- `image-preview` sidebar → the dashboard camera `<img>`.
- Disabled `/dexi/battery_state` and `/fmu/out/manual_control_setpoint` paths are
  ported but gated off (`BATTERY`, `RC_CONTROL`), matching their disabled state.
