# DexiCode — Python port of the DEXI Node-RED backup

Ports the `backend/DexiNodeBackup.json` dashboard flows.  Optional backup tabs
still render but only `.start()` with `DEXI_ALL=1`.

**All flight goes through DroneBlocks' offboard manager** (see "DEXI flight"
below). This program never publishes PX4 `/fmu/in/*` topics itself. The old
raw-PX4 code that used to live here is in `backup_raw_offboard_2026-11-28/`.

`backend/flows/apriltag_autonomous_mission.py` adds a separate checkpoint
mission controller. It subscribes to the existing `/apriltag_detections` topic,
records each configured integer ID once, and transitions through takeoff,
searching, tag detection, completion, and landing states. It does **not** use
the AprilTag/YOLO scanner's `aprilTagToggle` or its LED colour mapping

The Phase 1 route is configured in the single `REQUIRED_TAG_IDS = [0, 1, 2,
3, 4, 5, 6]` setting near the top of
`backend/flows/apriltag_autonomous_mission.py`. The adjacent settings configure
duplicate-observation logging, confirmation count, debug logging, and dry-run
mode. Change this list only if the checkpoint route changes.

The independent scanner/LED display uses the Phase 1 sequence: `0=yellow`,
`1=red`, `2=green`, `3=blue`, `4=purple`, `5=orange`, and `6=magenta`.

By default, `backend/main.py` injects `DryRunFlightController`, which only logs
`takeoff`, `start forward motion`, `stop motion`, `land`, and `abort` requests.
With `DEXI_ENABLE_LIVE_MISSION=1` it injects `flows/dexi_flight.py` instead,
which sends those requests to DroneBlocks' offboard manager.

## DEXI flight (DroneBlocks offboard manager)

`backend/flows/dexi_flight.py` is the only flight code. It sends DroneBlocks'
own commands to the offboard manager that runs on the drone
([DroneBlocks/dexi_offboard](https://github.com/DroneBlocks/dexi_offboard)):

| Used for | Interface | DroneBlocks command |
|---|---|---|
| Every flight step (waits for it to finish) | service `/dexi/flight/command`, `dexi_interfaces/srv/FlightCommand` | `arm`, `offboard_takeoff`, `fly_forward/backward/left/right/up/down`, `yaw_left/right`, `land`, `disarm` |
| Emergency land (acted on even mid-step) | topic `/dexi/offboard_manager`, `dexi_interfaces/msg/OffboardNavCommand` | `land` |

The order is DroneBlocks' `examples/python/simple_flight.py`:
`arm` -> `offboard_takeoff 1.2446` -> mission `fly_forward` hops of 0.5 m up to
4.572 m -> `land` (returns on touchdown) -> `disarm`. If anything fails it does
`emergency_land()` the same way: land, then disarm.

The manager must be running on the drone (`ros2 launch dexi_offboard
px4_offboard_manager.launch.py`) and `dexi_interfaces` on the drone must have
`FlightCommand.srv` (added to DroneBlocks/dexi_interfaces in Oct 2026). Older
images only have `/dexi/execute_blockly_command`; check with
`ros2 service list | grep dexi`.

Safety: nothing is sent unless `DEXI_ENABLE_LIVE_MISSION=1`; movement is
refused unless PX4 reports preflight checks passing, a live QGroundControl
link and valid local position (land and disarm are always allowed); one step
runs at a time; every step has a timeout. The dashboard's red **EMERGENCY
LAND** button lands immediately. The hard kill is the RC transmitter kill
switch.

Bench test before flying: props off, `DEXI_ENABLE_LIVE_MISSION=1`, press Arm
then Disarm and watch QGroundControl; then a low tethered Takeoff/Land; only
then the mission.

```sh
DEXI_ENABLE_LIVE_MISSION=1 python3 backend/main.py
```

## Run it

`install.sh` is one-time per machine and auto-detects laptop vs. Pi. After that:

```
    laptop                                    Pi (192.168.4.1)
    ------                                    ----------------
    bash install.sh                           bash install.sh      } once
    DEXI_PI_URL=http://192.168.4.1:8080 \     bash pi/pi.sh        } every run
      python3 backend/main.py
```

`main.py` opens the dashboard in your browser automatically
(`http://127.0.0.1:1881/` — one page, all tabs). That's it.

- **Copy to the Pi:** `scp -r Dexi dexi@192.168.4.1:~/` (join the Pi's WiFi first).
- **No Pi / desk testing:** skip the Pi column and the `DEXI_PI_URL` prefix — just
  `python3 backend/main.py`. The dashboard runs; hardware calls become log lines.
- `DEXI_NO_BROWSER=1` to not auto-open. `DEXI_UI_PORT=…` to change the port.

## What works without the Pi's ROS stack

`pi.sh` always starts `pi_agent.py` (stdlib only, no install) which drives the
**LED ring** and **GPIO / laser** over HTTP from the laptop.

It *also* starts `rosbridge_server` **if it's installed** on the Pi — that's what
the **camera feed, battery, AprilTag/YOLO and PX4** widgets need. Without it they
stay blank (no crash). Install it on the Pi with:

```sh
sudo apt install ros-$ROS_DISTRO-rosbridge-suite
```

and bring up the DEXI / PX4 ROS nodes that publish `/cam0/...`, `/fmu/out/...`,
`/apriltag_detections` etc. No code change can substitute for those.

## Layout

```
Dexi/
├── install.sh        one-time deps setup; auto-detects laptop vs. Pi
├── backend/          runs on the laptop  (python backend/main.py)
│   ├── main.py           entry point: builds the flows, dashboard, rosbridge
│   ├── dashboard.py      the ui_* nodes — Flask + server-sent events
│   ├── dexi.py           led / write-gpio / arm / disarm / land — routes to
│   │                     pi_agent.py (DEXI_PI_URL) or rosbridge
│   ├── rosbridge.py      ros2-websocket-server / subscribe / publish / service-call
│   │                     (roslibpy); logged no-op when the bridge is down
│   ├── context.py        Node-RED flow.get/set/keys + the dashboard comms bus
│   ├── flows/            one module per backup tab (see table below)
│   ├── test_dexi.py      self-checks, no framework: python backend/test_dexi.py
│   └── DexiNodeBackup.json   the archived original flow, reference only
├── frontend/
│   └── dashboard.html    the single page main.py serves at /
└── pi/               copied to the Pi, run there  (bash ~/Dexi/pi/pi.sh)
    ├── pi.sh            starts rosbridge (if installed) + pi_agent.py as root
    ├── pi_agent.py      HTTP agent on :8080 — receives led / gpio from the laptop
    └── hardware.py      gpiozero + neopixel/rpi_ws281x drivers; calibration knobs on top
```

| flows/ module | backup tab |
|---|---|
| `april_tag_yolo_scanner.py` | April Tag/YOLO Scanner — `link out` to the LED controller is a direct call |
| `apriltag_autonomous_mission.py` | Safe AprilTag checkpoint state machine — explicit dashboard start and logging-only flight interface |
| `flash_led_controller.py` | Flash LED Controller — the switch/delayv flash loop is `_FlashLoop`; `loop activator` / `loop controller` arbitration |
| `telemetry_ui.py` | Telemetry UI — camera feed, battery readouts, freeze frame |
| `laser.py` | Laser — GPIO 21/24; "fire repeatedly" is the delay(200ms) self-loop |
| `laser_demo.py` | Laser Demo (disabled) — subclass of `Laser` |
| `px4_telemetry.py` | PX4 Telemetry (disabled) |
| `dexi_flight.py` | DEXI Flight panel + live mission flight — DroneBlocks offboard-manager commands only |
| `avr_mission1.py` | AVR 2024 Mission 1 (disabled) — break-beam + AprilTag mission |

## Calibration — verify against your DEXI image

The physical rig needs tuning a code port can't see:

- **`pi/hardware.py`** top: `GPIO_PINS`, `LED_PIN` (BCM 18), `LED_COUNT` (24),
  `LED_BRIGHTNESS`, `COLORS`. The laser is assumed on GPIO 21 (fire) / 24 (off) —
  `pi_agent` prints `[hw] gpio 21 (BCM 21) <- True` on each call so you can
  confirm the pin; fix here and in `flows/laser.py` if it differs.
- **`write_gpio()` in `dexi.py`** — the backup's `write-gpio` node had no service
  name; `/dexi/gpio_writer_service/write_gpio` is assumed (only used when going
  through rosbridge, not `DEXI_PI_URL`).
- **`/fmu/out/battery_status` shape** in `telemetry_ui.py` — reads `voltage_v` /
  `time_remaining_s`; a JSON string in `.data` is also accepted.
- PX4 message types left blank where the backup left them blank (rosbridge
  resolves them via `/rosapi/topic_type`).

## Not carried over

- Node-RED `debug` nodes → `print`.
- `image-preview` sidebar → the dashboard camera `<img>`.
- Widgets in disabled tabs render but their flows are gated behind `DEXI_ALL=1`.

## Virtual drone simulator

`sim/dexi_sim.py` is a fake rosbridge server that behaves like the drone (PX4
topics, the DroneBlocks manager's `/dexi/flight/command`, LED/GPIO services, AprilTags), so the
real backend and dashboard can be tried with no hardware:

```
py sim/dexi_sim.py                       # rosbridge ws://127.0.0.1:9090, virtual QGC http://127.0.0.1:9091
set ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090
set DEXI_ENABLE_LIVE_MISSION=1
py backend/main.py                       # then Arm / Takeoff / Forward in the dashboard's DEXI Flight panel
py sim/test_sim_e2e.py                   # automated end-to-end check (21 assertions)
```

The simulator's manager uses DroneBlocks' command names. It is a point-mass
stand-in: it does not reproduce the real manager's timing or PX4's behaviour.
