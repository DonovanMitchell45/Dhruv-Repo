"""Virtual DEXI drone: a rosbridge (websocket) server that behaves like the real one.

The dashboard backend connects to it exactly as it would to the drone
(ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090), so every command goes through the real
RosBridge / flows code. Nothing here touches hardware.

    py Dexi/sim/dexi_sim.py                       # rosbridge :9090, virtual QGC :9091

Virtual QGroundControl (http://127.0.0.1:9091/) arms/disarms, switches mode, cuts
the "GCS link", moves AprilTags, and shows the vehicle state.

What is simulated (NED local frame, x north / y east / z down, metres):
  * PX4 topics   /fmu/out/vehicle_status, vehicle_local_position, vehicle_odometry,
                 vehicle_global_position, vehicle_attitude, battery_status
  * PX4 inputs   /fmu/in/vehicle_command (arm 400, takeoff 22, land 21, mode 176,
                 force-disarm), offboard_control_mode, trajectory_setpoint
  * DEXI manager /dexi/flight/command (dexi_interfaces/srv/FlightCommand) and its
                 old name /dexi/execute_blockly_command, with DroneBlocks' command
                 names: arm, disarm, offboard_takeoff, takeoff, land, fly_forward,
                 fly_backward, fly_left, fly_right, fly_up, fly_down, yaw_left,
                 yaw_right, goto_ned (github.com/DroneBlocks/dexi_offboard README).
                 Topic /dexi/offboard_manager (OffboardNavCommand): land.
  * Services     /dexi/led_service/set_led_ring_color, /dexi/servo_control (0-180 only,
                 like the real one), /dexi/gpio_writer_service/
                 write_gpio, /rosapi/topic_type
  * Sensors      /apriltag_detections (tags seen in a forward camera cone),
                 /yolo_detections (empty), /dexi/gpio_input_22 (beam, idle)
  * Camera       /cam0/image_raw/compressed at CAMERA_HZ (30/s like the real one);
                 header.stamp = the sim's time.time() when the picture was "taken",
                 so a client on the same machine can see exactly how old it is.
  * Wi-Fi        DEXI_SIM_WIFI_KBPS (or POST /wifi {"kbps": N}, 0 = unlimited) limits
                 how fast the sim sends to each client, like the drone's hotspot.
                 Like rosbridge: a subscription with queue_length=0 queues EVERY message
                 behind the slow link (the camera falls minutes behind and service replies
                 wait behind the pictures); queue_length>=1 keeps only the newest.
"""
import asyncio
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import websockets

try:                        # a real JPEG when OpenCV is around, else random bytes of that size
    import cv2
    import numpy as np
except ImportError:
    cv2 = None

ARM_DISARMED, ARM_ARMED = 1, 2
NAV_POSCTL, NAV_LOITER, NAV_LAND, NAV_OFFBOARD = 2, 4, 18, 14
FORCE_MAGIC = 21196

TOPIC_TYPES = {
    "/fmu/out/vehicle_status": "px4_msgs/msg/VehicleStatus",
    "/fmu/out/vehicle_local_position": "px4_msgs/msg/VehicleLocalPosition",
    "/fmu/out/vehicle_odometry": "px4_msgs/msg/VehicleOdometry",
    "/fmu/out/vehicle_global_position": "px4_msgs/msg/VehicleGlobalPosition",
    "/fmu/out/vehicle_attitude": "px4_msgs/msg/VehicleAttitude",
    "/fmu/out/battery_status": "std_msgs/msg/String",
    "/apriltag_detections": "apriltag_msgs/msg/AprilTagDetectionArray",
    "/yolo_detections": "apriltag_msgs/msg/AprilTagDetectionArray",
    "/cam0/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
}
CAMERA_TOPIC = "/cam0/image_raw/compressed"
CAMERA_HZ = 30
SUB_SETUP_S = float(os.environ.get("DEXI_SIM_SUB_SETUP_S", "0.5"))   # new subscriber -> 1st message
CAMERA_KB = int(os.environ.get("DEXI_SIM_CAMERA_KB", "60"))   # about one 640x480 JPEG


def make_camera_frames(n=10, kb=CAMERA_KB):
    """A few pre-made base64 JPEGs of about `kb` KB each (noise compresses badly, so the
    size is easy to hit). Made once: encoding 30 pictures a second would load the CPU."""
    import base64
    out = []
    for i in range(n):
        if cv2 is not None:
            rng = np.random.default_rng(i)
            img = np.full((480, 640), 128, np.uint8)
            rows = max(8, min(480, int(480 * kb / 160)))
            img[:rows] = rng.integers(0, 255, (rows, 640), dtype=np.uint8)
            cv2.putText(img, f"SIM CAMERA {i}", (30, 440), cv2.FONT_HERSHEY_SIMPLEX, 1.5, 255, 3)
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            data = buf.tobytes()
        else:
            data = os.urandom(kb * 1024)
        out.append(base64.b64encode(data).decode())
    return out

H_SPEED = 0.5      # m/s, what the manager is verified at
V_SPEED = 0.6
LAND_SPEED = 0.4
YAW_RATE = math.radians(45)
TICK = 0.05

# default world: tags 0..6 in a line ahead of the start point (id -> x north, y east)
DEFAULT_TAGS = {i: (1.5 * (i + 1), 0.0) for i in range(7)}


class Vehicle:
    """Point-mass PX4 stand-in: arming, modes, position goals, battery."""

    def __init__(self):
        self.lock = threading.RLock()
        self.armed = False
        self.nav_state = NAV_POSCTL
        self.x = self.y = self.z = 0.0
        self.heading = 0.0
        self.goal = None              # (x, y, z, yaw)
        self.vel = None               # (vn, ve, vd) m/s from set_velocity_body, until stop_velocity
        self.speed = H_SPEED
        self.pending = None           # (future, started, timeout, kind) for a manager command
        self.gcs_lost = False
        self.preflight_ok = True
        self.battery_v = 12.6
        self.led = "off"
        self.gpio = {}
        self.servos = {}      # pin -> last angle accepted by /dexi/servo_control
        self.tags = dict(DEFAULT_TAGS)
        self.log = []
        self.t0 = time.time()

    def note(self, msg):
        line = f"[{time.time() - self.t0:7.2f}s] {msg}"
        self.log.append(line)
        del self.log[:-200]
        print("[sim]", msg, flush=True)

    # -- PX4-side state changes ------------------------------------------
    def arm(self, on, force=False):
        with self.lock:
            if on:
                if self.armed:
                    return True
                if not self.preflight_ok:
                    self.note("ARM refused: preflight checks failing")
                    return False
                self.armed = True
                self.nav_state = NAV_LOITER
                self.note("ARMED")
                return True
            if not self.armed:
                return True
            if self.z < -0.3 and not force:
                self.note("DISARM refused: in flight (use force)")
                return False
            self.armed = False
            self.goal = None
            self.vel = None
            self.nav_state = NAV_POSCTL
            self.note("DISARMED" + (" (forced, falling)" if self.z < -0.3 else ""))
            if self.z < -0.3:       # forced mid-air disarm: motors off
                self.z = 0.0
            self._finish("land", True, "disarmed")
            return True

    def set_goal(self, x, y, z, yaw, speed=H_SPEED):
        self.goal = (x, y, z, yaw)
        self.speed = speed

    def _finish(self, kind, ok, msg):
        p = self.pending
        if p and (kind is None or p[3] == kind):
            self.pending = None
            p[0](ok, msg, time.time() - p[1])

    # -- physics ------------------------------------------------------------
    def step(self, dt):
        with self.lock:
            if self.armed:
                self.battery_v = max(9.0, self.battery_v - 0.0004 * dt * 20)
            if self.armed and self.vel and self.nav_state != NAV_LAND:
                self.x += self.vel[0] * dt
                self.y += self.vel[1] * dt
                self.z += self.vel[2] * dt
                return
            if not self.armed or not self.goal:
                self._check_timeout()
                return
            gx, gy, gz, gyaw = self.goal
            dx, dy, dz = gx - self.x, gy - self.y, gz - self.z
            dh = math.hypot(dx, dy)
            hmove = self.speed * dt
            if dh <= hmove:
                self.x, self.y = gx, gy
            else:
                self.x += dx / dh * hmove
                self.y += dy / dh * hmove
            vmove = (LAND_SPEED if self.nav_state == NAV_LAND else V_SPEED) * dt
            self.z = gz if abs(dz) <= vmove else self.z + math.copysign(vmove, dz)
            dyaw = (gyaw - self.heading + math.pi) % (2 * math.pi) - math.pi
            ymove = YAW_RATE * dt
            self.heading = gyaw if abs(dyaw) <= ymove else self.heading + math.copysign(ymove, dyaw)
            arrived = (math.hypot(gx - self.x, gy - self.y) < 1e-6 and abs(gz - self.z) < 1e-6
                       and abs((gyaw - self.heading + math.pi) % (2 * math.pi) - math.pi) < 1e-6)
            if arrived:
                self.goal = None
                if self.nav_state == NAV_LAND:
                    self.arm(False)
                elif self.pending:
                    kind = self.pending[3]
                    self._finish(None, True, f"{kind} complete")
                    self.nav_state = NAV_LOITER
            else:
                self._check_timeout()

    def _check_timeout(self):
        p = self.pending
        if p and p[3] != "land" and time.time() - p[1] > p[2]:
            self.goal = None
            self._finish(None, False, f"{p[3]} timed out after {p[2]:.1f}s")

    # -- manager commands (/dexi/flight/command) -----------------------------
    def execute(self, req, done):
        """Start a manager command; done(ok, message, seconds) fires on completion.

        FlightCommand carries the number in `value`; the old
        ExecuteBlocklyCommand name carries it in `parameter`."""
        cmd = str(req.get("command", ""))
        param = float(req.get("value", req.get("parameter", 0.0)))
        timeout = float(req.get("timeout", 15.0)) or 15.0
        with self.lock:
            def reject(msg):
                self.note(f"manager '{cmd}' rejected: {msg}")
                done(False, msg, 0.0)

            if cmd == "arm":
                # like the manager: arm, then fail if PX4 is still disarmed
                if self.arm(True):
                    self.note("manager: arm")
                    return done(True, "Command completed", 0.0)
                return reject("Arm rejected by PX4 (still disarmed after 5s)")
            if cmd == "disarm":
                if self.arm(False):
                    self.note("manager: disarm")
                    return done(True, "Command completed", 0.0)
                return reject("Disarm rejected by PX4 (still armed after 3s; not landed?)")

            if cmd == "land":
                if not self.armed:   # manager: landed_ || !armed_ -> confirmed at once
                    return done(True, "Command completed", 0.0)
                self._finish(None, False, "superseded by land")
                self.vel = None
                self.pending = (done, time.time(), timeout + 60, "land")
                self.nav_state = NAV_LAND
                self.set_goal(self.x, self.y, 0.0, self.heading)
                self.note("manager: land")
                return None
            if not self.armed:
                return reject("vehicle is not armed")
            if self.nav_state == NAV_LAND:
                return reject("vehicle is landing")
            airborne = self.z < -0.2
            if cmd == "stop_velocity":
                self.vel = None
                self.goal = None
                self.note("manager: stop_velocity (hold)")
                return done(True, "Command completed", 0.0)
            if cmd == "set_velocity_body":
                if not airborne:
                    return reject("set_velocity_body requires the vehicle to be airborne")
                h = self.heading
                fwd, right = float(req.get("north", 0)), float(req.get("east", 0))
                self._finish(None, False, "superseded by set_velocity_body")
                self.goal = None
                self.nav_state = NAV_OFFBOARD
                self.vel = (fwd * math.cos(h) - right * math.sin(h),
                            fwd * math.sin(h) + right * math.cos(h), float(req.get("down", 0)))
                self.note(f"manager: set_velocity_body fwd={fwd} right={right}")
                return done(True, "Command completed", 0.0)
            if cmd in ("takeoff", "offboard_takeoff"):
                if airborne:
                    return reject("already airborne")
                target = (self.x, self.y, -abs(param) or -1.0, self.heading)
            elif not airborne:
                return reject(f"{cmd} requires the vehicle to be airborne (takeoff first)")
            else:
                h = self.heading
                moves = {
                    "fly_forward": (param * math.cos(h), param * math.sin(h), 0.0),
                    "fly_backward": (-param * math.cos(h), -param * math.sin(h), 0.0),
                    "fly_left": (param * math.sin(h), -param * math.cos(h), 0.0),
                    "fly_right": (-param * math.sin(h), param * math.cos(h), 0.0),
                    "fly_up": (0.0, 0.0, -param),
                    "fly_down": (0.0, 0.0, param),
                }
                if cmd in moves:
                    dx, dy, dz = moves[cmd]
                    target = (self.x + dx, self.y + dy, self.z + dz, h)
                elif cmd in ("yaw_left", "yaw_right"):
                    sign = -1.0 if cmd == "yaw_left" else 1.0
                    target = (self.x, self.y, self.z, self.heading + sign * math.radians(param))
                elif cmd == "goto_ned":
                    target = (float(req.get("north", 0)), float(req.get("east", 0)),
                              float(req.get("down", 0)), float(req.get("yaw", 0)))
                else:
                    return reject(f"unknown command '{cmd}'")
            self._finish(None, False, f"superseded by {cmd}")
            self.nav_state = NAV_OFFBOARD
            self.pending = (done, time.time(), timeout, cmd)
            self.set_goal(*target)
            self.note(f"manager: {cmd} {param} -> NED({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f})")
            return None

    # -- raw PX4 inputs ------------------------------------------------------
    def vehicle_command(self, msg):
        c = int(msg.get("command", 0))
        with self.lock:
            if c == 400:
                if float(msg.get("param1", 0)) >= 0.5:
                    self.arm(True)
                else:
                    self.arm(False, force=float(msg.get("param2", 0)) == FORCE_MAGIC)
            elif c == 22 and self.armed:
                self.nav_state = NAV_LOITER
                self.set_goal(self.x, self.y, self.z - 2.0, self.heading)
            elif c == 21 and self.armed:
                self.nav_state = NAV_LAND
                self.set_goal(self.x, self.y, 0.0, self.heading)
            elif c == 176 and int(msg.get("param2", 0)) == 6 and self.armed:
                self.nav_state = NAV_OFFBOARD
            self.note(f"vehicle_command {c} {msg}")

    def trajectory_setpoint(self, msg):
        with self.lock:
            pos = msg.get("position")
            if self.armed and self.nav_state == NAV_OFFBOARD and pos and None not in pos:
                self.set_goal(float(pos[0]), float(pos[1]), float(pos[2]),
                              float(msg.get("yaw") or self.heading))

    # -- outputs ----------------------------------------------------------------
    def vehicle_status(self):
        return {"arming_state": ARM_ARMED if self.armed else ARM_DISARMED,
                "nav_state": self.nav_state,
                "pre_flight_checks_pass": self.preflight_ok,
                "gcs_connection_lost": self.gcs_lost,
                "heading_good_for_control": True, "dead_reckoning": False}

    def local_position(self):
        return {"x": self.x, "y": self.y, "z": self.z, "heading": self.heading,
                "vx": 0.0, "vy": 0.0, "xy_valid": True, "z_valid": True}

    def detections(self):
        """Tags inside a forward camera cone: 0.4-1.4 m ahead, within +-35 degrees."""
        seen = []
        for tag_id, (tx, ty) in self.tags.items():
            dx, dy = tx - self.x, ty - self.y
            ahead = dx * math.cos(self.heading) + dy * math.sin(self.heading)
            side = -dx * math.sin(self.heading) + dy * math.cos(self.heading)
            if 0.4 <= ahead <= 1.4 and abs(math.atan2(side, ahead)) <= math.radians(35) \
                    and self.z < -0.3:
                seen.append({"id": tag_id, "family": "tag36h11",
                             "centre": {"x": 320 + side * 100, "y": 240}})
        return {"detections": seen}

    def snapshot(self):
        with self.lock:
            return {"armed": self.armed, "nav_state": self.nav_state,
                    "x": round(self.x, 3), "y": round(self.y, 3), "z": round(self.z, 3),
                    "heading_deg": round(math.degrees(self.heading), 1),
                    "battery_v": round(self.battery_v, 2), "led": self.led,
                    "gpio": self.gpio, "servos": self.servos, "gcs_lost": self.gcs_lost,
                    "preflight_ok": self.preflight_ok,
                    "tags": {str(k): v for k, v in self.tags.items()},
                    "pending": self.pending[3] if self.pending else None,
                    "log": self.log[-25:]}


class Link:
    """What one client's Wi-Fi link holds: a FIFO (service replies and queue_length=0
    topics: every message kept) and a newest-only slot per queue_length>=1 topic."""

    def __init__(self):
        self.fifo = []
        self.slots = {}
        self.budget = 0.0      # bytes the Wi-Fi may send right now (see _writer)
        self.wake = asyncio.Event()

    def put(self, text, topic=None):
        if topic is None:
            self.fifo.append(text)
        else:
            self.slots[topic] = text
        self.wake.set()

    def take(self):
        if self.fifo:
            return self.fifo.pop(0)
        if self.slots:
            return self.slots.pop(next(iter(self.slots)))
        return None


SERVERS = []           # running RosbridgeServers (the QGC /wifi button reaches them here)


class RosbridgeServer:
    def __init__(self, vehicle, host="127.0.0.1", port=9090):
        self.v, self.host, self.port = vehicle, host, port
        self.clients = {}      # ws -> {topic: (min_interval, last_sent, queue_length, ready_at)}
        self.links = {}        # ws -> Link
        self.subscribes = {}   # topic -> how many times a client subscribed (tests count these)
        self.server = None
        self.wifi_kbps = float(os.environ.get("DEXI_SIM_WIFI_KBPS", "0"))   # 0 = unlimited
        self.frames = make_camera_frames()
        SERVERS.append(self)

    async def _writer(self, ws, link):
        """Drains one client's link at the Wi-Fi speed."""
        while True:
            text = link.take()
            if text is None:
                link.wake.clear()
                await link.wake.wait()
                continue
            # the message is "on the air" for as long as it takes at the CURRENT speed and
            # only arrives at the end of that - like real Wi-Fi. Bytes are paid from a
            # budget that fills at the link speed (measured, so Windows' coarse sleeps
            # don't matter and small messages cost almost nothing); the speed is re-read
            # every 20 ms, so a test can drop the Wi-Fi to ~0 mid-picture and bring it back.
            need = len(text)
            if self.wifi_kbps > 0:             # no saved-up budget beyond 50 ms of the speed now
                link.budget = min(link.budget, self.wifi_kbps * 1000 / 8 * 0.05)
            while self.wifi_kbps > 0 and link.budget < need:
                t0 = time.monotonic()
                await asyncio.sleep(0.02)
                rate = self.wifi_kbps * 1000 / 8
                link.budget = min(link.budget + rate * (time.monotonic() - t0),
                                  max(need, rate * 0.05))      # no big bursts after idling
            link.budget = max(0.0, link.budget - need) if self.wifi_kbps > 0 else 0.0
            try:
                await ws.send(text)
            except websockets.ConnectionClosed:
                return

    async def handler(self, ws):
        self.clients[ws] = {}
        self.links[ws] = link = Link()
        writer = asyncio.create_task(self._writer(ws, link))
        try:
            async for raw in ws:
                try:
                    await self.dispatch(ws, json.loads(raw))
                except Exception as exc:  # a bad client message must not kill the sim
                    self.v.note(f"bad rosbridge message ({exc}): {str(raw)[:120]}")
        except websockets.ConnectionClosed:
            pass
        finally:
            self.clients.pop(ws, None)
            self.links.pop(ws, None)
            writer.cancel()

    async def dispatch(self, ws, m):
        op = m.get("op")
        if op == "subscribe":
            # a new subscription takes SUB_SETUP_S before its first message: on the real drone
            # rosbridge creates a fresh ROS subscriber that has to find the publisher first
            topic = m["topic"]
            self.subscribes[topic] = self.subscribes.get(topic, 0) + 1
            self.clients[ws][topic] = (float(m.get("throttle_rate", 0)) / 1000.0,
                                       0.0,
                                       int(m.get("queue_length", 0) or 0),
                                       time.time() + SUB_SETUP_S)
        elif op == "unsubscribe":
            self.clients[ws].pop(m.get("topic"), None)
        elif op == "publish":
            topic, msg = m.get("topic"), m.get("msg") or {}
            if topic == "/fmu/in/vehicle_command":
                self.v.vehicle_command(msg)
            elif topic == "/fmu/in/trajectory_setpoint":
                self.v.trajectory_setpoint(msg)
            elif topic == "/dexi/offboard_manager":
                if msg.get("command") == "stop_velocity":
                    self.v.execute({"command": "stop_velocity"}, lambda ok, m, secs: None)
                if msg.get("command") == "land":
                    self.v.execute({"command": "land", "timeout": 60.0},
                                   lambda ok, m, secs: None)
        elif op == "call_service":
            asyncio.create_task(self.service(ws, m))

    async def service(self, ws, m):
        name, args, sid = m.get("service"), m.get("args") or {}, m.get("id")
        loop = asyncio.get_running_loop()

        def reply(values, ok=True):
            out = {"op": "service_response", "service": name, "values": values, "result": ok}
            if sid is not None:
                out["id"] = sid
            asyncio.run_coroutine_threadsafe(self._send(ws, out), loop)

        if name == "/rosapi/topic_type":
            return reply({"type": TOPIC_TYPES.get(args.get("topic"), "")})
        if name == "/rosapi/get_time":
            now = time.time()
            return reply({"time": {"sec": int(now), "nanosec": int((now % 1) * 1e9)}})
        if name in ("/dexi/flight/command", "/dexi/execute_blockly_command"):
            self.v.execute(args, lambda ok, msg, secs: reply(
                {"success": ok, "message": msg, "execution_time": secs}))
            return
        if name == "/dexi/led_service/set_led_ring_color":
            self.v.led = str(args.get("color"))
            self.v.note(f"LED ring -> {self.v.led}")
            return reply({"success": True, "message": "ok"})
        if name == "/dexi/servo_control":
            # like the real drone: 0-180 accepted, anything else refused with its message
            angle = int(args.get("angle", -1))
            if not 0 <= angle <= 180:
                return reply({"success": False,
                              "message": "Invalid angle. Must be between 0 and 180 degrees"})
            self.v.servos[str(args.get("pin"))] = angle
            self.v.note(f"servo {args.get('pin')} -> {angle} deg")
            return reply({"success": True, "message": "Servo position updated successfully"})
        if name == "/dexi/gpio_writer_service/write_gpio":
            self.v.gpio[str(args.get("pin"))] = bool(args.get("state"))
            self.v.note(f"GPIO {args.get('pin')} -> {bool(args.get('state'))}")
            return reply({"success": True, "message": "ok"})
        self.v.note(f"unknown service {name}")
        reply({"success": False, "message": f"service {name} not available"}, ok=False)

    async def _send(self, ws, obj):
        link = self.links.get(ws)
        if link is not None:
            link.put(json.dumps(obj))

    async def publish(self, topic, msg):
        now = time.time()
        text = None
        for ws, subs in list(self.clients.items()):
            sub = subs.get(topic)
            link = self.links.get(ws)
            if sub is None or link is None or now < sub[3] or now - sub[1] < sub[0]:
                continue
            subs[topic] = (sub[0], now, sub[2], sub[3])
            text = text or json.dumps({"op": "publish", "topic": topic, "msg": msg})
            link.put(text, topic if sub[2] >= 1 else None)

    def camera_wanted(self):
        return any(CAMERA_TOPIC in subs for subs in self.clients.values())

    async def camera(self):
        n = 0
        while True:
            await asyncio.sleep(1.0 / CAMERA_HZ)
            if not self.camera_wanted():
                continue
            now = time.time()
            n += 1
            await self.publish(CAMERA_TOPIC, {
                "header": {"stamp": {"sec": int(now), "nanosec": int((now % 1) * 1e9)},
                           "frame_id": "cam0"},
                "format": "jpeg", "data": self.frames[n % len(self.frames)]})

    async def physics_and_telemetry(self):
        v, n, last = self.v, 0, time.time()
        while True:
            await asyncio.sleep(TICK)
            now = time.time()
            v.step(now - last)
            last = now
            n += 1
            with v.lock:
                status, pos = v.vehicle_status(), v.local_position()
                odom = {"position": [v.x, v.y, v.z]}
                att = {"q": [math.cos(v.heading / 2), 0.0, 0.0, math.sin(v.heading / 2)]}
                batt = {"data": json.dumps({"voltage_v": v.battery_v,
                                            "time_remaining_s": int((v.battery_v - 9.0) * 600)})}
                glob = {"alt": -v.z, "lat": 0.0, "lon": 0.0}
                tags = v.detections()
            await self.publish("/fmu/out/vehicle_status", status)
            await self.publish("/fmu/out/vehicle_local_position", pos)
            await self.publish("/fmu/out/vehicle_odometry", odom)
            await self.publish("/fmu/out/vehicle_attitude", att)
            await self.publish("/apriltag_detections", tags)
            if n % 10 == 0:
                await self.publish("/fmu/out/battery_status", batt)
                await self.publish("/fmu/out/vehicle_global_position", glob)
                await self.publish("/yolo_detections", {"detections": []})

    async def run(self, ready=None):
        async with websockets.serve(self.handler, self.host, self.port):
            self.v.note(f"rosbridge listening on ws://{self.host}:{self.port}")
            if ready:
                ready.set()
            asyncio.create_task(self.camera())
            await self.physics_and_telemetry()


QGC_PAGE = """<!doctype html><title>Virtual QGroundControl</title>
<style>body{font:14px system-ui;margin:10px;background:#fafafa}button{margin:3px;padding:6px 12px}
pre{background:#111;color:#9f9;padding:8px;height:260px;overflow:auto}</style>
<h3>Virtual QGroundControl <small>(DEXI simulator)</small></h3>
<div id=s></div>
<button onclick="p('arm')">Arm</button><button onclick="p('disarm')">Disarm</button>
<button onclick="p('force_disarm')">Force disarm</button>
<button onclick="p('gcs_lost')">FAULT TEST: toggle GCS link lost (blocks flight)</button>
<button onclick="p('preflight')">FAULT TEST: toggle preflight fail (blocks arming)</button>
<button onclick="p('reset')">Reset vehicle</button>
<pre id=l></pre>
<script>function p(a){fetch('/'+a,{method:'POST'})}
setInterval(async()=>{const j=await (await fetch('/state')).json();
s.textContent=`armed=${j.armed} nav=${j.nav_state} NED=(${j.x}, ${j.y}, ${j.z}) hdg=${j.heading_deg} `+
`batt=${j.battery_v}V led=${j.led} gpio=${JSON.stringify(j.gpio)} gcs_lost=${j.gcs_lost} preflight_ok=${j.preflight_ok} cmd=${j.pending}`;
l.textContent=j.log.join('\\n');},500)</script>"""


def make_http(vehicle, host, port):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, body, ctype="application/json", code=200):
            data = body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == "/state":
                self._send(json.dumps(vehicle.snapshot()))
            else:
                self._send(QGC_PAGE, "text/html")

        def do_POST(self):
            v, a = vehicle, self.path.strip("/")
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(length) or b"{}") if length else {}
            with v.lock:
                if a == "arm":
                    v.arm(True)
                elif a == "disarm":
                    v.arm(False)
                elif a == "force_disarm":
                    v.arm(False, force=True)
                elif a == "gcs_lost":
                    v.gcs_lost = body.get("value", not v.gcs_lost)
                elif a == "preflight":
                    v.preflight_ok = body.get("value", not v.preflight_ok)
                elif a == "tag":
                    v.tags[int(body["id"])] = (float(body["x"]), float(body["y"]))
                elif a == "wifi":
                    for srv in SERVERS:
                        srv.wifi_kbps = float(body.get("kbps", 0))
                    v.note(f"Wi-Fi limit -> {body.get('kbps', 0)} kbit/s (0 = unlimited)")
                elif a == "reset":
                    v.__init__()
                else:
                    return self._send("{}", code=404)
            self._send(json.dumps(v.snapshot()))

    srv = ThreadingHTTPServer((host, port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def start_in_thread(host="127.0.0.1", rosbridge_port=9090, qgc_port=9091):
    """Start the sim in a background thread (used by the test runner). Returns (vehicle, stop)."""
    vehicle = Vehicle()
    ready = threading.Event()
    state = {}

    def runner():
        loop = asyncio.new_event_loop()
        state["loop"] = loop
        server = RosbridgeServer(vehicle, host, rosbridge_port)
        state["task"] = loop.create_task(server.run(ready))
        try:
            loop.run_until_complete(state["task"])
        except asyncio.CancelledError:
            pass

    http = make_http(vehicle, host, qgc_port)
    t = threading.Thread(target=runner, daemon=True)
    t.start()
    if not ready.wait(10):
        raise RuntimeError("simulator did not start")

    def stop():
        state["loop"].call_soon_threadsafe(state["task"].cancel)
        http.shutdown()
    return vehicle, stop


def main():
    host = os.environ.get("DEXI_SIM_HOST", "127.0.0.1")
    vehicle = Vehicle()
    make_http(vehicle, host, int(os.environ.get("DEXI_SIM_QGC_PORT", "9091")))
    print(f"[sim] virtual QGroundControl on http://{host}:{os.environ.get('DEXI_SIM_QGC_PORT', '9091')}/")
    try:
        asyncio.run(RosbridgeServer(vehicle, host, int(os.environ.get("DEXI_SIM_PORT", "9090"))).run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
