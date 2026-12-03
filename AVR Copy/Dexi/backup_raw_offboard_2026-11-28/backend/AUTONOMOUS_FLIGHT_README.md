# Autonomous Flight Controller - Setup and Usage Guide

## Overview

The Autonomous Flight Controller enables fully autonomous flight for the DEXI-10 drone. When enabled via the dashboard, it triggers on arming and performs:
1. Automatic takeoff to configured altitude
2. Altitude verification and hold
3. Forward flight with AprilTag scanning
4. Automatic landing
5. Handover to manual RC control

## Prerequisites

### Hardware
- DEXI-10 drone with PX4 flight stack
- RC transmitter (as safety backup)
- Under-slung camera for AprilTag detection
- GPS receiver (for takeoff positioning)

### Software
- PX4 Autopilot running on flight controller
- ROS2 bridge connection (roslibpy)
- AprilTag detector node publishing to `/apriltag_detections`
- DEXI dashboard running

## Installation

The autonomous flight controller is already integrated into the DEXI backend. No additional installation required.

## Configuration

### Environment Variables

Set the ROS2 bridge connection before starting the dashboard:

```bash
# For hardware (replace with your PX4 IP)
ROS2_WEBSOCKET_URL=ws://192.168.4.1:9090 python main.py

# For simulation (PX4 SITL)
ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090 python main.py
```

### Flight Parameters

Configure via dashboard UI:

- **Takeoff Altitude**: 1.0m - 10.0m (default: 3.0m)
- **Forward Duration**: 1.0s - 30.0s (default: 5.0s)
- **Forward Velocity**: 1.0 m/s (hardcoded in config, can be modified in code)

## Usage

### Step 1: Start the Dashboard

```bash
cd AVR-2026-/Dexi/backend
python main.py
```

The dashboard will open in your browser at `http://127.0.0.1:1881/`

### Step 2: Enable Autonomous Mode

1. Navigate to "Autonomous Flight Controller" section
2. Click "Enable Autonomous Mode" checkbox
3. State should change from "DISABLED" to "IDLE"

### Step 3: Configure Parameters (Optional)

- Adjust takeoff altitude using the slider (default: 3.0m)
- Adjust forward flight duration (default: 5.0s)

### Step 4: Arm the Drone

Use your RC transmitter or the PX4 Arm/Takeoff/Land section to arm the drone.

**Important**: Keep RC transmitter ready to take over at any time!

### Step 5: Autonomous Sequence

Once armed, the autonomous sequence will automatically:

1. **TAKEOFF**: Climb to configured altitude (default 3.0m)
2. **ALTITUDE_HOLD**: Brief hold to verify altitude stability
3. **FORWARD_FLIGHT**: Fly forward at 1.0 m/s for configured duration
   - Logs any AprilTags detected during flight
   - Displays detected tag IDs in dashboard
4. **LANDING**: Initiates landing sequence
5. **HANDOVER**: Releases offboard control, returns to manual RC
6. **COMPLETE**: Mission finished, ready for next run

### Step 6: Manual Abort (Emergency)

At any time during the autonomous sequence, click "Abort Autonomous Flight" to:
- Stop offboard control
- Release control back to manual RC
- Reset mission state

## Safety Features

### Explicit User Consent
- Autonomous mode is **disabled by default**
- Requires explicit dashboard toggle to activate
- Will not trigger accidentally

### Fail-Safes
- **Disarm detection**: If drone is disarmed during flight, mission aborts
- **Takeoff timeout**: 30-second timeout on takeoff, aborts if altitude not reached
- **Altitude verification**: Waits for altitude within tolerance before forward flight
- **Manual abort**: Always available via dashboard button

### RC Backup
- RC transmitter remains active throughout
- Can take over immediately by switching flight modes
- Recommended to keep hands on RC during autonomous flight

## State Machine

```
DISABLED → IDLE → ARMING_DETECTED → TAKEOFF → ALTITUDE_HOLD → FORWARD_FLIGHT → LANDING → HANDOVER → COMPLETE → IDLE
    ↓         ↓           ↓              ↓          ↓               ↓           ↓          ↓           ↓
    └─────────┴───────────┴──────────────┴──────────┴───────────────┴───────────┴───────────┴───────────┴→ ABORTED
```

## Testing

### Simulation Testing (Recommended First)

1. Set up PX4 SITL (Software In The Loop) simulation
2. Connect with: `ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090 python main.py`
3. Test autonomous sequence in Gazebo before real hardware

### Hardware Testing

1. Test in open, safe area
2. Ensure RC transmitter is configured and ready
3. Start with low altitude (1.0m) and short duration (2.0s)
4. Have safety equipment ready
5. Never test indoors or near obstacles

## Troubleshooting

### "No GPS position available for takeoff"
- Ensure GPS receiver is connected and has fix
- Check that `/fmu/out/vehicle_global_position` is publishing
- Wait for GPS lock before arming

### "Takeoff timeout"
- Drone may not be receiving takeoff command
- Check PX4 logs for pre-flight checks
- Ensure drone is in a mode that accepts offboard commands

### Autonomous mode not triggering on arming
- Verify "Enable Autonomous Mode" checkbox is checked
- Check that state is "IDLE" (not "DISABLED")
- Ensure `/fmu/out/vehicle_status` is publishing arming_state

### Forward flight not starting
- Check that altitude was reached (monitor dashboard state)
- Verify offboard mode is active (nav_state == 14)
- Check for PX4 pre-arm/pre-flight warnings

## Advanced Configuration

To modify hardcoded parameters, edit `flows/autonomous_flight_controller.py`:

```python
@dataclass
class AutonomousConfig:
    forward_duration_sec: float = 5.0
    forward_velocity_m_s: float = 1.0  # Change this for different speed
    takeoff_altitude_m: float = 3.0
    altitude_tolerance_m: float = 0.5   # Tighter for more precise altitude
    debug_logging: bool = True
```

## Integration with Existing Features

The autonomous controller is designed to work alongside existing DEXI features:

- **AprilTag Scanner**: Continues to run independently, autonomous controller only logs detections
- **Manual Flight**: PX4 Arm/Takeoff/Land and PX4 Raw Offboard remain fully functional
- **Flash LED Controller**: Can be used independently or alongside autonomous flight
- **AprilTag Autonomous Mission**: Separate dry-run mission, does not interfere

## Support

For issues or questions:
1. Check terminal logs for detailed state transitions
2. Verify ROS2 bridge connection
3. Check PX4 logs for flight controller errors
4. Review this documentation for common issues

## License

Part of the HPISDRobotics project. See main repository for license information.
