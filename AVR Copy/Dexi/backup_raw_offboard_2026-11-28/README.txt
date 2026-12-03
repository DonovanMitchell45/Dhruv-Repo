Retired 2026-11-28: the hand-rolled (AI-written) PX4 offboard code.

These files published PX4 topics directly (/fmu/in/vehicle_command,
/fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint) or wrapped the
DroneBlocks manager with invented gates. They were replaced by
backend/flows/dexi_flight.py, which only sends DroneBlocks' own offboard-manager
commands (/dexi/flight/command, and /dexi/offboard_manager for emergency land).
See ../README.md, "DEXI flight".

Nothing imports these files any more. They are kept only for reference; delete
this folder whenever you like.

  backend/flows/autonomous_flight_controller.py   raw /fmu/in hover controller + force-disarm E-stop
  backend/flows/px4_raw_offboard.py               raw heartbeat + setpoint threads
  backend/flows/px4_arm_takeoff_land.py           raw vehicle_command arm/takeoff/land
  backend/flows/dexi_offboard_manager_mission.py  old manager adapter (old service name, invented speed gate)
  backend/AUTONOMOUS_FLIGHT_README.md             docs for the raw controller
  backend/test_estop.py, test_autonomous_safety_gate.py, test_hover_drift.py,
  test_hover_stress.py, test_takeoff_height.py, test_dexi_offboard_manager_mission.py
                                                  tests of the code above
