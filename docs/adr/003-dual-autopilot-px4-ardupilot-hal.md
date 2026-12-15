# ADR-003: Dual Autopilot Hardware Abstraction Layer (ArduPilot MAVROS + PX4 uXRCE-DDS)

- **Status:** Accepted
- **Date:** 2026-12-14

## Context
Both **ArduPilot (`ArduCopter 4.5+`)** and **PX4 (`v1.14+`)** run on **Pixhawk 6C Mini**, but speak incompatible ROS 2 middleware (`mavros_msgs` vs `px4_msgs` over Micro XRCE-DDS) and different coordinate frames (ENU vs NED).

## Decision
Keep upper autonomy (`vision_pkg`, `tracking_pkg`, `navigation_pkg`, `world_model_pkg`, `planning_pkg`, `mission_pkg`) 100% autopilot-agnostic in standard REP-103 **ENU** (`/cmd_vel`, `/odom`, `/battery`) and isolate all FCU-specific translation in `src/hardware/autopilot_bridge_pkg/`:
- `ardupilot_mavros_bridge`: Guided-mode stream, MAVROS `TwistStamped`, `VISION_POSITION_ESTIMATE`, pre-arm/offboard timeouts.
- `px4_offboard_bridge`: ENU↔NED `Eigen`/quaternion transforms, `OffboardControlMode` + `TrajectorySetpoint` at 20 Hz, `VehicleCommand` arm/offboard triggers.
- Both bridges expose `/diagnostics` link & command-staleness telemetry via `diagnostic_updater`.

## Consequences
Switching flight firmware requires only changing the launch file (`ardupilot_pixhawk6c_mini.launch.py` vs `px4_pixhawk6c_mini.launch.py`) with zero changes to perception, planning, or mission code.
