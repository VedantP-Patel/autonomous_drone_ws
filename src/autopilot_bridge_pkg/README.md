# autopilot_bridge_pkg

Hardware Abstraction Layer (HAL) translating ROS 2 `autonomous_drone_ws` commands, visual odometry, landing targets, and monocular pseudo-scans to **Holybro Pixhawk 6C Mini** firmware stacks.

## Nodes

### 1. `ardupilot_mavros_bridge` (`src/ardupilot_mavros_bridge.cpp`)
- **Subscribes:** `/cmd_vel` (Body FLU), `/odom`, `/landing_target`, `/visual_odom`, `/mono_scan`, `/mavros/extended_state`
- **Publishes:** `/mavros/setpoint_velocity/cmd_vel` (World ENU at 20 Hz), `/mavros/landing_target/raw`, `/mavros/vision_pose/pose`, `/mavros/obstacle/send` (`sensor_msgs/LaserScan` → `MAVLink OBSTACLE_DISTANCE`), `/land_detected`
- **Configs:** `config/mavros_6c_mini.yaml` (enables `obstacle_distance` plugin), `config/ardupilot_6c_mini.param` (`PRX1_TYPE,2`, `EK3_SRC1_POSXY,6` VIO support)

### 2. `px4_offboard_bridge` (`src/px4_offboard_bridge.cpp`)
- *(Built automatically when `px4_msgs` is available in the workspace)*
- **Subscribes:** `/cmd_vel` (Body FLU), `/landing_target`, `/visual_odom`, `/fmu/out/vehicle_odometry`, `/fmu/out/vehicle_land_detected`
- **Publishes:** `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint` (NED), `/fmu/in/landing_target_pose`, `/fmu/in/vehicle_visual_odometry` (when `relay_visual_odom:=true`), `/odom`, `/land_detected`
