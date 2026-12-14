# navigation_pkg

State estimation, distance estimation, local mapping, and path execution package.

## Nodes

### 1. `distance_fusion_node` (`src/distance_fusion_node.cpp`)
- **Subscribes:** `/tracked_objects` (`drone_interfaces::msg::TrackedObjects`), `/odom` (`nav_msgs::msg::Odometry`), `/imu/data` (`sensor_msgs::msg::Imu`), `/camera/front/camera_info` (`sensor_msgs::msg::CameraInfo`)
- **Publishes:** `/tracked_objects_enriched` (`drone_interfaces::msg::TrackedObjects`)
- **Behavior:** Computes pinhole distances (`500/h` for `person`, `1040/h` for `pillar`) and lower-FOV-safe floor-contact IPM (`fy=554.3` on `640x480`, rejecting `y_bot <= horizon_y + 24` as `25.0 m` and bounding bottom-clipped `y_bot >= img_h - 14` walls cleanly to `<= 3.2 m` instead of `5.8 m`).
- **Parameters:** `distance_k` (`500.0`), `min_distance` (`0.2` m), `velocity_scale` (`0.02`)

### 2. `state_estimator` (`src/state_estimator.cpp`)
- **Subscribes:** `/odom` (`SensorDataQoS`), `/visual_odom`, `/imu/data` (`SensorDataQoS`), `/gps/fix`
- **Publishes:** `/local_pose` (`nav_msgs::msg::Odometry`, 50 Hz, preserving full 3D roll/pitch alongside aligned ENU yaw)
- **Parameters:** `vo_blend_alpha` (`0.3`)

### 3. `local_map_builder` (`src/local_map_builder.cpp`)
- **Subscribes:** `/world_model` (`drone_interfaces::msg::WorldObjects`), `/local_pose` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/local_map` (`nav_msgs::msg::OccupancyGrid`)
- **Parameters:** `map_size` (`40`), `resolution` (`0.5` m/cell)

### 4. `path_executor` (`src/path_executor.cpp`)
- **Subscribes:** `/local_pose`, `/planned_path` (`nav_msgs::msg::Path`), `/safe_waypoint` (`geometry_msgs::msg::PointStamped`)
- **Publishes:** `/executor/cmd_vel` (`geometry_msgs::msg::TwistStamped`, 20 Hz)
- **Parameters:** `waypoint_tolerance` (`0.3` m), `kp` (`1.0`), `max_speed` (`1.2` m/s)

## Build & Run

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces navigation_pkg
source install/setup.bash
ros2 run navigation_pkg state_estimator
ros2 run navigation_pkg distance_fusion_node
ros2 run navigation_pkg local_map_builder
ros2 run navigation_pkg path_executor
```
