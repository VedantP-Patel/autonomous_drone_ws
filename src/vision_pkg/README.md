# vision_pkg

Dual-monocular RGB perception pipeline for both Gazebo Sim (`gazebo_color_mode:=true`) and real Raspberry Pi 4B / Pixhawk 6C Mini hardware (`gazebo_color_mode:=false`, zero LiDAR).

## Nodes

### 1. `front_flow_node` (`src/front_flow_node.cpp`)
- **Subscribes:** `/camera/front/image_raw`, `/imu/data`, `/odom`
- **Publishes:** `/flow_status` (`drone_interfaces::msg::FlowStatus`), `/flow_mono_scan` (`drone_interfaces::msg::MonoScan`, 24 rays)
- **Behavior:** Computes `320x240` PyrLK sparse optical flow with 3-axis rotational derotation, velocity-shifted Focus of Expansion (FOE), TTC sectors, bilateral steering bias, and motion-stereo range rays.

### 2. `downward_vision_node` (`src/downward_vision_node.cpp`)
- **Subscribes:** `/camera/downward/image_raw`, `/imu/data`, `/odom`
- **Publishes:** `/visual_odom` (`nav_msgs::msg::Odometry`), `/landing_target` (`geometry_msgs::msg::PointStamped`)
- **Behavior:** MAD-filtered downward optical flow velocity scaled by barometer altitude + `DICT_4X4_50` ArUco `ID=0` precision landing alignment.

### 3. `detector_node` (`src/detector_node.cpp`)
- **Subscribes:** `/camera/front/image_raw`, `/imu/data`, `/odom`, `/flow_mono_scan`
- **Publishes:** `/detections` (`drone_interfaces::msg::Detections`), `/mono_scan` (`drone_interfaces::msg::MonoScan`, 24 rays at `10 Hz`)
- **Parameters:** `detection_fps` (`10.0`), `model_path` (optional `YOLO11n` `.onnx`), `depth_model_path` (optional `MiDaS`/`Depth-Anything` `.onnx` scaled online), `gazebo_color_mode` (`true` in Gazebo, `false` on real hardware).

### 4. `obstacle_manager` (`src/obstacle_manager.cpp`)
- **Subscribes:** `/tracked_objects_enriched`
- **Publishes:** `/obstacle_detected` (`std_msgs::msg::Bool`)
- **Behavior:** Debounces close tracks (`0 < dist <= 2.2m`, `hits >= 2`) for `"person"`, `"car"`, `"bicycle"`, `"pillar"`, `"wall"`, and `"unknown_obstacle"`.

### 5. `camera_node` (`src/camera_node.cpp`)
- Stub synthetic camera publisher enabled only when `use_stub_camera:=true`.
