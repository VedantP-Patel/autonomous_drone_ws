# vision_pkg

Dual-monocular RGB perception pipeline for both Gazebo Sim (`gazebo_color_mode:=true`) and real Raspberry Pi 4B / Pixhawk 6C Mini hardware (`gazebo_color_mode:=false`, zero LiDAR).

## Nodes

### 1. `front_flow_node` (`src/front_flow_node.cpp`)
- **Subscribes:** `/camera/front/image_raw`, `/camera/front/camera_info`, `/imu/data`, `/odom`
- **Publishes:** `/flow_status` (`drone_interfaces::msg::FlowStatus`), `/flow_mono_scan` (`drone_interfaces::msg::MonoScan`, 24 rays)
- **Behavior:** Computes `CameraInfo`-scaled `320x240` PyrLK sparse optical flow with 3-axis rotational derotation, velocity-shifted Focus of Expansion (FOE), TTC sectors, bilateral steering bias, IQR-gated `/flow_mono_scan`, and center-ROI Laplacian `texture_dropout` caution on uniform close walls.

### 2. `downward_vision_node` (`src/downward_vision_node.cpp`)
- **Subscribes:** `/camera/downward/image_raw`, `/camera/downward/camera_info`, `/imu/data`, `/odom`
- **Publishes:** `/visual_odom` (`nav_msgs::msg::Odometry`), `/landing_target` (`geometry_msgs::msg::PointStamped`)
- **Behavior:** `CameraInfo`-scaled MAD-filtered downward optical flow velocity (`twist.covariance` quality-weighted) scaled by barometer or fresh ArUco `est_alt` + `DICT_4X4_50` ArUco `ID=0` precision landing alignment.

### 3. `detector_node` (`src/detector_node.cpp`)
- **Subscribes:** `/camera/front/image_raw`, `/camera/front/camera_info`, `/imu/data`, `/odom`, `/flow_mono_scan`
- **Publishes:** `/detections` (`drone_interfaces::msg::Detections`), `/mono_scan` (`drone_interfaces::msg::MonoScan`, 24 rays at `10 Hz`)
- **Behavior:** Undistorts real-lens frames via `CameraInfo` (`cv::initUndistortRectifyMap`), runs rolling-baseline floor-seam segmentation alongside `YOLO11n` / optional `Depth` ONNX / `gazebo_color_mode` (with vertical contour/continuity gap prevention), and builds `/mono_scan` with lower-FOV clipping awareness so `10 m` tall walls never falsely clear `< 2.5 m` cells or emit fake `0.85 m` stops at range.
- **Parameters:** `detection_fps` (`10.0`), `model_path` (optional `YOLO11n` `.onnx`), `depth_model_path` (optional `MiDaS`/`Depth-Anything` `.onnx` scaled online), `gazebo_color_mode` (`true` in Gazebo, `false` on real hardware).

### 4. `obstacle_manager` (`src/obstacle_manager.cpp`)
- **Subscribes:** `/tracked_objects_enriched`
- **Publishes:** `/obstacle_detected` (`std_msgs::msg::Bool`)
- **Behavior:** Debounces close tracks (`0 < dist <= 2.2m`, `hits >= 2`) for `"person"`, `"car"`, `"bicycle"`, `"pillar"`, `"wall"`, and `"unknown_obstacle"`.

### 5. `camera_node` (`src/camera_node.cpp`)
- Stub synthetic camera publisher enabled only when `use_stub_camera:=true`.
