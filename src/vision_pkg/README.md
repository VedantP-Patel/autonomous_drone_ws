# vision_pkg

Version 2 perception pipeline for the autonomous drone stack, designed for Raspberry Pi 4B/5 companion computers.

## Nodes

### 1. `camera_node` (`src/camera_node.cpp`)
- **Publishes:** `/camera/image_raw` (`sensor_msgs::msg::Image`, `rgb8`, ~30 Hz)
- **Parameters:**
  - `width` (default: `640`)
  - `height` (default: `480`)
  - `frame_id` (default: `"camera_link"`)

### 2. `detector_node` (`src/detector_node.cpp`)
- **Subscribes:** `/camera/image_raw` (`sensor_msgs::msg::Image`)
- **Publishes:** `/detections` (`drone_interfaces::msg::Detections`)
- **Parameters:**
  - `detection_fps` (default: `5.0`) — rate-limits detection inference while camera runs at 30 FPS.
- **Model:** `models/yolo11n.onnx`

### 3. `obstacle_manager` (`src/obstacle_manager.cpp`)
- **Subscribes:** `/tracked_objects` (`drone_interfaces::msg::TrackedObjects`)
- **Publishes:** `/obstacle_detected` (`std_msgs::msg::Bool`)
- **Parameters:**
  - `min_confidence` (default: `0.5`)
  - `min_track_hits` (default: `2`) — consecutive frames a tracked ID must be seen before triggering avoidance (reduces single-frame false detections).
- **Behavior:** Publishes `true` when any tracked object with `confidence >= min_confidence` and `hits >= min_track_hits` has label `"person"`, `"car"`, or `"bicycle"`.

## Build & Launch

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces vision_pkg
source install/setup.bash
ros2 launch vision_pkg vision.launch.py
```
