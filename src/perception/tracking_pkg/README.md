# tracking_pkg

Version 3 object tracking and collision prediction package.

## Nodes

### 1. `tracker_node` (`src/tracker_node.cpp`)
- **Subscribes:** `/detections` (`drone_interfaces::msg::Detections`)
- **Publishes:** `/tracked_objects` (`drone_interfaces::msg::TrackedObjects`)
- **Behavior:** 2D Constant-Velocity Kalman Filter (`cx, cy, vx, vy`) paired with Hungarian (`Kuhn-Munkres`) optimal bipartite assignment for stable object IDs and smooth pixel velocities.
- **Parameters:**
  - `max_match_distance` (default: `80.0` px) — gating distance adjusted by object bounding-box scale to associate a detection with an existing track of the same `label`.
  - `max_track_age` (default: `1.5` s) — time before an unseen track is pruned.

### 2. `collision_predictor` (`src/collision_predictor.cpp`)
- **Subscribes:** `/tracked_objects` (`drone_interfaces::msg::TrackedObjects`), `/world_model` (`drone_interfaces::msg::WorldObjects`), `/flow_status` (`drone_interfaces::msg::FlowStatus`), `/odom` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/collision_warning` (`std_msgs::msg::Bool`)
- **Behavior:** Fuses 2D bounding-box expansion looming, 3D Closest Point of Approach (CPA) on world objects, and optical-flow center TTC (`< 1.8 s`).
- **Parameters:**
  - `growth_rate_threshold` (default: `0.35` /s) — relative bounding-box area growth rate threshold to flag an approaching object.
  - `min_area` (default: `2500.0` px²) — minimum bounding-box area before flagging collision risk.

## Build & Run

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces tracking_pkg
source install/setup.bash
ros2 run tracking_pkg tracker_node
ros2 run tracking_pkg collision_predictor
```
