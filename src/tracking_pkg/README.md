# tracking_pkg

Version 3 object tracking package for assigning persistent IDs to detections across frames.

## Nodes

### `tracker_node` (`src/tracker_node.cpp`)
- **Subscribes:** `/detections` (`drone_interfaces::msg::Detections`)
- **Publishes:** `/tracked_objects` (`drone_interfaces::msg::TrackedObjects`)
- **Parameters:**
  - `max_match_distance` (default: `80.0` px) — maximum centroid distance to associate a detection with an existing track of the same `label`.
  - `max_track_age` (default: `1.5` s) — time before an unseen track is pruned.

## Build & Run

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces tracking_pkg
source install/setup.bash
ros2 run tracking_pkg tracker_node
```
