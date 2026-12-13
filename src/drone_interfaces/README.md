# drone_interfaces

Custom ROS 2 message definitions for the autonomous drone perception, tracking, and mission stack.

## Messages

### `Detection.msg`
Single object detection bounding box and timestamp:
- `int32 id`
- `string label`
- `float32 confidence`
- `int32 x`, `int32 y`, `int32 width`, `int32 height`
- `float32 center_x`, `float32 center_y`
- `float32 velocity_x`, `float32 velocity_y`
- `float32 estimated_distance`, `float32 threat_score`
- `builtin_interfaces/Time stamp`

### `Detections.msg`
Array of detections published by `detector_node`:
- `drone_interfaces/Detection[] detections`

### `TrackedObject.msg`
Tracked object with persistent `track_id`:
- `int32 track_id`
- `string label`
- `float32 confidence`
- `int32 x`, `int32 y`, `int32 width`, `int32 height`
- `float32 center_x`, `float32 center_y`
- `float32 velocity_x`, `float32 velocity_y`
- `float32 estimated_distance`, `float32 threat_score`

### `TrackedObjects.msg`
Array of tracked objects published by `tracker_node`:
- `drone_interfaces/TrackedObject[] objects`

### `WorldObject.msg`
World-frame object state published by `world_model_node`:
- `int32 track_id`, `string label`
- `float32 x_world`, `float32 y_world`, `float32 distance`
- `float32 velocity_x`, `float32 velocity_y`, `float32 threat_score`
- `builtin_interfaces/Time last_seen`

### `WorldObjects.msg`
Array of world-model objects:
- `drone_interfaces/WorldObject[] objects`

## Build

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces
```
