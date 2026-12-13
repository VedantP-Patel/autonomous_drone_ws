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

### `TrackedObjects.msg`
Array of tracked objects published by `tracker_node`:
- `drone_interfaces/TrackedObject[] objects`

## Build

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces
```
