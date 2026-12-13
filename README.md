# autonomous_drone_ws

ROS 2 C++ (`rclcpp`) workspace for an autonomous drone stack spanning mission control & safety (V1), vision & obstacle avoidance (V2), and multi-frame object tracking (V3).

## Workspace Structure

```text
autonomous_drone_ws/
├── README.md                 # Workspace overview, build & run guide
├── build/                    # colcon build artifacts (generated)
├── install/                  # colcon install space & setup scripts (generated)
├── log/                      # colcon build/test logs (generated)
└── src/
    ├── cpp_pubsub/           # Minimal ROS 2 publisher/subscriber example
    ├── drone_interfaces/     # Custom ROS 2 messages (Detection, Detections, TrackedObject, TrackedObjects)
    ├── mission_pkg/          # isdc_autonomy: mission controller, safety watchdog, mock_drone, Gazebo world (Git repo)
    ├── vision_pkg/           # V2 perception: camera_node, detector_node, obstacle_manager, vision.launch.py
    └── tracking_pkg/         # V3 tracking: tracker_node (persistent track IDs on /tracked_objects)
```

## Packages

| Package | Description | Executables | Documentation |
| :--- | :--- | :--- | :--- |
| **`drone_interfaces`** | Custom `.msg` definitions for detections and tracked objects. | — | [src/drone_interfaces/README.md](src/drone_interfaces/README.md) |
| **`isdc_autonomy`** (`mission_pkg`) | Mission state machine (`TAKEOFF`, `FLY_TO_WAYPOINT`, `HOVER`, `AVOID_OBSTACLE`, `RETURN_HOME`, `LAND`), battery & odometry watchdogs, `mock_drone`, and `mars_arena.sdf`. | `mission_controller`, `mock_drone` | [src/mission_pkg/README.md](src/mission_pkg/README.md) |
| **`vision_pkg`** | V2 perception pipeline: 30 FPS camera publisher (`640x480`), 5 FPS detector node, and `obstacle_manager` publishing `/obstacle_detected`. | `camera_node`, `detector_node`, `obstacle_manager` | [src/vision_pkg/README.md](src/vision_pkg/README.md) |
| **`tracking_pkg`** | V3 object tracker assigning persistent `track_id`s across frames via nearest-centroid matching. | `tracker_node` | [src/tracking_pkg/README.md](src/tracking_pkg/README.md) |
| **`cpp_pubsub`** | Minimal `rclcpp` publisher/subscriber example on `chatter`. | `talker`, `listener` | [src/cpp_pubsub/README.md](src/cpp_pubsub/README.md) |

## Architecture Overview

```text
Camera ──> camera_node ──(/camera/image_raw, 30 Hz)──> detector_node (5 Hz)
                                                               │
                                                          (/detections)
                                                               │
                        ┌──────────────────────────────────────┴──────────────────────────────────────┐
                        ▼                                                                             ▼
                obstacle_manager                                                                tracker_node
             (/obstacle_detected)                                                            (/tracked_objects)
                        │
                        ▼
               mission_controller ──(/cmd_vel, 20 Hz)──> mock_drone / Flight Controller
                        ▲
          /odom, /battery, /return_home, /mission_abort
```

## Build

1. **Source ROS 2** (e.g., `/opt/ros/lyrical/setup.bash`):
   ```bash
   source /opt/ros/<distro>/setup.bash
   ```

2. **Build all packages:**
   ```bash
   cd ~/autonomous_drone_ws
   colcon build --packages-select drone_interfaces isdc_autonomy vision_pkg tracking_pkg
   ```

3. **Source the workspace overlay:**
   ```bash
   source ~/autonomous_drone_ws/install/setup.bash
   ```

## Quick Start

### Launch Mission Control + Mock Drone
```bash
ros2 launch isdc_autonomy mission.launch.py
```

### Launch Vision Pipeline
```bash
ros2 launch vision_pkg vision.launch.py
```

### Run Object Tracker
```bash
ros2 run tracking_pkg tracker_node
```
