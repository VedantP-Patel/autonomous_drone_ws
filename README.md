# autonomous_drone_ws

ROS 2 C++ (`rclcpp`) workspace for an autonomous drone stack spanning mission control & safety (V1), vision & obstacle avoidance (V2), and multi-frame object tracking & collision prediction (V3).

## Workspace Structure

```text
autonomous_drone_ws/
├── README.md                 # Workspace overview, build & run guide
├── build/                    # colcon build artifacts (generated)
├── install/                  # colcon install space & setup scripts (generated)
├── log/                      # colcon build/test logs (generated)
└── src/
    ├── drone_interfaces/     # Custom ROS 2 messages (Detection, Detections, TrackedObject, TrackedObjects)
    ├── mission_pkg/          # isdc_autonomy: mission controller, safety watchdog, mock_drone, Gazebo world
    ├── vision_pkg/           # V2 perception: camera_node, detector_node, obstacle_manager, vision.launch.py
    ├── tracking_pkg/         # V3 tracking: tracker_node, collision_predictor
    ├── navigation_pkg/       # V4 distance & threat: distance_fusion_node
    ├── planning_pkg/         # V5 planning: behavior_manager, avoidance_planner, path_planner
    ├── world_model_pkg/      # Persistent object memory (world_model_node)
    ├── launch_pkg/           # Top-level launch files (autonomy.launch.py, simulation.launch.py)
    └── system_tests/         # End-to-end scenario test nodes
```

## Packages

| Package | Description | Executables | Documentation |
| :--- | :--- | :--- | :--- |
| **`drone_interfaces`** | Custom `.msg` definitions for detections and tracked objects. | — | [src/drone_interfaces/README.md](src/drone_interfaces/README.md) |
| **`isdc_autonomy`** (`mission_pkg`) | Mission state machine (`TAKEOFF`, `FLY_TO_WAYPOINT`, `HOVER`, `AVOID_OBSTACLE`, `RETURN_HOME`, `LAND`), battery & odometry watchdogs, `mock_drone`, and `mars_arena.sdf`. | `mission_controller`, `mock_drone` | [src/mission_pkg/README.md](src/mission_pkg/README.md) |
| **`vision_pkg`** | V2 perception pipeline: 30 FPS camera publisher (`640x480`), 5 FPS detector node, and `obstacle_manager` consuming `/tracked_objects` to publish `/obstacle_detected`. | `camera_node`, `detector_node`, `obstacle_manager` | [src/vision_pkg/README.md](src/vision_pkg/README.md) |
| **`tracking_pkg`** | V3 object tracker (`tracker_node`) assigning persistent `track_id`s on `/tracked_objects`, and `collision_predictor` publishing `/collision_warning`. | `tracker_node`, `collision_predictor` | [src/tracking_pkg/README.md](src/tracking_pkg/README.md) |
| **`navigation_pkg`** | V4 distance estimator & threat scorer (`distance_fusion_node`) enriching `/tracked_objects` into `/tracked_objects_enriched`. | `distance_fusion_node` | [src/navigation_pkg/README.md](src/navigation_pkg/README.md) |
| **`planning_pkg`** | V5 decision & planning (`behavior_manager`, `avoidance_planner`, `path_planner`) generating behavior decisions and temporary safe waypoints. | `behavior_manager`, `avoidance_planner`, `path_planner` | [src/planning_pkg/README.md](src/planning_pkg/README.md) |
| **`world_model_pkg`** | Persistent object memory (`world_model_node`) maintaining `/world_objects` with TTL expiration. | `world_model_node` | [src/world_model_pkg/README.md](src/world_model_pkg/README.md) |
| **`launch_pkg`** | Top-level launch package (`autonomy.launch.py`, `simulation.launch.py`) starting the full V1–V5 stack. | — | [src/launch_pkg/README.md](src/launch_pkg/README.md) |
| **`system_tests`** | Integration test nodes for mission, obstacle, battery, and odometry failsafe scenarios. | `mission_test`, `obstacle_test`, `battery_test`, `failsafe_test` | [src/system_tests/README.md](src/system_tests/README.md) |

## Architecture Overview

```text
Camera ──> camera_node ──(/camera/image_raw, 30 Hz)──> detector_node (5 Hz)
                                                               │
                                                          (/detections)
                                                               ▼
                                                         tracker_node
                                                               │
                                                       (/tracked_objects)
                                                               │
                        ┌──────────────────────────────────────┴──────────────────────────────────────┐
                        ▼                                                                             ▼
                obstacle_manager                                                              collision_predictor
             (/obstacle_detected)                                                            (/collision_warning)
                        │                                                                             │
                        └──────────────────────────────────────┬──────────────────────────────────────┘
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
   colcon build
   ```

3. **Source the workspace overlay:**
   ```bash
   source ~/autonomous_drone_ws/install/setup.bash
   ```

## Quick Start

### Launch Full Simulation (Mock Drone)
```bash
ros2 launch launch_pkg simulation.launch.py
```

### Launch Gazebo Sim (`mars_arena.sdf` + `ros_gz_bridge` + Autonomy)
```bash
ros2 launch launch_pkg gazebo.launch.py
```

### Launch Vision Pipeline
```bash
ros2 launch vision_pkg vision.launch.py
```

### Run Object Tracker & Collision Predictor
```bash
ros2 run tracking_pkg tracker_node
ros2 run tracking_pkg collision_predictor
```
