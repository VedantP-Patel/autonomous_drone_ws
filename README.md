# autonomous_drone_ws

ROS 2 C++ (`rclcpp`) autonomous drone stack featuring dual-monocular RGB perception (zero LiDAR, zero depth sensor), 24-ray optical-flow + ground-plane pseudo-LiDAR, Log-Odds Bayesian raycasting + Euclidean Signed Distance Field (ESDF), ESDF-weighted A\* + Uniform Cubic B-Spline trajectory smoothing, dual **PX4 (`uXRCE-DDS`)** / **ArduPilot (`MAVROS`)** hardware bridges for **Holybro Pixhawk 6C Mini + Raspberry Pi 4B (8 GB)**, and **ESP32 (`micro-ROS`)** peripheral firmware.

## Workspace Structure

```text
autonomous_drone_ws/
├── README.md                  # Workspace overview, V7 architecture, build & run guide
├── TEACHING_GUIDE.md          # Complete 5-stage study guide, math & ROS 2 plumbing
├── AI_TUTOR_PROMPT.md         # Line-by-line AI mentor prompt updated for V7
├── run_full_sim_test.py       # End-to-end simulation & HAL verification suite (Tests 1a–10c)
├── firmware/
│   └── esp32_microros/        # ESP32 LED, buzzer watchdog & PWM servo node
└── src/
    ├── drone_interfaces/      # Custom ROS 2 messages (Detection, TrackedObject, FlowStatus, MonoScan, WorldObject, MissionState)
    ├── mission_pkg/           # isdc_autonomy: mission controller, yaw gate, stall unstick, mock_drone, mars_arena.sdf + Part2.STL
    ├── vision_pkg/            # Perception: front_flow_node (3-axis FOE + 24-ray), downward_vision_node (flow + ArUco), detector_node, obstacle_manager
    ├── tracking_pkg/          # Kalman Filter + Hungarian tracker_node, 2D+CPA collision_predictor
    ├── navigation_pkg/        # distance_fusion_node, state_estimator, local_map_builder, path_executor
    ├── planning_pkg/          # ESDF-weighted A* + B-spline path_planner, costmap-validated behavior_manager & avoidance_planner
    ├── world_model_pkg/       # Persistent world_model_node + Log-Odds raycast / OpenCV ESDF / RViz Marker occupancy_manager
    ├── autopilot_bridge_pkg/  # Hardware HAL: px4_offboard_bridge (uXRCE-DDS) & ardupilot_mavros_bridge (MAVROS)
    ├── launch_pkg/            # Launch files (gazebo.launch.py, autonomy.launch.py, px4_autonomy.launch.py, ardupilot_autonomy.launch.py, simulation.launch.py) + drone_map.rviz
    └── system_tests/          # Integration scenario test executables
```

## Packages

| Package | Description | Executables | Documentation |
| :--- | :--- | :--- | :--- |
| **`drone_interfaces`** | Custom `.msg` definitions (`Detection`, `TrackedObject`, `FlowStatus`, `MonoScan`, `WorldObject`, `MissionState`). | — | [src/drone_interfaces/README.md](src/drone_interfaces/README.md) |
| **`isdc_autonomy`** (`mission_pkg`) | Mission FSM (`TAKEOFF`, `FLY_TO_WAYPOINT`, `HOVER`, `AVOID_OBSTACLE`, `RETURN_HOME`, `LAND`), Look-Where-You-Fly yaw gate, S-curve slew limiting, direct stall unstick pulse, battery/odom watchdogs, `mars_arena.sdf` + `Part2.STL`. | `mission_controller`, `mock_drone`, `twist_relay`, `moving_obstacle` | [src/mission_pkg/README.md](src/mission_pkg/README.md) |
| **`vision_pkg`** | Dual-monocular vision: `CameraInfo` undistortion + `320x240` 3-axis derotated + dynamic FOE + IQR-gated PyrLK flow (`/flow_status`, `/flow_mono_scan`), calibrated downward flow + `ArUco ID=0` (`/visual_odom`, `/landing_target`), `YOLO11n`/optional depth ONNX/floor-seam + `gazebo_color_mode` detector (`/detections`, pure-IPM 24-ray `/mono_scan`), `obstacle_manager`. | `camera_node`, `front_flow_node`, `downward_vision_node`, `detector_node`, `obstacle_manager` | [src/vision_pkg/README.md](src/vision_pkg/README.md) |
| **`tracking_pkg`** | 2D Constant-Velocity Kalman Filter + Hungarian tracker (`tracker_node`) and 2D expansion + 3D CPA `collision_predictor`. | `tracker_node`, `collision_predictor` | [src/tracking_pkg/README.md](src/tracking_pkg/README.md) |
| **`navigation_pkg`** | Pinhole + pure floor-contact IPM range & threat estimator (`distance_fusion_node`), `/local_pose` fusion (`state_estimator`), `40x40` `/local_map` (`local_map_builder`), and `path_executor`. | `distance_fusion_node`, `state_estimator`, `local_map_builder`, `path_executor` | [src/navigation_pkg/README.md](src/navigation_pkg/README.md) |
| **`world_model_pkg`** | `8s` static wall memory (`world_model_node`) + world-fixed `120x120 @ 0.25m` pose-synchronized multi-frame Log-Odds (`0.42/0.80`) raycaster, `cv::distanceTransform` ESDF (`0.55m/1.45m`), and 3-tier RViz `/occupancy_markers`. | `world_model_node`, `occupancy_manager` | [src/world_model_pkg/README.md](src/world_model_pkg/README.md) |
| **`planning_pkg`** | `10 Hz` ESDF-weighted A\* (`6.5`-cell inflated-start escape) + Uniform Cubic B-Spline smoother (`path_planner`), plus costmap-validated `behavior_manager` & `avoidance_planner`. | `path_planner`, `behavior_manager`, `avoidance_planner` | [src/planning_pkg/README.md](src/planning_pkg/README.md) |
| **`autopilot_bridge_pkg`** | Dual Pixhawk 6C Mini hardware adapters with `/visual_odom` + `/mono_scan` FCU obstacle relays: PX4 `uXRCE-DDS` (`px4_offboard_bridge`) and ArduPilot `MAVROS` (`ardupilot_mavros_bridge`). | `px4_offboard_bridge`, `ardupilot_mavros_bridge` | [src/autopilot_bridge_pkg/README.md](src/autopilot_bridge_pkg/README.md) |
| **`launch_pkg`** | Top-level Gazebo Sim, PX4 hardware, ArduPilot hardware, and mock simulation launches + `drone_map.rviz`. | — | [src/launch_pkg/README.md](src/launch_pkg/README.md) |
| **`system_tests`** | Standalone mission, obstacle, battery, and failsafe integration test nodes. | `mission_test`, `obstacle_test`, `battery_test`, `failsafe_test` | [src/system_tests/README.md](src/system_tests/README.md) |

## Architecture Overview (V7)

```text
Front RGB (640x480) ─┬─> front_flow_node (3-axis derot + dynamic FOE) ─> /flow_status, /flow_mono_scan
                     └─> detector_node (YOLO11n / Depth ONNX / gazebo_color_mode) ─┬─> /detections ─> tracker_node ─> distance_fusion_node ─> world_model_node ─┐
                                                                                     └─> /mono_scan (24-ray pseudo-LiDAR) ─────────────────────────────┼─> occupancy_manager (Log-Odds Raycast + ESDF + /occupancy_markers)
Downward RGB ───────────> downward_vision_node (MAD flow + ArUco ID=0) ──> /visual_odom, /landing_target                                                       │
                                                                                                                                                               ▼
                     mission_controller <─(/planned_path, /safe_waypoint)── path_planner (10 Hz ESDF A* + Cubic B-Spline) <─(/occupancy_grid)────────────────┘
                             │
                             ▼ (/cmd_vel FLU, 20 Hz slew-limited)
            Hal Switch: twist_relay (Gazebo) | px4_offboard_bridge (PX4) | ardupilot_mavros_bridge (ArduPilot)
```

## Simulation vs. Real Hardware Notes

- **`gazebo_color_mode:=true` (`gazebo.launch.py`)**: Enables HSV segmentation for Gazebo's colored pillars, yellow person actor, and shaded/sunlit `Part2.STL` walls alongside `/flow_mono_scan`.
- **`gazebo_color_mode:=false` (`px4_autonomy.launch.py`, `ardupilot_autonomy.launch.py`)**: Disables Gazebo HSV wall/pillar heuristics on real hardware so the drone relies on `CameraInfo`-undistorted `YOLO11n ONNX` (`model_path`), color-agnostic floor-seam + pure-IPM walls, optional calibrated `MiDaS` / `Depth-Anything ONNX` (`depth_model_path`), and `3-axis`/IQR-filtered `/flow_mono_scan`, while forwarding `/visual_odom` (`gps_denied:=true`) and `/mono_scan` (`OBSTACLE_DISTANCE`) to Pixhawk 6C Mini. *(Note: featureless white walls and clear glass remain blind spots for pure monocular vision without a depth sensor or rangefinder, and real cameras should supply `sensor_msgs/CameraInfo` distortion/intrinsics.)*

## Build & Run

```bash
source /opt/ros/lyrical/setup.bash
cd ~/autonomous_drone_ws
colcon build
source ~/autonomous_drone_ws/install/setup.bash
```

### Gazebo Sim + RViz2 (3.5s delayed side-by-side layout using `/occupancy_markers`)
```bash
ros2 launch launch_pkg gazebo.launch.py
```

### Real Hardware (Raspberry Pi 4B + Pixhawk 6C Mini)
```bash
# PX4 (uXRCE-DDS):
ros2 launch launch_pkg px4_autonomy.launch.py model_path:=/path/to/yolo11n.onnx depth_model_path:=/path/to/depth.onnx

# ArduPilot (MAVROS):
ros2 launch launch_pkg ardupilot_autonomy.launch.py model_path:=/path/to/yolo11n.onnx
```

### Automated Verification Suite (`Tests 1a–10c`)
```bash
python3 ~/autonomous_drone_ws/run_full_sim_test.py
```
