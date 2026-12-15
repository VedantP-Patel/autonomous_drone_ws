# autonomous_drone_ws

Industrial-structured ROS 2 C++ (`rclcpp_lifecycle` + `rclcpp_components` + `pluginlib` + `diagnostic_updater`) autonomous drone stack featuring dual-monocular RGB perception (zero LiDAR, zero depth sensor), 24-ray optical-flow + ground-plane pseudo-LiDAR, Log-Odds Bayesian raycasting + Euclidean Signed Distance Field (ESDF), ESDF-weighted A\* + Uniform Cubic B-Spline trajectory smoothing, dual **PX4 (`uXRCE-DDS`)** / **ArduPilot (`MAVROS`)** hardware bridges for **Holybro Pixhawk 6C Mini + Raspberry Pi 4B (8 GB)**, and **ESP32 (`micro-ROS`)** peripheral firmware.

See [ARCHITECTURE.md](file:///home/vedan/autonomous_drone_ws/ARCHITECTURE.md) for TF frames, QoS contracts, and safety priority hierarchy, [CONTRIBUTING.md](file:///home/vedan/autonomous_drone_ws/CONTRIBUTING.md) for plugin authoring & quality gates, and [docs/adr/](file:///home/vedan/autonomous_drone_ws/docs/adr/001-dual-monocular-zero-lidar.md) for Architecture Decision Records.

## Workspace Structure (REP-144 Layered Layout)

```text
autonomous_drone_ws/
├── .github/workflows/ci.yml        # Automated CI: lint -> colcon build -> colcon test -> 29-check sim
├── .clang-format                   # ROS 2 C++ formatting rules (2-space, 100-col)
├── .pre-commit-config.yaml         # Git pre-commit formatting & YAML/XML checks
├── colcon.defaults                 # --symlink-install, compile_commands.json, -Wall -Wextra -Wpedantic
├── ARCHITECTURE.md                 # REP-103/105 frames, QoS contract & hardware safety hierarchy
├── CONTRIBUTING.md                 # Plugin authoring guide & PR verification checklist
├── docs/adr/                       # Architecture Decision Records (001–003)
├── README.md                       # Workspace overview, build, test & run guide
├── TEACHING_GUIDE.md               # Step-by-step code walkthrough & robotics math guide
├── AI_TUTOR_PROMPT.md              # Line-by-line AI mentor prompt
├── run_full_sim_test.py            # 29-check end-to-end simulation & HAL verification suite (Tests 1a–12c)
├── firmware/
│   └── esp32_microros/             # ESP32 LED, buzzer watchdog & PWM servo node
└── src/
    ├── interfaces/drone_interfaces/         # Custom ROS 2 messages (Detection, TrackedObject, FlowStatus, MonoScan, WorldObject, MissionState)
    ├── common/drone_common/                 # Shared pure-C++ grid utils, monocular IPM, lifecycle & diagnostic helpers + GTest
    ├── perception/
    │   ├── vision_pkg/                      # pluginlib IDetector plugins (GazeboColor, FloorSeam, YoloOnnx), MonoScanBuilder, Composable Lifecycle DetectorNode, FrontFlowNode, DownwardVisionNode
    │   └── tracking_pkg/                    # Pure-C++ TrackManager (Kalman + Hungarian) + Composable TrackerNode & CollisionPredictor + GTest
    ├── navigation/
    │   ├── navigation_pkg/                  # distance_fusion_node, state_estimator, local_map_builder, path_executor
    │   └── world_model_pkg/                 # Pure-C++ LogOddsGrid + Composable Lifecycle OccupancyManager + world_model_node + GTest
    ├── planning/planning_pkg/               # pluginlib IGlobalPlanner (EsdfAStarPlanner), PathSmoother, Composable Lifecycle PathPlannerNode, BehaviorManager + GTest
    ├── control/mission_pkg/                 # isdc_autonomy: SafetyBubble, PursuitController, FailsafeMonitor, Composable Lifecycle MissionControllerNode + GTest, mock_drone, mars_arena.sdf + Part2.STL
    ├── hardware/autopilot_bridge_pkg/       # px4_offboard_bridge (uXRCE-DDS) & ardupilot_mavros_bridge (MAVROS) + /diagnostics
    ├── bringup/launch_pkg/                  # gazebo, autonomy, pi4b_composable, px4_autonomy, ardupilot_autonomy, simulation launches + drone_map.rviz
    └── tests/system_tests/                  # Multi-node integration scenario executables
```

## Packages

| Package | Architecture & Key Modules | Executables / Components | Docs |
| :--- | :--- | :--- | :--- |
| **`drone_interfaces`** | Custom `.msg` IDL (`Detection`, `TrackedObject`, `FlowStatus`, `MonoScan`, `WorldObject`, `MissionState`). | — | [README](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/README.md) |
| **`drone_common`** | Single-source `grid_utils.hpp`, `monocular_ipm.hpp`, `lifecycle_helpers.hpp` (`auto_start`, `FrequencyDiagnostic`). | GTest: `test_drone_common` | — |
| **`vision_pkg`** | `pluginlib` `IDetector` (`GazeboColorDetector`, `FloorSeamDetector`, `YoloOnnxDetector`), `MonoScanBuilder`, composable `DetectorNode` (`LifecycleNode`), `FrontFlowNode`, `DownwardVisionNode`, `obstacle_manager`, `camera_node`. | `detector_node`, `front_flow_node`, `downward_vision_node`, `obstacle_manager`, `camera_node` (+ 3 components) | [README](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/README.md) |
| **`tracking_pkg`** | Pure-C++ `TrackManager` (`cv::KalmanFilter` + Hungarian matching), composable `TrackerNode`, `collision_predictor`. | `tracker_node` (component), `collision_predictor`, GTest: `test_tracker` | [README](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/README.md) |
| **`navigation_pkg`** | `distance_fusion_node` (uses `drone_common` IPM), `state_estimator` (3D `/local_pose`), `local_map_builder`, `path_executor`. | `distance_fusion_node`, `state_estimator`, `local_map_builder`, `path_executor` | [README](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/README.md) |
| **`world_model_pkg`** | Pure-C++ `LogOddsGrid` raycaster + `cv::distanceTransform` ESDF + 3-tier RViz markers, composable `OccupancyManager`, `world_model_node`. | `occupancy_manager` (component), `world_model_node`, GTest: `test_log_odds_grid` | [README](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/README.md) |
| **`planning_pkg`** | `pluginlib` `IGlobalPlanner` (`EsdfAStarPlanner`), `PathSmoother` (LoS + cubic B-spline), composable `PathPlannerNode`, `behavior_manager`, `avoidance_planner`. | `path_planner` (component), `behavior_manager`, `avoidance_planner`, GTest: `test_planner` | [README](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/README.md) |
| **`isdc_autonomy`** (`mission_pkg`) | Pure-C++ `SafetyBubble`, `PursuitController`, `FailsafeMonitor`, composable `MissionControllerNode` (`LifecycleNode`, parameter validation, `/diagnostics`), `mock_drone`, `twist_relay`, `moving_obstacle`, `mars_arena.sdf` + `Part2.STL`. | `mission_controller` (component), `mock_drone`, `twist_relay`, `moving_obstacle`, GTest: `test_mission_core` | [README](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/README.md) |
| **`autopilot_bridge_pkg`** | Dual Pixhawk 6C Mini HALs (`px4_offboard_bridge`, `ardupilot_mavros_bridge`) with `/diagnostics` link & command-staleness telemetry. | `px4_offboard_bridge`, `ardupilot_mavros_bridge` | [README](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/README.md) |
| **`launch_pkg`** | Top-level Gazebo, Pi 4B Composable (`pi4b_composable.launch.py`), PX4, ArduPilot, and mock simulation launches + `drone_map.rviz`. | — | [README](file:///home/vedan/autonomous_drone_ws/src/bringup/launch_pkg/README.md) |
| **`system_tests`** | Integration scenario executables (`mission_test`, `obstacle_test`, `battery_test`, `failsafe_test`). | 4 scenario binaries | [README](file:///home/vedan/autonomous_drone_ws/src/tests/system_tests/README.md) |

## Build, Unit Tests & Verification

```bash
source /opt/ros/lyrical/setup.bash
cd ~/autonomous_drone_ws
colcon build
source ~/autonomous_drone_ws/install/setup.bash

# Fast pure-C++ unit tests (ament_cmake_gtest) & lint checks
colcon test
colcon test-result --all --verbose
```

### Gazebo Sim + RViz2
```bash
ros2 launch launch_pkg gazebo.launch.py
```

### Raspberry Pi 4B Zero-Copy Composable Bringup
```bash
ros2 launch launch_pkg pi4b_composable.launch.py model_path:=/path/to/yolo11n.onnx
```

### Real Hardware (Pixhawk 6C Mini: PX4 or ArduPilot)
```bash
# PX4 (uXRCE-DDS):
ros2 launch launch_pkg px4_autonomy.launch.py model_path:=/path/to/yolo11n.onnx depth_model_path:=/path/to/depth.onnx

# ArduPilot (MAVROS):
ros2 launch launch_pkg ardupilot_autonomy.launch.py model_path:=/path/to/yolo11n.onnx
```

### End-to-End Integration Suite (`Tests 1a–12c`) & Runtime Diagnostics
```bash
python3 ~/autonomous_drone_ws/run_full_sim_test.py
ros2 topic echo /diagnostics
ros2 component types
```
