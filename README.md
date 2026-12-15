# autonomous_drone_ws

Industrial-structured ROS 2 C++ (`rclcpp_lifecycle` + `rclcpp_components` + `pluginlib` + `diagnostic_updater`) autonomous drone stack featuring dual-monocular RGB perception (zero LiDAR, zero depth sensor), 24-ray optical-flow + ground-plane pseudo-LiDAR, Log-Odds Bayesian raycasting + Euclidean Signed Distance Field (ESDF), ESDF-weighted A\* + Uniform Cubic B-Spline trajectory smoothing, dual **PX4 (`uXRCE-DDS`)** / **ArduPilot (`MAVROS`)** hardware bridges for **Holybro Pixhawk 6C Mini + Raspberry Pi 4B (8 GB)**, and **ESP32 (`micro-ROS`)** peripheral firmware.

See [ARCHITECTURE.md](file:///home/vedan/autonomous_drone_ws/ARCHITECTURE.md) for TF frames, QoS contracts, and safety priority hierarchy, [CONTRIBUTING.md](file:///home/vedan/autonomous_drone_ws/CONTRIBUTING.md) for plugin authoring & quality gates, and [docs/adr/](file:///home/vedan/autonomous_drone_ws/docs/adr/001-dual-monocular-zero-lidar.md) for Architecture Decision Records.

## Workspace Structure (REP-144 Layered Layout)

```text
autonomous_drone_ws/
├── .github/workflows/ci.yml        # Automated CI: lint -> colcon build -> colcon test -> 31-check sim
├── .clang-format                   # ROS 2 C++ formatting rules (2-space, 100-col)
├── .pre-commit-config.yaml         # Git pre-commit formatting & YAML/XML checks
├── colcon.defaults                 # -DCMAKE_BUILD_TYPE=Release, --symlink-install, compile_commands.json, -Wall -Wextra -Wpedantic
├── ARCHITECTURE.md                 # REP-103/105 frames, QoS contract & hardware safety hierarchy
├── CONTRIBUTING.md                 # Plugin authoring guide & PR verification checklist
├── docs/adr/                       # Architecture Decision Records (001–003)
├── docs/book/                      # 60-Hour (5-Day x 12h) Master Engineering Book (Ch 1–22 + Labs & Quizzes)
├── README.md                       # Workspace overview, build, test & run guide
├── TEACHING_GUIDE.md               # Quick-reference code walkthrough & reading order
├── AI_TUTOR_PROMPT.md              # Line-by-line AI mentor prompt
├── run_full_sim_test.py            # 31-check end-to-end simulation & HAL verification suite (Tests 1a–13b)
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
| **`tracking_pkg`** | Pure-C++ `TrackManager` (`cv::KalmanFilter` + Hungarian matching), composable `TrackerNode` & `CollisionPredictor`. | `tracker_node`, `collision_predictor` (components), GTest: `test_tracker` | [README](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/README.md) |
| **`navigation_pkg`** | Composable `DistanceFusionNode` (`drone_common` IPM), `StateEstimator` (3D `/local_pose`), `LocalMapBuilder`, `path_executor`. | `distance_fusion_node`, `state_estimator`, `local_map_builder` (components), `path_executor` | [README](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/README.md) |
| **`world_model_pkg`** | Pure-C++ `LogOddsGrid` raycaster + `cv::distanceTransform` ESDF + 3-tier RViz markers, composable `OccupancyManager` & `WorldModelNode`. | `occupancy_manager`, `world_model_node` (components), GTest: `test_log_odds_grid` | [README](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/README.md) |
| **`planning_pkg`** | `pluginlib` `IGlobalPlanner` (`LazyThetaStarPlanner`, `EsdfAStarPlanner`), `O(1)` `PlannerSearchArena`, `PathSmoother` (LoS + `elasticRelax` + cubic B-spline), composable `PathPlannerNode` & `BehaviorManager`, `avoidance_planner`. | `path_planner`, `behavior_manager` (components), `avoidance_planner`, GTest: `test_planner` | [README](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/README.md) |
| **`isdc_autonomy`** (`mission_pkg`) | Pure-C++ `SafetyBubble`, `PursuitController`, `TerrainFollower`, `FailsafeMonitor`, composable `MissionControllerNode` (`LifecycleNode`, parameter validation, `/diagnostics`), `mock_drone`, `twist_relay`, `moving_obstacle`, `mars_arena.sdf` + `arena7575.STL` + `arena7575_hills.obj` (`arena7575_mission.yaml`). | `mission_controller` (component), `mock_drone`, `twist_relay`, `moving_obstacle`, GTest: `test_mission_core` | [README](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/README.md) |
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

### End-to-End Integration Suite (`Tests 1a–13b`) & Runtime Diagnostics
```bash
python3 ~/autonomous_drone_ws/run_full_sim_test.py
ros2 topic echo /diagnostics
ros2 component types
```

## Power, CPU & Thermal Tuning (Laptop & Raspberry Pi 4B)

### Laptop Simulation (`gazebo.launch.py`)
Running Gazebo Harmonic (`gz-sim-gui-client`) + `rviz2` under WSLg software rendering draws significant laptop power because of 3D shadow passes, high physics rate, and OpenCV thread oversubscription across ROS nodes. The workspace applies the following simulation tuning without altering flight/control math:
- `mars_arena.sdf`: `250 Hz` physics (`max_step_size=0.004`), `<shadows>false</shadows>`, `50 Hz` IMU, and `20 Hz` cameras (matching onboard rate).
- `drone_map.rviz`: `Frame Rate: 10` Hz.
- OpenCV / ROS nodes: `cv::setNumThreads(1)` on flow/downward/occupancy nodes (`2` on `detector_node`), PyrLK throttled to `flow_fps=20.0`, downward ArUco scan throttled to `aruco_fps=6.0`, and `OccupancyManager` ROS-clock timer at `5 Hz`.

To run **headless** on laptop (cuts GUI/OpenGL wattage drastically):
```bash
ros2 launch launch_pkg gazebo.launch.py use_rviz:=false \
  gz_args:="-r -s $(ros2 pkg prefix --share isdc_autonomy)/worlds/mars_arena.sdf"
```
Optional WSL2 host memory/CPU cap in `C:\Users\<user>\.wslconfig`:
```ini
[wsl2]
processors=6
memory=6GB
```

### Raspberry Pi 4B Flight Hardware
On real hardware, `pi4b_composable.launch.py` packs **all 13 autonomy nodes into just 2 OS processes** (`vision_perception_container` + `autonomy_core_container`) with `use_intra_process_comms: True`, eliminating Gazebo/RViz overhead and cutting IPC serialization:
- **Power supply:** Dedicated `5V 3A–5A` UBEC wired to the Pi 4B GPIO 5V/GND (or USB-C) — do **not** power from a Pixhawk telemetry port.
- **Cooling:** Aluminum heatsink + active `5V` cooling fan (prevents `85 °C` thermal throttling under sustained flight).
- **Live thermal check on Pi 4B:**
```bash
vcgencmd measure_temp
vcgencmd get_throttled   # 0x0 = healthy, no under-voltage or thermal throttle
```
