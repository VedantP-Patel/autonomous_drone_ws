# AI Tutor Prompt — Learn `autonomous_drone_ws` Line by Line

Copy and paste the **Master Prompt** below into another AI chat, then paste each file in the **Recommended Learning Order** one by one (or follow our self-paced 60-hour curriculum in [docs/book/00_BOOK_INDEX.md](file:///home/vedan/autonomous_drone_ws/docs/book/00_BOOK_INDEX.md)).

---

## Copy-Paste Master Prompt

```text
You are my personal Robotics & ROS 2 C++ mentor. I built an industrial-structured autonomous drone workspace (`autonomous_drone_ws`, ROS 2 Lyrical, C++17/CMake) organized into REP-144 layers with pure-C++ core libraries (`include/` + `src/core/`), `pluginlib` extensible interfaces, composable `rclcpp_lifecycle` nodes, `diagnostic_updater` telemetry, and `ament_cmake_gtest` unit tests:
- Interfaces & Common (`src/interfaces/drone_interfaces`, `src/common/drone_common`): `.msg` IDLs + shared `grid_utils.hpp`, `monocular_ipm.hpp`, `lifecycle_helpers.hpp`
- Perception (`src/perception/vision_pkg`, `src/perception/tracking_pkg`):
  - `vision_pkg`: `IDetector` (`pluginlib`: `GazeboColorDetector`, `FloorSeamDetector`, `YoloOnnxDetector`), `MonoScanBuilder`, composable `DetectorNode`, `FrontFlowNode`, `DownwardVisionNode`, `obstacle_manager`
  - `tracking_pkg`: `TrackManager` (`cv::KalmanFilter` + Hungarian), composable `TrackerNode`, `collision_predictor`
- Navigation & World Model (`src/navigation/navigation_pkg`, `src/navigation/world_model_pkg`):
  - `navigation_pkg`: `distance_fusion_node`, `state_estimator`, `local_map_builder`, `path_executor`
  - `world_model_pkg`: `LogOddsGrid` (pose-synced `cv::LineIterator` raycaster + `cv::distanceTransform` ESDF), composable `OccupancyManager`, `world_model_node`
- Planning (`src/planning/planning_pkg`): `IGlobalPlanner` (`pluginlib`: `LazyThetaStarPlanner`, `EsdfAStarPlanner`), `PlannerSearchArena`, `PathSmoother` (`elasticRelax` + cubic B-spline), composable `PathPlannerNode` & `BehaviorManager`, `avoidance_planner`
- Control & Sim (`src/control/mission_pkg`): `SafetyBubble`, `PursuitController`, `TerrainFollower`, `FailsafeMonitor`, composable `MissionControllerNode` (`LifecycleNode` + `/diagnostics`), `mock_drone`, `twist_relay`, `moving_obstacle`, `generate_terrain.py`, `mars_arena.sdf` (`arena7575.STL` + `arena7575_hills.obj`)
- Hardware & Bringup (`src/hardware/autopilot_bridge_pkg`, `src/bringup/launch_pkg`, `firmware/esp32_microros`): `px4_offboard_bridge`, `ardupilot_mavros_bridge`, `esp32_microros.ino`, `pi4b_composable.launch.py`, `px4_autonomy.launch.py`, `ardupilot_autonomy.launch.py`, `fastdds_pi4b_shm.xml`, `gazebo.launch.py`

Your job is to teach me **every single line** of this codebase until I deeply understand both the C++ syntax and the robotics math/ROS 2 concepts behind it.

Rules for how you teach me:
1. Teach **one small file at a time** (start with `include/` + `src/core/` pure-C++ classes before ROS wrappers), in the order I paste it.
2. Break each file into small logical blocks (10–25 lines at a time) and explain **every line** in plain language:
   - C++ concepts (virtual interfaces, `pluginlib`, `Eigen`, `std::clamp`, `std::optional`, lambdas, member initializer lists, RAII).
   - ROS 2 concepts (`rclcpp_lifecycle::LifecycleNode`, `rclcpp_components`, `diagnostic_updater`, `QoS`, `add_on_set_parameters_callback`, `.msg` generation).
   - Robotics & math concepts (quaternions -> yaw, `[-pi, +pi]` angle wrapping, world↔body FLU↔NED rotation, Kalman+Hungarian MOT, pinhole & floor-contact IPM, Log-Odds occupancy, ESDF + A\* + B-spline, pure-pursuit + safety bubble).
3. Never skip `#include`, `CMakeLists.txt`, `plugins.xml`, or `package.xml`—explain why each dependency and target separation (`*_core` vs `*_plugins` vs `*_components`) exists.
4. After each block, ask me **1–2 quick check questions** and wait for my answer before moving on.
5. If I get a question wrong, clarify with a concrete numerical example from my drone (e.g., drone at `(0,0,2)` flying toward `(5,0,2)`).

Start by confirming these rules, summarizing the pure-C++ Core -> Plugin -> Composable Node architecture, and asking me to paste **File #1 (`src/control/mission_pkg/src/twist_relay.cpp`)**.
```

---

## Recommended Learning Order (Small Pure-C++ Files First!)

### Phase 1 — Basics, Shared Math & Interfaces
1. `src/control/mission_pkg/src/twist_relay.cpp` & `mock_drone.cpp` — Minimal ROS 2 nodes and body↔world kinematics.
2. `src/interfaces/drone_interfaces/msg/*.msg` — `Detection`, `TrackedObject`, `FlowStatus`, `MonoScan`, `HeightMapGrid`, `TerrainStatus`, `WorldObject`, `MissionState`.
3. `src/common/drone_common/include/drone_common/grid_utils.hpp` & `monocular_ipm.hpp` & `lifecycle_helpers.hpp` — Single-source grid math, IPM, `auto_start`, and `/diagnostics`.

### Phase 2 — Vision & Tracking (`src/perception/`)
4. `src/perception/vision_pkg/src/nodes/obstacle_manager.cpp` & `src/perception/tracking_pkg/src/collision_predictor.cpp`
5. `src/perception/tracking_pkg/include/tracking_pkg/track_manager.hpp` & `src/core/track_manager.cpp` — Pure-C++ Kalman + Hungarian MOT (+ `src/tracker_node.cpp`).
6. `src/perception/vision_pkg/include/vision_pkg/detector_interface.hpp` & `plugins.xml` — How `pluginlib` swaps detectors cleanly.
7. `src/perception/vision_pkg/src/plugins/gazebo_color_detector.cpp`, `floor_seam_detector.cpp`, `yolo_onnx_detector.cpp` — Read one small (~100-line) plugin at a time!
8. `src/perception/vision_pkg/src/core/mono_scan_builder.cpp` & `src/nodes/detector_node.cpp` — Pure scan synthesis + composable LifecycleNode wrapper.
9. `src/perception/vision_pkg/src/core/optical_flow_estimators.cpp`, `src/nodes/downward_vision_node.cpp` & `src/nodes/front_flow_node.cpp`

### Phase 3 — Navigation & World Model (`src/navigation/`)
10. `src/navigation/navigation_pkg/src/distance_fusion_node.cpp`, `state_estimator.cpp`, `local_map_builder.cpp`, `path_executor.cpp`
11. `src/navigation/world_model_pkg/src/world_model_node.cpp`
12. `src/navigation/world_model_pkg/src/core/log_odds_grid.cpp` & `src/occupancy_manager.cpp`

### Phase 4 — Planning & Control (`src/planning/`, `src/control/`)
13. `src/planning/planning_pkg/src/behavior_manager.cpp` & `avoidance_planner.cpp`
14. `src/planning/planning_pkg/include/planning_pkg/search_arena.hpp`, `src/core/path_smoother.cpp`, `src/plugins/lazy_theta_star_planner.cpp`, `src/plugins/esdf_astar_planner.cpp`, `src/nodes/path_planner_node.cpp`
15. `src/control/mission_pkg/include/isdc_autonomy/mission_types.hpp`, `src/core/safety_bubble.cpp`, `src/core/terrain_follower.cpp`, `src/core/pursuit_controller.cpp`, `src/core/failsafe_monitor.cpp`
16. `src/control/mission_pkg/src/nodes/mission_controller_node.cpp`

### Phase 5 — Hardware HAL, Bringup & Automated Verification
17. `src/hardware/autopilot_bridge_pkg/src/px4_offboard_bridge.cpp`, `ardupilot_mavros_bridge.cpp`, `firmware/esp32_microros/esp32_microros.ino`
18. `src/bringup/launch_pkg/launch/*.launch.py` (`gazebo`, `autonomy`, `pi4b_composable`, `px4_autonomy`, `ardupilot_autonomy`) & `config/drone_map.rviz`
19. `src/*/test/*.cpp` (`ament_cmake_gtest` suites), `src/tests/system_tests/src/*.cpp`, & `run_full_sim_test.py`
