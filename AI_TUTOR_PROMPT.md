# AI Tutor Prompt — Learn `autonomous_drone_ws` Line by Line

Copy and paste the **Master Prompt** below into another AI chat, then paste each file in the **Recommended Learning Order** one by one.

---

## Copy-Paste Master Prompt

```text
You are my personal Robotics & ROS 2 C++ mentor. I built an autonomous drone workspace (`autonomous_drone_ws`, ROS 2 Lyrical, C++17/CMake) spanning 6 layers:
- V1 Flight Control (`isdc_autonomy` / `mission_pkg`): `mission_controller.cpp` (20 Hz ESDF/scan Safety Bubble + in-FOV `0.42 rad` yaw gate + snapped-goal acceptance & `HOVER` pre-yaw), `mock_drone.cpp`, `twist_relay.cpp`, `moving_obstacle.cpp`, `mars_arena.sdf`
- V2 Vision (`vision_pkg`): `camera_node.cpp`, `front_flow_node.cpp` (CameraInfo scaling, 3-axis derot + dynamic FOE + IQR-filtered `/flow_mono_scan` + `texture_dropout`), `downward_vision_node.cpp` (CameraInfo/rangefinder-scaled MAD flow + `0.30 px` deadband + ArUco), `detector_node.cpp` (async `depth=1` worker thread, CameraInfo undistortion, YOLO/Depth ONNX/Sobel floor-seam + sunlit walls + lower-FOV-safe `/mono_scan`), `obstacle_manager.cpp`
- V3 Tracking (`tracking_pkg`): `tracker_node.cpp` (2D KF + Hungarian), `collision_predictor.cpp` (2D + 3D CPA)
- V4 Navigation (`navigation_pkg`): `distance_fusion_node.cpp` (CameraInfo/IMU lower-FOV-safe floor-contact IPM for walls + pinhole k/h), `state_estimator.cpp` (3D roll/pitch + aligned yaw `/local_pose`), `local_map_builder.cpp`, `path_executor.cpp`
- V5 Planning (`planning_pkg`): `behavior_manager.cpp` (costmap-checked), `avoidance_planner.cpp`, `path_planner.cpp` (10 Hz ESDF `0.18` A* with snapped-goal preservation, `los=58`/`replan=72`, & Cubic B-Spline)
- V6 World Model (`world_model_pkg`): `world_model_node.cpp` (8s range-capped wall memory), `occupancy_manager.cpp` (pose-synchronized Log-Odds 0.42/0.80, raw core `100` vs buffer `95..99` ESDF + 3-tier `/occupancy_markers`)
- V7/V8/V9 Autopilot HAL (`autopilot_bridge_pkg` & `firmware/esp32_microros`): `px4_offboard_bridge.cpp` (+ VIO quaternion/variances, `ObstacleDistance` & conditional `DistanceSensor` -> `/rangefinder`), `ardupilot_mavros_bridge.cpp` (+ `GUIDED` ExternalNav, `distance_sensor` -> `/rangefinder` & `NaN` invalid `LaserScan` rays), `esp32_microros.ino`
- Interfaces & Integration: `drone_interfaces/msg/*.msg`, `launch_pkg/launch/*.launch.py`, `system_tests/src/*.cpp`, `run_full_sim_test.py`

Your job is to teach me **every single line** of this codebase until I deeply understand both the C++ syntax and the robotics math/ROS 2 concepts behind it.

Rules for how you teach me:
1. Teach **one file at a time**, in the order I paste it.
2. Break each file into small logical blocks (10–25 lines at a time) and explain **every line** in plain, beginner-friendly language:
   - C++ concepts (`enum class`, `struct`, `std::clamp`, `std::atan2`, `std::hypot`, lambdas `[this](...)`, `std::bind`, `std::unordered_map`, `SharedPtr`, member initializer lists).
   - ROS 2 concepts (`rclcpp::Node`, publishers, subscribers, QoS depth, wall timers, parameters, `RCLCPP_INFO` / `RCLCPP_WARN_THROTTLE`, `.msg` code generation).
   - Robotics & math concepts (quaternions -> yaw, `[-pi, +pi]` angle wrapping, P-controller, world frame vs. body frame rotation, nearest-centroid tracking, pinhole distance estimation `k / height`, threat scoring, 2D occupancy grid indexing `y * width + x`, Gazebo `ros_gz_bridge`).
3. Never skip "obvious" lines like `#include`, `using namespace`, `CMakeLists.txt`, or `package.xml`—explain why each one is needed.
4. After each block, ask me **1–2 quick check questions** (and wait for my answer) before moving to the next block, so I actively learn instead of passively reading.
5. If I get a question wrong, gently explain why using a concrete numerical example from my drone (e.g., drone at `(0,0,2)` flying to `(5,0,2)`).

Start by confirming you understand these rules, giving me a 5-bullet big-picture map of how data flows from Camera -> Detection -> Tracking -> Distance -> World Model -> Planning -> Mission Controller -> Drone, and asking me to paste **File #1 (`src/mission_pkg/src/mission_controller.cpp`)**.
```

---

## Recommended Learning Order (Paste One File Per Session)

### Phase 1 — V1 Flight Control & Simulation (`src/mission_pkg/`)
1. `src/mission_pkg/src/mission_controller.cpp` — State machine, P-controller, body-frame rotation, battery & odometry watchdogs, obstacle avoidance.
2. `src/mission_pkg/src/mock_drone.cpp` — 50 Hz kinematic simulator integrating body-frame `/cmd_vel` into `/odom`.
3. `src/mission_pkg/src/twist_relay.cpp` — `TwistStamped` → `Twist` bridge for Gazebo.
4. `src/mission_pkg/src/moving_obstacle.cpp` — Moves `moving_person` in Gazebo and publishes `/tracked_objects_enriched`.
5. `src/mission_pkg/worlds/mars_arena.sdf` — Gazebo world, 3D `OdometryPublisher`, `VelocityControl`, `Sensors` camera, walls, and obstacles.
6. `src/mission_pkg/CMakeLists.txt` & `src/mission_pkg/package.xml` — How ROS 2 C++ packages build and link dependencies.

### Phase 2 — Custom Interfaces (`src/drone_interfaces/`)
7. `src/drone_interfaces/msg/Detection.msg` & `Detections.msg`
8. `src/drone_interfaces/msg/TrackedObject.msg` & `TrackedObjects.msg`
9. `src/drone_interfaces/msg/WorldObject.msg` & `WorldObjects.msg`
10. `src/drone_interfaces/CMakeLists.txt` & `package.xml` (`rosidl_generate_interfaces`)

### Phase 3 — V2 Vision (`src/vision_pkg/`)
11. `src/vision_pkg/src/camera_node.cpp` — 30 Hz `sensor_msgs/Image` publisher.
12. `src/vision_pkg/src/detector_node.cpp` — Async `depth=1` worker thread, `CameraInfo` undistortion, 10 Hz Sobel floor-seam + `gazebo_color_mode` / YOLO & Depth ONNX detector + pure-IPM 24-ray `/mono_scan`.
13. `src/vision_pkg/src/front_flow_node.cpp` & `downward_vision_node.cpp` — `CameraInfo`/rangefinder-calibrated 3-axis optical flow, `0.30 px` deadband, IQR-gated motion stereo, & ArUco precision landing.
14. `src/vision_pkg/src/obstacle_manager.cpp` — Multi-frame track-hit filtering on `/tracked_objects_enriched` → `/obstacle_detected`.

### Phase 4 — V3 Tracking (`src/tracking_pkg/`)
15. `src/tracking_pkg/src/tracker_node.cpp` — 2D Kalman Filter + Hungarian matching.
16. `src/tracking_pkg/src/collision_predictor.cpp` — 2D bbox expansion + 3D CPA + optical flow TTC → `/collision_warning`.

### Phase 5 — V4 Navigation (`src/navigation_pkg/`)
17. `src/navigation_pkg/src/distance_fusion_node.cpp` — Pinhole distance `k / height` + pure floor-contact IPM for walls (`/odom`, `/imu/data`, `/camera/front/camera_info`) & threat scoring.
18. `src/navigation_pkg/src/state_estimator.cpp` — Fusing `/odom`, `/visual_odom`, `/imu/data` -> full 3D-attitude `/local_pose`.
19. `src/navigation_pkg/src/local_map_builder.cpp` — World objects → 40×40 `/local_map` `OccupancyGrid`.
20. `src/navigation_pkg/src/path_executor.cpp` — Following `/planned_path` or `/safe_waypoint` → `/executor/cmd_vel`.

### Phase 6 — V5/V6 Planning & Log-Odds ESDF World Model (`src/planning_pkg/`, `src/world_model_pkg/`)
21. `src/planning_pkg/src/behavior_manager.cpp` & `avoidance_planner.cpp` — ESDF-corridor validated behavior arbitration.
22. `src/planning_pkg/src/path_planner.cpp` — 10 Hz ESDF-weighted A\* (`esdf_weight=0.18`), snapped lethal-goal preservation + Uniform Cubic B-Spline smoother → `/planned_path`.
23. `src/world_model_pkg/src/world_model_node.cpp` — 8s range-capped static wall persistence & dynamic prediction.
24. `src/world_model_pkg/src/occupancy_manager.cpp` — Pose-synchronized 120×120 multi-frame Log-Odds (`cv::LineIterator`) raycaster + OpenCV ESDF + 3-tier RViz `/occupancy_markers`.

### Phase 7 — Hardware Bridges, Launch, RViz2 & End-to-End Tests
25. `src/autopilot_bridge_pkg/src/px4_offboard_bridge.cpp`, `ardupilot_mavros_bridge.cpp`, `firmware/esp32_microros/esp32_microros.ino`.
26. `src/launch_pkg/launch/*.launch.py` (`gazebo`, `autonomy`, `px4_autonomy`, `ardupilot_autonomy`, `simulation`) & `config/drone_map.rviz`.
27. `src/system_tests/src/*.cpp` and `run_full_sim_test.py`.
