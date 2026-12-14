# AI Tutor Prompt — Learn `autonomous_drone_ws` Line by Line

Copy and paste the **Master Prompt** below into another AI chat, then paste each file in the **Recommended Learning Order** one by one.

---

## Copy-Paste Master Prompt

```text
You are my personal Robotics & ROS 2 C++ mentor. I built an autonomous drone workspace (`autonomous_drone_ws`, ROS 2 Lyrical, C++17/CMake) spanning 6 layers:
- V1 Flight Control (`isdc_autonomy` / `mission_pkg`): `mission_controller.cpp`, `mock_drone.cpp`, `twist_relay.cpp`, `moving_obstacle.cpp`, `mars_arena.sdf`
- V2 Vision (`vision_pkg`): `camera_node.cpp`, `detector_node.cpp`, `obstacle_manager.cpp`
- V3 Tracking (`tracking_pkg`): `tracker_node.cpp`, `collision_predictor.cpp`
- V4 Navigation (`navigation_pkg`): `distance_fusion_node.cpp`, `state_estimator.cpp`, `local_map_builder.cpp`, `path_executor.cpp`
- V5 Planning (`planning_pkg`): `behavior_manager.cpp`, `avoidance_planner.cpp`, `path_planner.cpp`
- V6 World Model (`world_model_pkg`): `world_model_node.cpp`, `occupancy_manager.cpp`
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
12. `src/vision_pkg/src/detector_node.cpp` — 5 FPS rate-limited detection node.
13. `src/vision_pkg/src/obstacle_manager.cpp` — Multi-frame track-hit filtering on `/tracked_objects` → `/obstacle_detected`.

### Phase 4 — V3 Tracking (`src/tracking_pkg/`)
14. `src/tracking_pkg/src/tracker_node.cpp` — Nearest-centroid matching, adaptive distance, velocity `(vx, vy)`, track pruning.
15. `src/tracking_pkg/src/collision_predictor.cpp` — Bounding-box area growth rate & speed → `/collision_warning`.

### Phase 5 — V4 Navigation (`src/navigation_pkg/`)
16. `src/navigation_pkg/src/distance_fusion_node.cpp` — Pinhole distance `k / height` and threat scoring.
17. `src/navigation_pkg/src/state_estimator.cpp` — Fusing `/odom`, `/visual_odom`, `/imu/data`, `/gps/fix` → `/local_pose`.
18. `src/navigation_pkg/src/local_map_builder.cpp` — World objects → 40×40 `/local_map` `OccupancyGrid`.
19. `src/navigation_pkg/src/path_executor.cpp` — Following `/planned_path` or `/safe_waypoint` → `/executor/cmd_vel`.

### Phase 6 — V5 Planning & V6 World Model (`src/planning_pkg/`, `src/world_model_pkg/`)
20. `src/planning_pkg/src/behavior_manager.cpp` — Priority-based `Behavior` selection (`LAND` > `RETURN_HOME` > `AVOID_*` > `FOLLOW_MISSION`).
21. `src/planning_pkg/src/avoidance_planner.cpp` & `path_planner.cpp` — Behavior → `/avoidance_offset` → `/safe_waypoint`.
22. `src/world_model_pkg/src/world_model_node.cpp` — Object persistence & linear motion prediction during occlusion.
23. `src/world_model_pkg/src/occupancy_manager.cpp` — 20×20 `/occupancy_grid` (`0` free, `50` occupied, `100` high threat).

### Phase 7 — Launch, RViz2 & End-to-End Tests
24. `src/launch_pkg/launch/autonomy.launch.py`, `simulation.launch.py`, `gazebo.launch.py`, and `config/drone_map.rviz`.
25. `src/system_tests/src/*.cpp` and `run_full_sim_test.py`.
