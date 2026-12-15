# Complete Teaching Guide: `autonomous_drone_ws` (Zero to Full Autonomy)

> **Want the Deep 60-Hour (5 Days × 12 Hours/Day) Master Engineering Book?**
> Start at [docs/book/00_BOOK_INDEX.md](file:///home/vedan/autonomous_drone_ws/docs/book/00_BOOK_INDEX.md) for the chapter-by-chapter curriculum (**Ch 1–22**), Raspberry Pi 4B "Console-Budget" architecture analysis, real Gazebo bug war stories, C++/ROS 2 hands-on labs, and mastery quizzes!

Welcome! This quick-reference guide walks you through **everything** in `autonomous_drone_ws`—the exact order to read the code, the visual graph showing how every node connects, the robotics math, coordinate frames, ROS 2 plumbing, and hardware setup (**Pixhawk 6C Mini + Raspberry Pi 4B + Dual Monocular Cameras + ESP32**).

---

## 0. Step-by-Step Study Order & Visual Graph (Read Files in This Exact Order!)

Never start with the biggest file (`mission_controller.cpp`) first! Follow these **5 stages** from smallest/simplest to largest so every new file builds naturally on the previous one.

```mermaid
flowchart TD
  subgraph S1["Stage 1: Basics, Shared Core & Interfaces (Start Here)"]
    F1["1. twist_relay.cpp & mock_drone.cpp (minimal sub->pub + kinematics)"]
    F2["2. drone_interfaces/msg/*.msg (all 11 message types incl. MonoScan, HeightMapGrid, TerrainStatus)"]
    F3["3. drone_common (grid_utils.hpp, monocular_ipm.hpp, lifecycle_helpers.hpp)"]
    F1 --> F2 --> F3
  end

  subgraph S2["Stage 2: Perception Plugins & Tracking (Small Modular Files)"]
    F5["4. obstacle_manager & collision_predictor (debouncing + 3D CPA)"]
    F6["5. distance_fusion_node.cpp (shared IPM + pinhole k/h)"]
    F7["6. track_manager.cpp + tracker_node.cpp (cv::KalmanFilter + Hungarian IDs)"]
    F8["7. downward_vision_node.cpp & front_flow_node.cpp (flow + ArUco)"]
    F9["8. vision_pkg IDetector plugins (GazeboColor, FloorSeam, YoloOnnx)"]
    F10["9. MonoScanBuilder + Lifecycle DetectorNode"]
    F5 --> F6 --> F7 --> F9 --> F10
    F8 --> F10
  end

  subgraph S3["Stage 3: Log-Odds Memory, ESDF & B-Spline Planning"]
    F11["10. world_model_node.cpp (8s range-capped static memory in odom)"]
    F12["11. log_odds_grid.cpp + occupancy_manager (Log-Odds + ESDF + Markers)"]
    F13["12. behavior_manager & avoidance_planner (costmap-checked)"]
    F14["13. path_smoother.cpp + esdf_astar_planner.cpp + path_planner_node.cpp"]
    F11 --> F12 --> F14
    F13 --> F14
  end

  subgraph S4["Stage 4: Flight Brain Core & Gazebo World"]
    F15["14. safety_bubble.cpp, pursuit_controller.cpp, failsafe_monitor.cpp"]
    F16["15. mission_controller_node.cpp (LifecycleNode FSM + /diagnostics)"]
    F17["16. moving_obstacle.cpp, mars_arena.sdf, state_estimator.cpp"]
    F15 --> F16 --> F17
  end

  subgraph S5["Stage 5: Hardware HALs, Zero-Copy Brings & Unit/Sim Tests"]
    F18["17. ardupilot_mavros_bridge.cpp & px4_offboard_bridge.cpp (+ /diagnostics)"]
    F19["18. esp32_microros.ino (LEDs, Servo, Watchdog)"]
    F20["19. launch_pkg/launch/*.launch.py (incl. pi4b_composable.launch.py)"]
    F21["20. test_*.cpp (ament_cmake_gtest) & run_full_sim_test.py"]
    F18 --> F19 --> F20 --> F21
  end

  S1 --> S2 --> S3 --> S4 --> S5
```

### Exact File-by-File Reading Checklist

| Step | File | What You Will Learn Here |
| :---: | :--- | :--- |
| **1** | [twist_relay.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/twist_relay.cpp) & [mock_drone.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/mock_drone.cpp) | Minimal ROS 2 pub/sub, wall timer, body-to-world rotation, quaternion encoding. |
| **2** | [camera_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/camera_node.cpp) | ROS 2 parameters (`declare_parameter`) and `sensor_msgs/Image` layout. |
| **3** | [Detection.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/Detection.msg), [TrackedObject.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/TrackedObject.msg), [FlowStatus.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/FlowStatus.msg), [MonoScan.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/MonoScan.msg), [HeightMapGrid.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/HeightMapGrid.msg), [TerrainStatus.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/TerrainStatus.msg), [WorldObject.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/WorldObject.msg), [MissionState.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/MissionState.msg) | All custom messages passed between nodes (incl. 2.5D heightmap & downward terrain AGL). |
| **4** | [grid_utils.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/grid_utils.hpp), [monocular_ipm.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/monocular_ipm.hpp), [lifecycle_helpers.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/lifecycle_helpers.hpp) | Shared grid conversion, sloped ground-plane IPM + obstacle top-Z math, `auto_start` LifecycleNodes, and `FrequencyDiagnostic` (`/diagnostics`). |
| **5** | [obstacle_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/obstacle_manager.cpp) & [collision_predictor.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/src/collision_predictor.cpp) | Multi-hit debouncing, timer watchdogs, bbox growth looming, and 3D CPA collision math. |
| **6** | [distance_fusion_node.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/distance_fusion_node.cpp) | `tf2` pitch + `image_geometry::PinholeCameraModel` ray projection, pinhole `k / height`, and shared `drone_common` sloped-ground IPM. |
| **7** | [track_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/src/core/track_manager.cpp) & [tracker_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/src/tracker_node.cpp) | Pure-C++ OpenCV `cv::KalmanFilter` + Hungarian matching separated from the thin composable ROS 2 node. |
| **8** | [optical_flow_estimators.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/core/optical_flow_estimators.cpp), [downward_vision_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/downward_vision_node.cpp) & [front_flow_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/front_flow_node.cpp) | Pure-C++ 4-quadrant downward `Z_AGL`/slope/landing safety + forward floor divergence + 3-axis rotational derotation + `/flow_mono_scan`. |
| **9** | [detector_interface.hpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/include/vision_pkg/detector_interface.hpp), [gazebo_color_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/gazebo_color_detector.cpp), [floor_seam_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/floor_seam_detector.cpp), [yolo_onnx_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/yolo_onnx_detector.cpp) | How `pluginlib` (`plugins.xml`) swaps 3 small ~100-line detection backends cleanly via YAML config. |
| **10** | [mono_scan_builder.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/core/mono_scan_builder.cpp) & [detector_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/detector_node.cpp) | Pure-C++ 24-ray scan fusion (range + top-Z) + composable `LifecycleNode` orchestrator with async worker, `/diagnostics`, and parameter validation. |
| **11** | [world_model_node.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/world_model_node.cpp) | Projecting 2D image + distance into `odom` world coordinates, `8s` range-capped (`10m`) static wall memory. |
| **12** | [log_odds_grid.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/core/log_odds_grid.cpp), [occupancy_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/occupancy_manager.cpp) & [local_map_builder.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/local_map_builder.cpp) | Pure-C++ 2.5D `LogOddsGrid` (ESDF + `terrain_z` + `obstacle_top_z`) + 3-tier RViz markers wrapped in a composable `LifecycleNode`. |
| **13** | [behavior_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/behavior_manager.cpp) & [avoidance_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/avoidance_planner.cpp) | Safety arbitration + costmap corridor validation (`/occupancy_grid`) + `0.6s` dwell hysteresis. |
| **14** | [path_smoother.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/core/path_smoother.cpp), [lazy_theta_star_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/plugins/lazy_theta_star_planner.cpp), [esdf_astar_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/plugins/esdf_astar_planner.cpp) & [path_planner_node.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/nodes/path_planner_node.cpp) | `pluginlib` 3D `LazyThetaStarPlanner` & `EsdfAStarPlanner`, `elasticRelax` ESDF centering, 3D cubic B-spline smoother, and composable `LifecycleNode`. |
| **15** | [safety_bubble.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/safety_bubble.cpp), [terrain_follower.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/terrain_follower.cpp), [pursuit_controller.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/pursuit_controller.cpp), [failsafe_monitor.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/failsafe_monitor.cpp) & [mission_controller_node.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/nodes/mission_controller_node.cpp) | Tangential safety shield, AGL + rooftop terrain follower, 3D pure pursuit, watchdog/battery hierarchy, and composable `LifecycleNode` FSM. |
| **16** | [moving_obstacle.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/moving_obstacle.cpp), [generate_terrain.py](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/scripts/generate_terrain.py) & [mars_arena.sdf](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/worlds/mars_arena.sdf) | Gazebo SDF world, `arena7575.STL` (`75x75m`) CAD maze + textured `arena7575_hills.obj` (`0..2.2m`), ArUco pad tiles, dual cameras, IMU. |
| **17** | [state_estimator.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/state_estimator.cpp) & [path_executor.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/path_executor.cpp) | Velocity blending (`odom` + `visual_odom`), 3D roll/pitch preservation + aligned yaw on `/local_pose`, body-frame path follower. |
| **18** | [ardupilot_mavros_bridge.cpp](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/ardupilot_mavros_bridge.cpp) & [px4_offboard_bridge.cpp](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/px4_offboard_bridge.cpp) | Dual Pixhawk 6C Mini HALs (`GUIDED` ExternalNav vs PX4 `OFFBOARD` NED + `/diagnostics` health reporting). |
| **19** | [esp32_microros.ino](file:///home/vedan/autonomous_drone_ws/firmware/esp32_microros/esp32_microros.ino) & [launch_pkg/launch](file:///home/vedan/autonomous_drone_ws/src/bringup/launch_pkg/launch/gazebo.launch.py) | `micro-ROS` peripheral firmware, Gazebo/PX4/ArduPilot launches, and `pi4b_composable.launch.py` zero-copy containers. |
| **20** | [test_mission_core.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/test/test_mission_core.cpp) & [run_full_sim_test.py](file:///home/vedan/autonomous_drone_ws/run_full_sim_test.py) | Millisecond pure-C++ `ament_cmake_gtest` suites (`colcon test`) + 31-check end-to-end verification (`Tests 1a–13b`). |

---

## 1. Big Picture: What Hardware This Code Runs On

Your target drone has **strict real-world constraints** (zero LiDAR, zero depth camera):

| Hardware | Role | Exact Interface |
| :--- | :--- | :--- |
| **Holybro Pixhawk 6C Mini** (`FMUv6C`, STM32H743) | Runs real-time flight stabilization, EKF2 state fusion (IMU + Barometer + GPS/Flow), motor mixing, and hardware failsafes. | `TELEM2` (`UART5`) @ `921600` baud to Raspberry Pi 4B GPIO (`Pin 8 TX` / `Pin 10 RX` / `GND`). |
| **Raspberry Pi 4B (8 GB)** | Companion computer running Ubuntu + ROS 2. Handles vision, tracking, world memory, A\* path planning, and mission state machine. | Runs `launch_pkg` (`px4_autonomy.launch.py` or `ardupilot_autonomy.launch.py`). |
| **Front Monocular RGB Camera** | Primary obstacle sensor (no depth/LiDAR!). | `/camera/front/image_raw` (`640x480`, downscaled to `320x240` or `320x320` for Pi 4B CPU). |
| **Downward Monocular RGB Camera** | GPS-denied horizontal velocity (optical flow) + ArUco pad visual precision landing. | `/camera/downward/image_raw` (`320x240`). |
| **ESP32** (`micro-ROS`) | Hard real-time helper: RGB state LEDs, PWM payload servo, watchdog buzzer if Pi 4B freezes. | USB/UART serial (`115200` baud) to Pi 4B running `micro_ros_agent`. |

### Why Everything Is Lightweight (The Pi 4B CPU Rule)
On a Raspberry Pi 4B (quad-core Cortex-A72 CPU, no NPU/GPU):
- Heavy YOLO (`640x640` ONNX) only gets **~1.5–1.8 FPS** (`>550 ms/frame`) — far too slow to dodge a wall!
- OpenCV sparse optical flow (`cv::calcOpticalFlowPyrLK`, 60–90 points on `320x240`) runs at **30–60 FPS** (`~15–25 ms/frame`).
- **Design rule:** Fast optical flow handles immediate wall looming (`20–30 Hz`), while semantic detection (`detector_node`) runs throttled (`3–5 Hz` at `320x320`).

---

## 2. Coordinate Frames & Math Essentials (The #1 Source of Drone Bugs)

Almost every robotics bug comes from mixing up coordinate frames. Here are the **four frames** used in this workspace:

### A. Frame Conventions (REP-103 & REP-105)
1. **`odom` / `map` — ENU World Frame:**
   - **X** = East, **Y** = North, **Z** = Up.
   - `odom` is smooth and local to takeoff `(0, 0, 0)`.
2. **`base_link` — Drone Body Frame (FLU):**
   - **X** = Forward (nose), **Y** = Left wing, **Z** = Up.
   - Your `/cmd_vel` commands live here! (`linear.x > 0` always means "fly forward where the nose is pointing").
3. **`front_camera_optical` — OpenCV Image Frame:**
   - **X** = Right in image (`u` pixels), **Y** = Down in image (`v` pixels), **Z** = Out of the lens (depth).
4. **PX4 NED / FRD Frame (Inside Pixhawk only):**
   - **X** = North, **Y** = East, **Z** = **Down**!
   - Body is FRD (**F**orward, **R**ight, **D**own). `px4_offboard_bridge` translates ENU/FLU ↔ NED/FRD automatically.

### B. World ↔ Body 2D Rotation
If the drone nose is rotated by yaw angle $\psi$ relative to ENU East (`+X`):
- **World error `(dx, dy)` → Body FLU `(body_ex, body_ey)`** (used in [mission_controller_node.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/nodes/mission_controller_node.cpp)):
  $$\text{body\_ex} = dx \cos\psi + dy \sin\psi$$
  $$\text{body\_ey} = -dx \sin\psi + dy \cos\psi$$
- **Body FLU `(bx, by)` → World ENU `(wx, wy)`** (used in [mock_drone.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/mock_drone.cpp), [world_model_node.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/world_model_node.cpp), [ardupilot_mavros_bridge.cpp](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/ardupilot_mavros_bridge.cpp)):
  $$wx = bx \cos\psi - by \sin\psi$$
  $$wy = bx \sin\psi + by \cos\psi$$

### C. Extracting Yaw from a Quaternion
ROS `Odometry` stores 3D rotation as a quaternion `(x, y, z, w)` instead of Euler angles (to avoid gimbal lock). For mostly level flight, yaw $\psi$ is extracted via:
```cpp
double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
double yaw = std::atan2(siny_cosp, cosy_cosp);
```
And we always wrap angle differences `target_yaw - current_yaw` into `[-π, +π]` so the drone takes the shortest turn (never spinning `350°` left instead of `10°` right).

---

## 3. ROS 2 Plumbing Rules Used Across This Workspace

1. **Topics & Pub/Sub:** Nodes don't call each other's functions; they publish messages onto named topics (`geometry_msgs/TwistStamped`, `nav_msgs/OccupancyGrid`, or custom `.msg` types in [drone_interfaces](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/CMakeLists.txt)).
2. **QoS Compatibility (`SensorDataQoS` vs `Reliable`):**
   - High-rate camera/IMU streams use `rclcpp::SensorDataQoS()` (**Best Effort** — drop old frames rather than lagging).
   - **Rule:** If a publisher is `Best Effort`, a `Reliable` subscriber will receive **zero messages** silently! Always match `SensorDataQoS()` on image/IMU subscribers.
3. **Simulation Clock (`use_sim_time` + `create_timer`):**
   - Gazebo publishes its simulated clock onto `/clock`.
   - All flight/planning nodes use `this->create_timer(...)` (NOT `create_wall_timer`), so if Gazebo runs at `0.5x` speed or pauses, control loops pause/slow down identically.
   - **Pitfall we fixed:** Never do `this->now() - 10s` in a constructor when `use_sim_time:=true`, because before `/clock` arrives `this->now()` is `0.0` (`rclcpp::Time` throws on negative time!). Use `{0, 0, RCL_ROS_TIME}` + a boolean flag instead.

---

## 4. End-to-End Architecture & Dataflow

```mermaid
flowchart LR
  CAMF["Front RGB Camera"] -->|"/camera/front/image_raw"| FLOW["front_flow_node (3-axis FOE + 24-ray)"]
  CAMF -->|"/camera/front/image_raw"| DET["detector_node (10 Hz + Depth ONNX + /mono_scan)"]
  CAMD["Downward RGB Camera"] -->|"/camera/downward/image_raw"| DOWN["downward_vision_node (MAD flow + ArUco)"]
  DET -->|"/detections"| TRK["tracker_node (KF + Hungarian)"]
  TRK -->|"/tracked_objects"| DF["distance_fusion_node (k/h + wall IPM)"]
  TRK -->|"/tracked_objects"| COL["collision_predictor"]
  DF -->|"/tracked_objects_enriched"| WM["world_model_node (8s Static Memory)"]
  FLOW -->|"/flow_mono_scan"| DET
  DF -->|"/tracked_objects_enriched"| OM["obstacle_manager"]
  DET -->|"/mono_scan"| OCC["occupancy_manager (Pose-Synced Log-Odds + ESDF + Markers)"]
  WM -->|"/world_model"| OCC
  OCC -->|"/occupancy_grid"| ASTAR["path_planner (10 Hz ESDF A* + Cubic B-Spline)"]
  OCC -->|"/occupancy_markers"| RVIZ["RViz2 (delayed XCB 3-tier CUBE_LIST)"]
  MC["mission_controller"] -->|"/mission_waypoint"| ASTAR
  ASTAR -->|"/planned_path"| MC
  OM -->|"/obstacle_detected"| MC
  COL -->|"/collision_warning"| MC
  DOWN -->|"/landing_target"| MC
  DOWN -->|"/visual_odom"| SE["state_estimator"]
  MC -->|"/cmd_vel (Body FLU)"| HAL["Bridge: Gazebo / PX4 / ArduPilot / Mock"]
```

---

## 5. Deep Dive: Every Package & File

### Package 1: `drone_interfaces` — Custom Messages
- [Detection.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/Detection.msg) / [Detections.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/Detections.msg): Single-frame bounding box `(x, y, width, height)`, `(center_x, center_y)`, `label`, `confidence`, `stamp`.
- [TrackedObject.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/TrackedObject.msg) / [TrackedObjects.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/TrackedObjects.msg): Adds persistent `track_id`, Kalman-smoothed pixel velocity `(velocity_x, velocity_y)`, `estimated_distance`, and `threat_score`.
- [FlowStatus.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/FlowStatus.msg): Left/Center/Right sector Time-to-Collision (`left_ttc`, `center_ttc`, `right_ttc`), bilateral `steer_bias`, `center_distance_est`, `obstacle_looming`, and `texture_dropout` boolean.
- [WorldObject.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/WorldObject.msg) / [WorldObjects.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/WorldObjects.msg): Persistent objects projected into world ENU `(x_world, y_world)` with world velocities.
- [MonoScan.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/MonoScan.msg): 24-ray horizontal pseudo-LiDAR range scan (`angle_min`, `angle_increment`, `range_max`, `ranges[]`, `valid[]`) fused from optical-flow motion stereo, ground-plane projection, and optional monocular depth ONNX.
- [MissionState.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/MissionState.msg): Publishes drone FSM state string, active waypoint index/target, battery %, and failsafe flag.

---

### Package 2: `vision_pkg` — Monocular Perception

1. **[front_flow_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/front_flow_node.cpp)** *(Why this solves "No LiDAR")*
   - **How it works:** Subscribes to `/camera/front/camera_info` for real-lens intrinsic scaling, downscales to `320x240` grayscale, detects up to 90 corners (`cv::goodFeaturesToTrack`), and tracks them (`cv::calcOpticalFlowPyrLK`).
   - **3-Axis Gyro Compensation:** Subtracting full pinhole 3-axis rotational flow (`omega_x = -gyro_y, omega_y = -gyro_z, omega_z = gyro_x`) prevents turns or pitching from faking obstacles.
   - **Attitude- & IQR-Gated 24-Ray Scan (`/flow_mono_scan`):** When moving forward (`v_fwd > 0.35 m/s`) under steady attitude (`|gyro_z| < 0.60`, `|gyro_x|, |gyro_y| < 0.28`), shifts `(FOE_x, FOE_y)`, verifies divergence consistency across `>= 4` points via an IQR spread check (`q75 - q25 <= 0.45 * |med_div| + 0.35`), and outputs `24` motion-stereo range rays (`Z_k = v_fwd / div_k`), plus center-ROI Laplacian `texture_dropout` speed-caution flagging on blank uniform walls.

2. **[downward_vision_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/downward_vision_node.cpp)** *(Downward Camera)*
   - **Optical Flow Odometry (`/visual_odom`):** Subscribes to `/camera/downward/camera_info` (`fx/fy`), tracks ground corners (`320x240`), compensates roll/pitch gyro rates, and scales pixel velocity into meters/sec using Pixhawk barometer height `max(0.5, z)` (clamped at `0.5m` so ground noise never explodes velocity).
   - **ArUco Precision Landing (`/landing_target`):** Detects `DICT_4X4_50` marker ID `0` on the floor using OpenCV `cv::aruco::ArucoDetector`. From the `0.90m` marker's apparent pixel width, it computes body-frame offset `(x_fwd, y_left)` and height `est_alt` so `mission_controller` centers cleanly on touchdown.

3. **Modular `DetectorNode` (`pluginlib IDetector` + `MonoScanBuilder` + Composable `LifecycleNode`)**
   Instead of a single 800-line file, detection is split cleanly into four ~100-line files under `src/perception/vision_pkg/`:
   - `IDetector` plugins (`plugins.xml`): [gazebo_color_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/gazebo_color_detector.cpp) (`GazeboColorDetector`), [floor_seam_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/floor_seam_detector.cpp) (`FloorSeamDetector`), and [yolo_onnx_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/yolo_onnx_detector.cpp) (`YoloOnnxDetector`).
   - Pseudo-LiDAR range fusion: [mono_scan_builder.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/core/mono_scan_builder.cpp) converts boxes using shared `drone_common/monocular_ipm.hpp`, fuses `/flow_mono_scan`, and optionally scales a depth ONNX model.
   - Orchestrator node: [detector_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/detector_node.cpp) loads the selected `IDetector` plugin at runtime via `pluginlib::ClassLoader`, runs the `depth=1` worker thread as a composable `LifecycleNode` (`auto_start:=true`), validates parameters, and publishes FPS health to `/diagnostics`.

4. **[obstacle_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/obstacle_manager.cpp)**
   - Filters `/tracked_objects_enriched` by confidence (`>= 0.5`), valid finite distance (`0 < dist <= 2.5m`), and consecutive hits (`min_track_hits = 2`) before setting `/obstacle_detected = true`.
   - Includes a `200ms` cleanup timer so `/obstacle_detected` clears automatically if tracks expire or upstream stops.

5. **[camera_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/camera_node.cpp)**
   - Dummy black-frame publisher used **only** when `use_stub_camera:=true` (in `simulation.launch.py` with `mock_drone`). Disabled in Gazebo & hardware so it never conflicts with real cameras.

---

### Package 3: `tracking_pkg` — Persistent IDs & Threat Prediction

1. **[tracker_node.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/src/core/track_manager.cpp)** *(Kalman Filter + Hungarian Matching)*
   - **Why not Nearest-Neighbor + `(x_now - x_prev)/dt`?** Greedy nearest-neighbor swaps IDs when two people cross, and single-step finite differences amplify 1-pixel bounding-box jitter into `100+ px/s` spikes.
   - **What it does:** Each track maintains a 2D **Constant-Velocity Kalman Filter** (`cx, cy, vx, vy` + covariance `P`). On each frame, `predict(dt)` projects every track forward using the detection timestamp `dt`, then the **Hungarian (Kuhn-Munkres) algorithm** finds the globally optimal one-to-one assignment minimizing total distance across all tracks and detections, and `update()` smoothly updates positions and velocities.

2. **[collision_predictor.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/src/collision_predictor.cpp)**
   - Combines **3 signals** into `/collision_warning`:
     1. **2D Bounding-box expansion:** Triggers only when `area >= min_area` AND relative area growth `>= 0.08/s` (`>= 0.35/s` rapid growth), ignoring pure lateral pixel sweep caused when the drone turns!
     2. **3D Closest Point of Approach (CPA):** On `/world_model`, solves for future collision time $t_{\text{cpa}} = -\frac{\mathbf{r}\cdot\mathbf{v}_{\text{rel}}}{\|\mathbf{v}_{\text{rel}}\|^2}$. If $0 < t_{\text{cpa}} \le 2.0\,\text{s}$ and minimum miss distance $\|\mathbf{r} + \mathbf{v}_{\text{rel}} t_{\text{cpa}}\| < 1.2\,\text{m}$, fires warning!
     3. **Front Optical Flow Urgent TTC:** Triggers if `flow_status.obstacle_looming && center_ttc < 1.8s`.

---

### Package 4: `navigation_pkg` — Distance, Threat & Pose Fusion

1. **[distance_fusion_node.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/distance_fusion_node.cpp)**
   - Subscribes to `/tracked_objects`, `/odom`, `/imu/data`, and `/camera/front/camera_info`. Uses calibrated pinhole scaling $d = k / h_{\text{px}}$ for `person` (`500/h`) and `pillar` (`1040/h`), while evaluating `"wall"` tracks strictly via **pure floor-contact IPM** (horizon `horizon_y` adjusted by camera pitch; returning `25.0 m` / `threat = 0.0` when `y_bot <= horizon_y + 24.0` so distant corridor walls never hallucinate false `2.7 m` obstacles).
   - Scores `threat_score` `[0..1]` from closing box expansion, proximity `< 2.5m`, and pixel velocity.
2. **[state_estimator.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/state_estimator.cpp)**
   - Blends horizontal velocities `(vx, vy)` from `/odom` + `/visual_odom` (never overwriting global position!) and aligns `/imu/data` yaw with initial `imu_yaw_offset_` before publishing `/local_pose` at `50 Hz`.
3. **[local_map_builder.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/local_map_builder.cpp)** & **[path_executor.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/path_executor.cpp)**
   - Builds a `40x40` (`0.5m`) local grid for visualization (`local_map`) and provides an optional body-frame velocity follower (`/executor/cmd_vel`).

---

### Package 5: `world_model_pkg` — Spatial Memory & Inflated Costmap

1. **[world_model_node.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/world_model_node.cpp)**
   - Projects detected objects `(center_x, estimated_distance)` through camera intrinsics $f_x = \frac{W}{2 \tan(\text{HFOV}/2)}$ into ENU `odom` coordinates `(x_world, y_world)`, dropping noisy observations beyond `max_tracked_range` (`10.0 m`).
   - Stores tracked static walls/pillars with **`8.0s` static memory** (while moving `"person"` tracks decay in `1.5s` with linear occlusion prediction).
   - **Why bounded static memory matters:** Turning sideways makes a nearby wall leave your front camera FOV so A\* remembers it briefly, while decaying in `8.0s` avoids permanently trapping corridors from stale estimates.

2. **[log_odds_grid.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/core/log_odds_grid.cpp) & [occupancy_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/occupancy_manager.cpp)**
   - Builds a **world-fixed `200x200` (`0.40m/cell`, `80x80m`) Log-Odds grid** in Gazebo (or `120x120` `@ 0.25m` standalone) using a 60-entry `pose_history_` ring buffer (`lookup_pose(scan.header.stamp)`) so yawing never smears raycasts!
   - Requires **multi-frame Log-Odds confirmation** (`log_odds_hit = 0.42`, `log_odds_miss = 0.45`, `log_odds_thresh = 0.80` -> `2+` consistent hits needed before turning lethal red, suppressing single-frame glitches) + OpenCV `cv::distanceTransform` (`DIST_L2`) ESDF inflation + dilated `obstacle_top_z`:
     - Raw physical obstacle cell (`frow == 0`) → cost `100` (strictly impassable wall core)
     - Inside `robot_radius = 0.80m` → soft lethal buffer `95..99` (allows strictly outward escape without wall-tunneling)
     - From `0.80m` to `inflation_radius = 2.40m` → smooth ESDF gradient `93 → 15`
   - Publishes 3-tier shader-free `CUBE_LIST` markers on `/occupancy_markers` (Red core `frow == 0`, Coral `cost >= 95`, faint Amber `cost >= 50`) when RViz2 is subscribed (skipped cleanly in headless flight!), avoiding GLSL 120 `Map` shader errors on WSLg/Mesa.

---

### Package 6: `planning_pkg` — 3D Lazy Theta\*, ESDF Relaxation & Cubic B-Spline Planning

1. **[lazy_theta_star_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/plugins/lazy_theta_star_planner.cpp), [esdf_astar_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/plugins/esdf_astar_planner.cpp) & [search_arena.hpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/include/planning_pkg/search_arena.hpp)**
   - Runs **3D 8-connected any-angle Lazy Theta\*** (`PlannerSearchArena` with `O(1)` generation-counter resets) at `10 Hz` with strictly outward inflated-start escape (`c < 100`, `c <= cur_c`, `<= 3.5` cells) so it can escape buffer zones without ever tunneling through `cost = 100` wall cores, and trades off horizontal detours vs. climbing over low climbable barriers (`HeightMapGrid`).
   - Runs EGO-style `elasticRelax` ESDF corridor centering and smooths line-of-sight vertices into a collision-checked **Uniform Cubic B-Spline** path, preserving snapped safe goals (`goal_snapped`) outside lethal corners.

2. **[behavior_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/behavior_manager.cpp)** & **[avoidance_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/avoidance_planner.cpp)**
   - Safety priority order: Critical Battery (`<15%` → `LAND`), Low Battery (`<30%` → `RETURN_HOME`), Highest-Risk Tracked Obstacle (`AVOID_LEFT` / `AVOID_RIGHT`), Optical Flow Balance, `COLLISION_WARNING` (`CLIMB`), else `FOLLOW_MISSION`.
   - Uses `0.6s` dwell hysteresis between avoidance maneuvers so it doesn't chatter while rotating.

---

### Package 7: `mission_pkg` (`isdc_autonomy`) — Flight State Machine & Sim World

1. **[mission_controller_node.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/nodes/mission_controller_node.cpp)** & **[terrain_follower.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/terrain_follower.cpp)**
   - **6-State FSM:** `TAKEOFF` → `FLY_TO_WAYPOINT` ↔ `HOVER` → `RETURN_HOME` → `LAND`, plus `AVOID_OBSTACLE` emergency shield (`wall` emergency threshold `1.25 m` in `ObstacleManager`).
   - **In-FOV Yaw Gate & 20 Hz Safety Bubble (`SafetyBubble::apply` + `TerrainFollower`):** Holds horizontal speed near turn maneuvers until facing inside front camera cone, shrinks lookahead near clutter, accepts frontier paths making forward dot-product progress (`PursuitController::selectLookahead`), projects out inward velocity + adds tangential wall-slide against `/occupancy_grid` (`cost >= 40` / `60` tuned) ESDF gradients, damps forward motion inside `/mono_scan` braking distances, bounds `TerrainFollower::computeTargetWorldZ` against `base_terrain_z` + rooftop hold, and caps speed on `texture_dropout`.
   - **3-Level Odometry Watchdog:** `odom_age < 0.5s` (`NONE`) → `0.5–1.0s` (`FREEZE`) → `1.0–3.0s` (`HOVER`) → `> 3.0s` (`EMERGENCY_LAND`).
   - **No-LiDAR Safe Landing (`LAND`):** Uses `/landing_target` visual centering (`±0.6 m/s`) while descending at `>= 0.25 m/s`, and stops cleanly when `fcu_land_detected_` (from PX4/ArduPilot) OR `current_z_ < 0.12`.
2. **[mock_drone.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/mock_drone.cpp)**, **[twist_relay.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/twist_relay.cpp)**, **[moving_obstacle.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/moving_obstacle.cpp)**, **[generate_terrain.py](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/scripts/generate_terrain.py)**, **[mars_arena.sdf](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/worlds/mars_arena.sdf)**:
   - `mock_drone`: 50 Hz body-frame kinematic integrator for fast headless testing.
   - `twist_relay`: forwards `TwistStamped` (`/cmd_vel`) → `Twist` (`/gz_cmd_vel`) for Gazebo `VelocityControl`.
   - `moving_obstacle`: drives Gazebo's yellow `moving_person` actor back and forth and publishes simulated `/battery`.
   - `mars_arena.sdf`: `80x80m` (`[-40, +40]`) custom CAD maze (`arena7575.STL`) + undulating textured hills (`arena7575_hills.obj` + binary collider `arena7575_hills_col.stl`), 3 pillars, `moving_person`, `DICT_4X4_50` ArUco `landing_pad` at `(0,0)`, and `isdc_drone` with IMU + front/downward RGB cameras.

---

### Package 8: `autopilot_bridge_pkg` & `firmware/esp32_microros` — Real Hardware HAL

Look at how clean switching flight stacks is: `mission_controller` never changes—only the bridge changes!

- **ArduPilot Version ([ardupilot_mavros_bridge.cpp](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/ardupilot_mavros_bridge.cpp)):**
  - Streams `/mavros/setpoint_velocity/cmd_vel` (rotates body FLU `/cmd_vel` → world ENU) at `20 Hz` using `GUIDED` mode (supports `EK3_SRC1_POSXY=6` ExternalNav; `GUIDED_NOGPS` rejects velocity setpoints!).
  - Forwards `/visual_odom` → `/mavros/vision_pose/pose` and `/mono_scan` → `/mavros/obstacle/send` (`LaserScan` -> `MAVLink OBSTACLE_DISTANCE` via `PRX1_TYPE=2`, emitting `NaN` for invalid rays).
  - Reads `/mavros/extended_state` (`landed_state == 1`) → `/land_detected` and converts `/landing_target` into angular `LandingTarget` (`VISION_FIDUCIAL`).
- **PX4 Version ([px4_offboard_bridge.cpp](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/px4_offboard_bridge.cpp)):**
  - Streams `OffboardControlMode` (`velocity = true`) + `TrajectorySetpoint` (converts body FLU → world ENU → PX4 NED!).
  - When `gps_denied:=true` (`relay_visual_odom`), forwards finite-guarded `/visual_odom` (ENU) → `/fmu/in/vehicle_visual_odometry` (PX4 NED with unit quaternion + non-zero variances for `EKF2_EV_CTRL` fusion), and relays `/mono_scan` → `/fmu/in/obstacle_distance` for `CP_DIST`.
  - Converts `VehicleOdometry` NED/FRD → ROS ENU `/odom`, `VehicleLandDetected` → `/land_detected`, `/landing_target` → `/fmu/in/landing_target_pose`.
- **ESP32 ([esp32_microros.ino](file:///home/vedan/autonomous_drone_ws/firmware/esp32_microros/esp32_microros.ino)):**
  - Subscribes to `/mission_state_str` (Blue = Takeoff, Green = Fly/Hover, Yellow = Avoid/RTL, Red = Land/Failsafe, Buzzer = RPi timeout `>2s`) and `/esp32/payload_cmd` (PWM servo angle).

---

## 6. Hands-On Learning & Debugging Commands

Run Gazebo (`ros2 launch launch_pkg gazebo.launch.py`) in Terminal 1, then open Terminal 2 (remember to `source /opt/ros/lyrical/setup.bash && source ~/autonomous_drone_ws/install/setup.bash`) and inspect the live system:

1. **See the live TF coordinate tree:**
   ```bash
   ros2 run tf2_tools view_frames
   ```
2. **Watch the monocular optical-flow Time-to-Collision live:**
   ```bash
   ros2 topic echo /flow_status
   ```
3. **Watch detected objects, Kalman tracks, and world memory:**
   ```bash
   ros2 topic echo /detections
   ros2 topic echo /tracked_objects_enriched
   ros2 topic echo /world_model
   ```
4. **Verify A\* rerouting & mission state:**
   ```bash
   ros2 topic echo /mission_state
   ros2 topic hz /planned_path
   ```
5. **Test operator failsafe / RTL live in Gazebo:**
   ```bash
   ros2 topic pub --once /return_home std_msgs/msg/Bool "{data: true}"
   ```
6. **Run the full automated test suite (checks everything end-to-end):**
   ```bash
   python3 ~/autonomous_drone_ws/run_full_sim_test.py
   ```
