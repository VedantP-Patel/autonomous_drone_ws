# System Architecture (`autonomous_drone_ws`)

This workspace implements a **Zero-LiDAR, Dual-Monocular + Barometer + IMU** autonomous drone stack targeting **Raspberry Pi 4B/5** paired with a **Pixhawk 6C Mini** (both **ArduPilot/MAVROS** and **PX4/uXRCE-DDS** HAL backends).

---

## 1. REP-144 Workspace Layers

| Layer | Directory | Packages | Role |
| :--- | :--- | :--- | :--- |
| **Interfaces** | `src/interfaces/` | `drone_interfaces` | Pure ROS 2 `.msg` definitions (`Detection`, `TrackedObject`, `BehaviorCommand`, etc.) |
| **Common** | `src/common/` | `drone_common` | Shared grid math, monocular IPM projection, lifecycle & diagnostic helpers |
| **Perception** | `src/perception/` | `vision_pkg`, `tracking_pkg` | `pluginlib` detectors, optical flow TTC + 4-quadrant AGL/slope estimators, Kalman+Hungarian MOT, CPA collision predictor |
| **Navigation** | `src/navigation/` | `navigation_pkg`, `world_model_pkg` | Sloped monocular IPM fusion, local pose fusion, 2.5D ESDF + terrain/top heightmap + world memory |
| **Planning** | `src/planning/` | `planning_pkg` | `pluginlib` 3D `LazyThetaStarPlanner` & `EsdfAStarPlanner`, elastic ESDF relaxation + C2 B-spline smoother, behavior arbitration |
| **Control** | `src/control/` | `mission_pkg` (`isdc_autonomy`) | 3D pure-pursuit tracker, `TerrainFollower` AGL/rooftop hold, tangential `SafetyBubble`, failsafe watchdog, flight FSM |
| **Hardware** | `src/hardware/` | `autopilot_bridge_pkg` | ArduPilot MAVROS & PX4 Offboard uXRCE-DDS HALs + FCU parameter baselines |
| **Bringup** | `src/bringup/` | `launch_pkg` | Gazebo, Simulation, ArduPilot, PX4, and Pi 4B composable zero-copy launch files |
| **Tests** | `src/tests/` | `system_tests` | Multi-node system test helpers |

---

## 2. Coordinate Frames (REP-103 / REP-105)

```text
odom (world ENU: +X East/North-forward, +Y Left, +Z Up)
 └── base_link (drone body FLU: +X Nose, +Y Left, +Z Up)
      ├── front_camera_link (+0.25m, 0, 0; FLU)
      │    └── front_camera_optical (REP-103 optical: +X Right, +Y Down, +Z Forward)
      └── downward_camera_link (0, 0, -0.06m; pitched +90 deg down)
```

- Planar motion and yaw heading use `tf2::getYaw` / `Eigen::Rotation2Dd`.
- Camera ray projection uses `image_geometry::PinholeCameraModel`.
- Heading wrap/shortest angular error always uses `angles::shortest_angular_distance`.

---

## 3. Dataflow & Safety Hierarchy

```mermaid
flowchart LR
  C1["Front Camera (/camera/front/image_raw)"] --> D["DetectorNode (distance + top_z)"]
  C1 --> FF["FrontFlowNode (/flow_mono_scan + /front_terrain_cue)"]
  C2["Downward Camera (/camera/downward/image_raw)"] --> DV["DownwardVisionNode (/visual_odom + /terrain_agl + /landing_target)"]
  D & DV & FF -->|/mono_scan + /terrain_agl| OM["OccupancyManagerNode (2.5D /occupancy_grid + /height_map)"]
  D -->|/detections| T["TrackerNode (cv::KalmanFilter)"]
  T -->|/tracked_objects| DF["DistanceFusionNode"]
  DF -->|/tracked_objects_enriched| OM
  DF --> CP["CollisionPredictorNode (/collision_warning)"]
  OM -->|/occupancy_grid + /height_map| PP["PathPlannerNode (3D LazyTheta* / A* + Elastic B-Spline)"]
  PP -->|/planned_path (3D x,y,z)| MC["MissionControllerNode (TerrainFollower + SafetyBubble)"]
  CP & OM & BT["/battery"] --> BM["BehaviorManagerNode (/behavior_command)"]
  BM & DV & FF --> MC
  MC -->|/cmd_vel| HAL["PX4 / ArduPilot / Gazebo Bridge"]
```

### Priority Order Inside `MissionController`
1. **Critical Odometry Watchdog (`FailsafeMonitor`):** `FREEZE` -> `HOVER` -> `EMERGENCY_LAND`.
2. **Battery Failsafe:** `< 15%` -> immediate `LAND`; `< 30%` -> `RETURN_HOME`.
3. **Physical ESDF Safety Bubble (`SafetyBubble` + `TerrainFollower`):** Tangential + radial repulsion (`cost >= 40`), forward monocular scan braking, `0.95 m` min-AGL floor guard, and downward rooftop hold when passing over low obstacles.
4. **Autonomous State Machine (`switch (state_)`):** `TAKEOFF` -> `FLY_TO_WAYPOINT` / `AVOID_OBSTACLE` -> `HOVER` -> `RETURN_HOME` -> `LAND`.

---

## 4. Runtime Quality & Supervision

- **Lifecycle (`rclcpp_lifecycle`):** Core nodes expose `on_configure`, `on_activate`, `on_deactivate`, `on_cleanup`, `on_shutdown` with `auto_start:=true` default so `ros2 run` works standalone while `launch_pkg` can coordinate ordered startup.
- **Composable Zero-Copy (`rclcpp_components`):** All 13 core runtime nodes (`DetectorNode`, `FrontFlowNode`, `DownwardVisionNode`, `TrackerNode`, `CollisionPredictor`, `StateEstimator`, `DistanceFusionNode`, `LocalMapBuilder`, `WorldModelNode`, `OccupancyManager`, `BehaviorManager`, `PathPlannerNode`, `MissionControllerNode`) compile as component shared libraries and launch inside 2 `component_container_mt` processes (`pi4b_composable.launch.py`) with `use_intra_process_comms: True` on Raspberry Pi 4B.
- **Health Monitoring (`diagnostic_updater`):** Nodes publish live frequencies, staleness watchdogs, and FCU link status to `/diagnostics`.

---

## 5. Power & Thermal Design

- **OpenCV Thread Contention Prevention:** Each node caps its local `cv::setNumThreads(...)` (`1` on `front_flow_node`, `downward_vision_node`, `occupancy_manager`; `2` on `detector_node`), preventing N nodes from spawning `20 x N` pthreads that fight for cache and boost CPU power.
- **Algorithmic Rate Decoupling:** `front_flow_node` and `downward_vision_node` gate PyrLK to `20.0 Hz`, while `downward_vision_node` decouples ArUco marker detection to `6.0 Hz` and `occupancy_manager` updates the ESDF map on a `5 Hz` ROS-clock timer — preserving real-world control timing cleanly while keeping Raspberry Pi 4B CPU within safe thermal margin under active cooling.
