# Zero-to-Autonomy Engineering Book (`autonomous_drone_ws`)

**A 60-Hour (5 Days × 12 Hours/Day) Deep Systems Manual for C++ Intermediate+ & ROS 2 Basics+ Engineers**

> Target Stack: **Raspberry Pi 4B (BCM2711 Cortex-A72)** · **Pixhawk 6C Mini (PX4 / ArduPilot)** · **Dual 2D Monocular Cameras + Barometer + ESP32** · **Zero LiDAR**

---

## Pedagogical Philosophy

This is not a beginner syntax tutorial. It assumes you know C++ classes, templates, `std::unique_ptr`, lambdas, and basic ROS 2 publishers/subscribers/launch files.

Every chapter follows a four-beat engineering arc inspired by **Red Blob Games**, **Freya Holmér**, **Sebastian Lague**, **Mike Acton (Data-Oriented Design)**, and **Rockstar North** (fitting *GTA V* into a 256 MB PS3 and *GTA VI*-scale streaming onto PS5 console budgets):

1. **The Base Model** — Strip the problem down to pure geometry, physics, or memory first.
2. **The Naive Trap** — See the exact failure mode or allocation spike that kills naive code in Gazebo or on a Pi 4B.
3. **The Architectural Insight** — Walk through the production code in this repository line by line to see how the trap is broken.
4. **"Suddenly WOW" + Beat My Code** — Observe how simple local rules compose into full 2.5D/3D maze flight, inspect **Real Bug War Stories** from this workspace's git history, and tackle Senior Upgrade Challenges designed so *you can surpass the current codebase*.

---

## 60-Hour (5-Day) Study Schedule

| Day | Hours | Volume | Core Chapters | Lab & Milestone |
| :---: | :---: | :--- | :--- | :--- |
| **Day 1** | **12 h** | [day1_foundations_and_contracts.md](file:///home/vedan/autonomous_drone_ws/docs/book/day1_foundations_and_contracts.md) | **Ch 1** Zero-LiDAR Bet · **Ch 2** Rockstar Pi 4B Budget · **Ch 3** REP-103/105 Frames · **Ch 4** `drone_interfaces` & `drone_common` · **Ch 5** ADRs | Audit zero-copy SHM & IPM math by hand |
| **Day 2** | **12 h** | [day2_vision_and_tracking.md](file:///home/vedan/autonomous_drone_ws/docs/book/day2_vision_and_tracking.md) | **Ch 6** Plugin Detection (`IDetector`) · **Ch 7** Forward PyrLK Looming & Slope · **Ch 8** Downward Motion-Scaled AGL & ArUco · **Ch 9** `MonoScanBuilder` Ray Fusion · **Ch 10** `cv::KalmanFilter` + Hungarian MOT + CPA Threat | Benchmark pyramid swap & detect-by-flow edge cases |
| **Day 3** | **12 h** | [day3_navigation_and_costmaps.md](file:///home/vedan/autonomous_drone_ws/docs/book/day3_navigation_and_costmaps.md) | **Ch 11** `LogOddsGrid` Probabilistic Mapping + 2D ESDF · **Ch 12** `OccupancyManager` + `ObstacleManager` Hysteresis · **Ch 13** `WorldModelNode` + `StateEstimator` EKF + `LocalMapBuilder` | Trace 200x200 terrain hill occlusion & ESDF dilation |
| **Day 4** | **12 h** | [day4_planning_control_and_sim.md](file:///home/vedan/autonomous_drone_ws/docs/book/day4_planning_control_and_sim.md) | **Ch 14** 3D `LazyThetaStar` + `PlannerSearchArena` · **Ch 15** Elastic ESDF Relaxation + C2 B-Spline Smoother · **Ch 16** `BehaviorManager` & `AvoidancePlanner` · **Ch 17** `MissionController` (`Pursuit`, `SafetyBubble`, `TerrainFollower`, `Failsafe`) · **Ch 18** Gazebo Arena, CAD Mesh Normals & War Stories | Run full `arena7575` 5-leg 3D hill tour & inspect RViz2 |
| **Day 5** | **12 h** | [day5_hardware_and_verification.md](file:///home/vedan/autonomous_drone_ws/docs/book/day5_hardware_and_verification.md) | **Ch 19** PX4 uXRCE-DDS Bridge (ENU↔NED) · **Ch 20** ArduPilot MAVROS Bridge · **Ch 21** ESP32 micro-ROS Hardware Safety Node · **Ch 22** 31-Check Test Harness, Release Performance & Real-Flight Readiness | Execute `colcon test` + `run_full_sim_test.py` + `pi4b_composable` |

---

## Companion Docs & System Graph

- [ARCHITECTURE.md](file:///home/vedan/autonomous_drone_ws/ARCHITECTURE.md) — Concise REP-144 layer table, Mermaid dataflow diagram, priority hierarchy, and power summary.
- [TEACHING_GUIDE.md](file:///home/vedan/autonomous_drone_ws/TEACHING_GUIDE.md) — Condensed quick-reference index linking topics, key parameters, and hardware flags.
- [AI_TUTOR_PROMPT.md](file:///home/vedan/autonomous_drone_ws/AI_TUTOR_PROMPT.md) — System prompt for loading another AI assistant with the exact file-by-file teaching sequence of this repository.
- [README.md](file:///home/vedan/autonomous_drone_ws/README.md) — Top-level build, launch, and test commands.

### End-to-End Pipeline Cheat Sheet

```mermaid
flowchart TB
  subgraph "Day 1: Hardware & Contracts"
    C1["Front Cam (/camera/front/image_raw)"]
    C2["Down Cam (/camera/downward/image_raw)"]
    IF["drone_interfaces + drone_common"]
  end
  subgraph "Day 2: Vision & Tracking (Pi 4B Budget)"
    D["DetectorNode (IDetector) -> /detections + /mono_scan"]
    FF["FrontFlowNode (320x240 PyrLK) -> /flow_mono_scan + /front_terrain_cue"]
    DV["DownwardVisionNode -> /terrain_agl + /visual_odom"]
    TR["TrackerNode (Kalman+Hungarian) -> DF -> CollisionPredictor"]
  end
  subgraph "Day 3: Navigation & 2.5D Memory"
    SE["StateEstimator -> /local_pose"]
    OM["OccupancyManager (LogOdds + ESDF) -> /occupancy_grid + /height_map"]
    WM["WorldModelNode -> /world_model"]
  end
  subgraph "Day 4: Planning & Flight Control"
    PP["PathPlannerNode (LazyTheta* + Elastic B-Spline) -> /planned_path"]
    BM["BehaviorManagerNode -> /behavior_command"]
    MC["MissionController (Pursuit + TerrainFollower + SafetyBubble) -> /cmd_vel"]
  end
  subgraph "Day 5: FCU & Verification"
    PX["px4_offboard_bridge (NED uXRCE-DDS)"]
    AP["ardupilot_mavros_bridge (MAVROS)"]
    ESP["ESP32 micro-ROS Watchdog"]
  end

  C1 --> D & FF
  C2 --> DV
  D --> TR
  D & DV & FF --> OM
  TR --> OM & WM
  DV --> SE
  SE & OM --> PP --> MC
  BM --> MC
  MC --> PX & AP & ESP
```

---

## Pre-Flight Environment Setup (Once Before Day 1)

```bash
cd /home/vedan/autonomous_drone_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source /home/vedan/autonomous_drone_ws/install/setup.bash
```

Note that [colcon.defaults](file:///home/vedan/autonomous_drone_ws/colcon.defaults) automatically enforces `-DCMAKE_BUILD_TYPE=Release`, so C++ loops run with full `-O3` optimizations rather than accidental Debug overhead.
