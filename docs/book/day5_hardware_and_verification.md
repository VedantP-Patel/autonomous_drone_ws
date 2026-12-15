# Day 5 (Hours 49–60): Dual Autopilot HAL, ESP32 Co-Processor & Verification

> **Reading Budget:** 12 Hours · **Chapters 19–22** · **Packages Covered:** `autopilot_bridge_pkg`, `firmware/esp32_microros`, `launch_pkg`, `system_tests`, `run_full_sim_test.py`

---

## Chapter 19 (Hours 49–52): PX4 Offboard Micro XRCE-DDS Bridge (`px4_offboard_bridge`)

### 19.1 The Coordinate Trap: PX4 NED/FRD vs. ROS 2 ENU/FLU
Every upper node in `autonomous_drone_ws` thinks in standard ROS **ENU** (`+X East`, `+Y North`, `+Z Up`, body **FLU**: `+X Nose`, `+Y Left`, `+Z Up`). **PX4 FMUv6C** inside a **Pixhawk 6C Mini** speaks **NED / FRD** (`+X North`, `+Y East`, `+Z Down`, body **FRD**: `+X Nose`, `+Y Right`, `+Z Down`) over Micro XRCE-DDS (`/fmu/...`).

Read [px4_offboard_bridge.cpp](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/px4_offboard_bridge.cpp#L65-L91) and [L293-L322](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/px4_offboard_bridge.cpp#L293-L322):
1. **State Translation (`VehicleOdometry -> /odom`):**
   - `odom.x = msg.position[1]` (East = NED `y`)
   - `odom.y = msg.position[0]` (North = NED `x`)
   - `odom.z = -msg.position[2]` (Up = `-NED z`)
   - Yaw wraps cleanly: `enu_yaw_ = angles::from_degrees(90.0) - yaw_ned`.
2. **Command Translation (`Body FLU /cmd_vel -> NED TrajectorySetpoint`):**
   - Rotates body `(bx, by)` into ENU `(enu_x, enu_y)` via `Eigen::Rotation2Dd(enu_yaw_)`.
   - Swaps components into PX4 velocity `{enu_v.y(), enu_v.x(), -bz}` (`{North, East, Down}`) and negates yaw rate `-wz`!
3. **20 Hz Heartbeat Proof & Fail-Safe Timeout (`cmd_timeout_sec = 0.5`):** PX4 refuses to enter or stay in `OFFBOARD` mode unless `OffboardControlMode` (`velocity = true`) and `TrajectorySetpoint` arrive continuously (>2 Hz). If `/cmd_vel` goes stale (`> 0.5 s`), `px4_offboard_bridge` commands `[0, 0, 0]` zero velocity instead of crashing!
4. **GPS-Denied VIO & Precision Landing:** Forwards `/visual_odom` -> `/fmu/in/vehicle_odometry` (PX4 NED with explicit variances `[0.05, 0.05, 0.25]`), `/mono_scan` -> `/fmu/in/obstacle_distance`, and `/landing_target` -> `/fmu/in/landing_target_pose` (FRD `y_rel = -target.y`).
5. **Tuning Baseline:** Loaded from [px4_6c_mini.params](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/config/px4_6c_mini.params) via [px4_autonomy.launch.py](file:///home/vedan/autonomous_drone_ws/src/bringup/launch_pkg/launch/px4_autonomy.launch.py) (`use_composable:=true` default on Pi 4B!).

---

## Chapter 20 (Hours 52–54.5): ArduPilot MAVROS Bridge (`ardupilot_mavros_bridge`)

Read [ardupilot_mavros_bridge.cpp](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/src/ardupilot_mavros_bridge.cpp#L120-L296) and notice how **ArduCopter** differs from PX4 while preserving **100% identical upper autonomy**:
- Uses **`GUIDED`** (when external vision/local pose feeds EKF3 `EK3_SRC1_POSXY=6`) or `GUIDED_NOGPS` (`no_position_mode:=true`), rotating body FLU `/cmd_vel` -> world ENU `/mavros/setpoint_velocity/cmd_vel` via `Eigen::Rotation2Dd(current_yaw_)` at `20 Hz`.
- Converts `/landing_target` (meters FLU offset `(x, y)` at `z` AGL) into ArduPilot's `VISION_FIDUCIAL` `LandingTarget` angular deflection (`angle[0] = atan2(-y, z)`, `angle[1] = atan2(-x, z)`).
- Relays `/visual_odom` -> `/mavros/vision_pose/pose` and `/mono_scan` -> `/mavros/obstacle/send` (`LaserScan`).
- Exposes `/diagnostics` via `diagnostic_updater::Updater` flagging `MAVROS FCU disconnected`, `Velocity cmd stale (hovering)`, or `MAVROS FCU active`!
- Config baselines live in [ardupilot_6c_mini.param](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/config/ardupilot_6c_mini.param) + [mavros_6c_mini.yaml](file:///home/vedan/autonomous_drone_ws/src/hardware/autopilot_bridge_pkg/config/mavros_6c_mini.yaml), launched by [ardupilot_autonomy.launch.py](file:///home/vedan/autonomous_drone_ws/src/bringup/launch_pkg/launch/ardupilot_autonomy.launch.py).

---

## Chapter 21 (Hours 54.5–57): Hardware Reflexes — ESP32 micro-ROS Co-Processor

Read [esp32_microros.ino](file:///home/vedan/autonomous_drone_ws/firmware/esp32_microros/esp32_microros.ino#L1-L100):
When your Raspberry Pi 4B is busy running OpenCV/planner threads, an external **$5 ESP32 over UART/USB (`micro_ros_agent`)** acts as an independent hardware witness:
- Subscribes to `/mission_state_str` and drives GPIO RGB pins (`25, 26, 27`): **Red** (`LAND`/`FAILSAFE`), **Yellow** (`AVOID`/`RETURN_HOME`), **Green** (`FLY`/`HOVER`), **Blue** (`TAKEOFF`).
- Watches `millis() - last_rpi_msg_ms > WATCHDOG_TIMEOUT_MS` (`2000 ms`): if the companion computer hangs or crashes in mid-air, GPIO `14` sounds the onboard buzzer immediately!
- Drives GPIO `13` PWM payload servo via `/esp32/payload_cmd` and publishes `/esp32/heartbeat` at `2 Hz`.

---

## Chapter 22 (Hours 57–60): Full-Stack Verification, Release Metrics & Real-Flight Readiness

### 22.1 The Three-Tier Test Pyramid (`colcon test` -> `run_full_sim_test.py` -> Gazebo 3D Hills)
A real autonomy stack must be testable in **milliseconds** in pure C++ before spending 6 minutes in Gazebo:
1. **Pure-C++ `ament_cmake_gtest` Suite (`colcon test`):** Exercises `drone_common`, `TrackManager` Kalman/Hungarian, `LogOddsGrid` raycasting + ESDF + `HeightMapGrid`, `LazyThetaStarPlanner` + `PathSmoother`, `SafetyBubble` + `PursuitController` + `TerrainFollower` + `FailsafeMonitor` (plus ROS lint/format checks). Verified latest run: **39 tests executed, 0 errors, 0 failures** (`cppcheck` skipped cleanly in `drone_common`).
2. **Multi-Node Scenario Binaries ([system_tests](file:///home/vedan/autonomous_drone_ws/src/tests/system_tests/src/mission_test.cpp)) & 31-Check Suite (`run_full_sim_test.py`, Tests `1a–13b`):** Verified all **31 checks passing** (`Test 1a–13b`, incl. `Test 1f` optical flow TTC `0.73s`, `Test 13a` downward AGL `4.00m`, `Test 13b` hill `HeightMapGrid` `max_z=3.25m`, battery priority override, and watchdog `FREEZE -> HOVER -> EMERGENCY_LAND`).
3. **Full Release-Mode Gazebo `arena7575` Hills Flight Verification (Logged Run):**
   - `GRID_SHAPE: (200, 200, 0.4)` (`80m x 80m` world-fixed 2.5D costmap + elevation grid)
   - Completed corner tour (`WP0 NW (-32.67, 31.77)` @ `38.9s` -> `WP1 SE (30.83, -31.66)` @ `100.8s` -> `WP2 NE (31.03, 31.60)` @ `141.9s` -> `WP3 SW (-32.71, -31.70)` @ `241.7s` -> `WP4 NW (-34.55, 34.48)` @ `280.1s` -> `WP5` return leg toward `(0,0)`)
   - `MAX_AVOID_DURATION_S: 2.30 s` (zero hang traps)
   - `MAX_POS_COST: 96 | CORE_HITS: 0` (zero wall core collisions across 7,039 frames!)
   - `FLIGHT_Z_RANGE: min=1.40m max=6.03m`

### 22.2 Day 5 Pre-Flight Bench Lab (Zero Propellers Mounted!)
1. **Run the Automated Test Pyramid:**
   ```bash
   source /opt/ros/lyrical/setup.bash && source /home/vedan/autonomous_drone_ws/install/setup.bash
   cd /home/vedan/autonomous_drone_ws
   colcon test && colcon test-result --all --verbose
   python3 /home/vedan/autonomous_drone_ws/run_full_sim_test.py
   ```
2. **Verify Zero-Copy Hardware Bringup (Props OFF):**
   ```bash
   ros2 launch launch_pkg px4_autonomy.launch.py --show-args
   ros2 launch launch_pkg ardupilot_autonomy.launch.py --show-args
   ```
   Confirm `use_composable:='true'` is active and verify `/diagnostics` reports FCU heartbeat before touching any flight battery.
3. **Senior Upgrade ("Beat My Code" Capstone):** Look across the whole Pi 4B stack:
   - Right now `detector_node` converts images via CPU OpenCV HSV / FP32 ONNX (`YoloOnnxDetector`), `OccupancyManager` recomputes `cv::distanceTransform` across the whole `200x200` map every 200 ms, and `TrackManager` runs in 2D pixel coords without IMU yaw derotation.
   - Combine all three upgrades you studied across Days 2–4 (**NCNN INT8 detector plugin + dirty-box ESDF patch transform + yaw-derotated 3D world tracker**), benchmark Pi 4B `vcgencmd measure_temp` + loop latency before and after, and compare against this baseline!

### 22.3 Day 5 Mastery Quiz (Final Capstone Check)
1. **Q1:** If `drone` velocity command in Body FLU is `(bx = +2.0, by = 0.0, bz = +0.5)` while facing due East (`enu_yaw = 0`, `yaw_ned = +90 deg`), what exact `[vx_N, vy_E, vz_D]` vector does `px4_offboard_bridge` publish in `TrajectorySetpoint`?
2. **Q2:** Why does `px4_offboard_bridge` force `[0, 0, 0]` zero velocity if `/cmd_vel` misses messages for `> 0.5s` rather than keeping the last velocity command?
3. **Q3:** In `ardupilot_mavros_bridge`, why do we use `GUIDED` with `/mavros/vision_pose/pose` instead of `GUIDED_NOGPS` when running `MissionController`'s velocity interface?
4. **Q4:** In [esp32_microros.ino](file:///home/vedan/autonomous_drone_ws/firmware/esp32_microros/esp32_microros.ino), why allocate `char state_buf[64]` statically once inside `setup()` instead of calling `malloc` in callbacks?

<details>
<summary><strong>Click to Verify Day 5 Answers</strong></summary>

1. In ENU at `enu_yaw = 0`, body Forward `+X` points due East (`enu_v.x = +2.0`, `enu_v.y = 0.0`). PX4 NED maps `{North = enu_v.y, East = enu_v.x, Down = -bz}` = **`[0.0, +2.0, -0.5] m/s`**.
2. Holding an old forward velocity (`+2.0 m/s`) across a Pi 4B freeze or ROS crash flies the drone blindly into the nearest wall; commanding `[0, 0, 0]` locks position/velocity hover while keeping PX4 Offboard alive safely until Failsafe/Pilot takeover.
3. ArduCopter's `GUIDED_NOGPS` only accepts attitude/thrust targets and **rejects** MAVROS `setpoint_velocity/cmd_vel` messages; feeding `/visual_odom` into EKF3 `ExternalNav` unlocks standard velocity control in `GUIDED` mode.
4. Microcontrollers (ESP32 FreeRTOS) suffer heap fragmentation and hard faults under repeated dynamic `malloc`/`free` inside real-time `rclc` executor callbacks; static fixed buffers guarantee deterministic RAM usage forever.

</details>
