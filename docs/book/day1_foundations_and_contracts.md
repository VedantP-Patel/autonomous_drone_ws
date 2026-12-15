# Day 1 (Hours 1–12): Foundations, Console-Budget Engineering & Coordinate Truth

> **Reading Budget:** 12 Hours · **Chapters 1–5** · **Packages Covered:** [ARCHITECTURE.md](file:///home/vedan/autonomous_drone_ws/ARCHITECTURE.md), `drone_interfaces`, `drone_common`, `launch_pkg`, `docs/adr/`

---

## Chapter 1 (Hours 1–2): The Zero-LiDAR Bet & Whole-System Intuition

### 1.1 The Base Problem: Payload vs. Information
On a sub-2 kg quadrotor driven by a **Pixhawk 6C Mini** and a **Raspberry Pi 4B**, every gram and every watt directly cannibalizes flight time. A 3D spinning LiDAR plus a RealSense depth camera pulls 8–15 W over USB3, weighs 350–600 g, and still goes blind on thin poles or glass or drains your 4S LiPo pack before waypoint 3.

So we made the architectural gamble formalized in [001-dual-monocular-zero-lidar.md](file:///home/vedan/autonomous_drone_ws/docs/adr/001-dual-monocular-zero-lidar.md):
- **One forward 2D monocular camera** (`640x480` RGB).
- **One downward 2D monocular camera** (nadir, pitched +90 deg down).
- **One barometer + IMU** (already inside Pixhawk 6C Mini, zero extra payload).

### 1.2 The Naive Trap: "A 2D Camera Has No Depth!"
A single pixel `(u, v)` throws away range `Z`. Every `(u, v)` corresponds to an infinite 3D ray starting at the camera optical center. Naive student projects try to fake depth purely with bounding-box height (`distance = k / box_height`), which explodes the moment a wall fills the whole frame or a pillar sits on top of a hill.

### 1.3 The Insight: Four Overlapping Depth Cues Close the Loop
Just like human pilots landing with one eye patched, we recover metric geometry from **motion + horizon contact + optical expansion**:
1. **Horizon Floor-Contact IPM (`drone_common::floorContactDistance`)**: Any obstacle resting on the ground below the horizon line intersects the ground plane at an exact trigonometric distance if you know drone height AGL (`Z_AGL`) and camera pitch.
2. **Forward Optical Flow Looming (`FrontFlowNode`)**: Even a blank white wall with zero YOLO detections exhibits radial pixel expansion (`Time-to-Collision = 1 / divergence`) as you fly toward it.
3. **Downward Motion-Scaled Flow (`DownwardVisionNode`)**: Dividing horizontal motion (`||V_xy|| * dt`) by gyro-derotated downward pixel flow recovers true `Z_AGL` across bumps, ramps, and rooftops!
4. **Clamped Object/Wall Aspect Priors (`MonoScanBuilder`)**: When a tall wall clips the top and bottom of the image simultaneously, width fraction + clipped depression angle provide a conservative near-field bound.

### 1.4 "Suddenly WOW": Watching 13 Nodes Act Like One Reflexive Brain
None of those four cues is infallible alone. Forward optical flow goes blind while hovering in place; floor-contact IPM assumes locally planar ground unless corrected by forward slope flow; color/ONNX detection misses textureless beige drywall. Fused through log-odds evidence in `LogOddsGrid`, they turn two cheap 2D webcams into a persistent 2.5D elevation + occupancy memory.

> **Where This Hits Its Ceiling (Preview):** Monocular IPM degrades rapidly above ~15 m AGL where a 1-pixel error shifts floor distance by meters, and optical flow vanishes in pitch-black rooms or over featureless water.

---

## Chapter 2 (Hours 2–4.5): The Rockstar "Console-Budget" Mindset on Raspberry Pi 4B

### 2.1 Why Compare a Drone to *GTA V* (PS3) and *GTA VI* (PS5)?
In 2013, **Rockstar North** streamed a contiguous open world across Los Santos on a PlayStation 3 with **256 MB XDR RAM**, **256 MB GDDR3 VRAM**, and an asymmetric Cell processor where main PPU cores fed tiny 256 KB local-store SPUs. Fast-forward to modern console budgets (PS5 frame pacing for dense simulation at tight millisecond ceilings): studios never hit frame rate by buying faster silicon—they hit frame rate by respecting **cache lines, allocation determinism, thread budgets, and transport copies**.

Your **Raspberry Pi 4B (BCM2711, quad-core Cortex-A72)** has roughly similar discipline constraints:

| Resource | PS3 / Console Principle | Raspberry Pi 4B (Cortex-A72) Reality | How `autonomous_drone_ws` Enforces It |
| :--- | :--- | :--- | :--- |
| **L1 / L2 Cache** | Data-Oriented Design (Mike Acton): keep hot loops compact inside L2 | `32 KB` L1D/core, `1 MB` shared L2 cache, `64 B` cache lines | `PlannerSearchArena` SoA arrays + flat 1D Hungarian matrices |
| **Compiler Mode** | Never ship `-O0` debug builds | `-O0` leaves Eigen & STL iterators 5–10x slower & runs CPU hot | [colcon.defaults](file:///home/vedan/autonomous_drone_ws/colcon.defaults) locks `-DCMAKE_BUILD_TYPE=Release` |
| **IPC & Memory Copies** | Zero-copy SPU DMA transfers | Copying `640x480x3` RGB at 30 Hz across TCP/UDP sockets eats CPU + LPDDR4 bandwidth | `pi4b_composable.launch.py` (`use_intra_process_comms: True` + `unique_ptr`) + [fastdds_pi4b_shm.xml](file:///home/vedan/autonomous_drone_ws/src/bringup/launch_pkg/config/fastdds_pi4b_shm.xml) |
| **Thread Budget** | Pin worker threads; eliminate context-switch thrashing | 4 cores shared by 13 nodes; default OpenCV TBB spawns 4 threads *per node* (50+ threads!) | `cv::setNumThreads(1)` on flow & occupancy nodes, `2` on detector |
| **Asymmetric Frame Budget** | Render HUD every frame, stream world chunks at low Hz | Optical flow @ `20 Hz`, ArUco @ `6 Hz`, ESDF @ `5 Hz`, FSM @ `20 Hz` | Rate-gated callbacks *before* `cv::resize` + ROS-clock timers |

### 2.2 The Debug-Build & Heap-Churn Trap (Measured on This Repo)
Inspect how easy it is to accidentally starve a Pi 4B:
1. Calling `cv_ptr->image.clone()` inside an image callback allocates ~921 KB every frame even when the rate limiter is going to throw the frame away 1 ms later! Look at [detector_node.hpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/include/vision_pkg/detector_node.hpp) and `detector_node.cpp`: we store `sensor_msgs::msg::Image::ConstSharedPtr pending_msg_` (zero pixel copy, just an atomic refcount bump) and run `cv_bridge::toCvShare` only when actually processing!
2. Calling `cv::calcOpticalFlowPyrLK(prev_gray, curr_gray, ...)` with raw `cv::Mat` instead of prebuilt pyramids forces OpenCV to construct **both** image pyramids every single tick — throwing away `curr_pyr` instead of swapping it to become next tick's `prev_pyr` (`std::swap(prev_pyr_, next_pyr_)`).
3. Spawning a `std::vector<double> g_score(40000)` inside every 10 Hz A* call zeroes `40000 * 8 = 320 KB` plus heap `malloc`/`free` churn every 100 ms. An **`O(1)` generation counter (`uint32_t gen_id_++`)** in `PlannerSearchArena` clears 40,000 cells in **1 integer increment**.

### 2.3 Shared Memory & Component Containers
Open [pi4b_composable.launch.py](file:///home/vedan/autonomous_drone_ws/src/bringup/launch_pkg/launch/pi4b_composable.launch.py) and [px4_autonomy.launch.py](file:///home/vedan/autonomous_drone_ws/src/bringup/launch_pkg/launch/px4_autonomy.launch.py):
- Two `component_container_mt` processes host all 13 runtime components (`vision_perception_container` and `autonomy_core_container`).
- Every node inside the container publishes via **`std::make_unique<MsgT>()`**. When publisher and subscriber live in the same container with `use_intra_process_comms: True`, ROS 2 transfers pointer ownership in **nanoseconds** without serializing or touching DDS sockets.
- Across process boundaries (e.g., RViz2 or `autopilot_bridge_pkg` talking to containers), `RMW_FASTRTPS_USE_QOS_FROM_XML=1` loads `fastdds_pi4b_shm.xml`, restricting FastDDS to Shared Memory + UDPv4 (`segment_size = 524288`, `max_reserved_size = 1048576`) without giant unbounded SHM segments.

> **Beat My Code (Ch 2 Challenge):** Look at `fastdds_pi4b_shm.xml`. `segment_size` is 512 KB, while an uncompressed `640x480x3` RGB frame is `921,600` bytes! Inside a `component_container_mt`, intra-process `unique_ptr` skips FastDDS completely—but if an external node (like RViz2) subscribes to `/camera/front/image_raw`, FastDDS splits >512 KB frames into SHM/UDP fragments. How would you benchmark tuning `segment_size` to `1048576` vs publishing compressed thumbnails for visualization?

---

## Chapter 3 (Hours 4.5–7): Coordinate Truth Without Lying (REP-103 & REP-105)

### 3.1 The Four Frames You Must Hold in Your Head Simultaneously

```
WORLD (odom — REP-103 ENU)          BODY (base_link — FLU)            OPTICAL (front_camera_optical)
       +Z (Up)                              +Z (Up)                           +Z (Forward depth!)
        |                                    |                               /
        |   +Y (North/Left)                  |   +Y (Left wing)             /
        |  /                                 |  /                          +----> +X (Right in image)
        | /                                  | /                           |
        +------> +X (East/Forward)           +------> +X (Nose!)           v
                                                                          +Y (Down in image!)
```

From [ARCHITECTURE.md](file:///home/vedan/autonomous_drone_ws/ARCHITECTURE.md):
- **`odom` (ENU):** World-fixed inertial-odometry frame. `+X` East/Forward-at-boot, `+Y` North/Left-at-boot, `+Z` Up.
- **`base_link` (FLU):** Body-fixed frame. `+X` Nose, `+Y` Port/Left, `+Z` Up.
- **`front_camera_link`:** Translated `(0.25, 0, 0)` in `base_link`, zero rotation (`FLU`).
- **`front_camera_optical`:** Rotated `(-0.5, 0.5, -0.5, 0.5)` quaternion (`+X` image right `u`, `+Y` image down `v`, `+Z` forward ray depth).
- **`downward_camera_link`:** Translated `(0, 0, -0.06)` in `base_link`, rotated `(0, 0.707107, 0, 0.707107)` (`+90 deg` pitch down).

### 3.2 Why Signs Flip When You Look Through a Lens
Look at `drone_common::bearingRadFromPixelX` in [monocular_ipm.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/monocular_ipm.hpp#L99-L110):

```cpp
return -std::atan2(x_px - center_x, std::max(1.0, focal_x));
```

Notice that **minus sign**! Why?
- In pixel coordinates, `x_px > center_x` means **Right** side of image (`+X_optical`).
- In ROS FLU (`base_link`) and ENU yaw (`+Z` Up right-hand rule), positive yaw turns **Left** (`+Y_body`)!
Forget that `-`, and every obstacle detected on your right gets mapped into your left costmap—causing your drone to dodge **directly into the pillar**!

### 3.3 Never Subtract Angles Directly
At yaw `+179 deg` wrapped to `[-pi, +pi]`, rotating left by `2 deg` puts you at `-179 deg`. Naive `target_yaw - current_yaw` outputs `-358 deg`, spinning the drone nearly a full circle in the wrong direction. Throughout this stack, heading error **always** goes through `angles::shortest_angular_distance(from, to)`.

---

## Chapter 4 (Hours 7–9.5): Interface Contracts (`drone_interfaces`) & Core Math (`drone_common`)

### 4.1 The 11 Custom Messages (`src/interfaces/drone_interfaces/msg/`)
Pure message packages isolate dependency trees so planning/control never link against OpenCV or ONNX unless needed:

| Message | Producer(s) | Critical Semantic Fields |
| :--- | :--- | :--- |
| [Detection.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/Detection.msg) / `Detections` | `detector_node` | `id`, `label`, `confidence`, `x, y, width, height`, `center_x, center_y`, `stamp` |
| [MonoScan.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/MonoScan.msg) | `detector_node`, `front_flow_node` | `ranges[]`, `valid[]`, **`obstacle_tops_z[]`** (2.5D clearance!), `terrain_pitch_rad` |
| [FlowStatus.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/FlowStatus.msg) | `front_flow_node` | `left_ttc`, `center_ttc`, `right_ttc`, `steer_bias`, `center_distance_est`, `obstacle_looming`, `texture_dropout` |
| [TerrainStatus.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/TerrainStatus.msg) | `downward_vision_node` | `agl_m`, `terrain_z_m`, `slope_pitch_rad`, `slope_roll_rad`, `under_belly_clearance_m`, `safe_to_land`, `confidence` |
| [TrackedObject.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/TrackedObject.msg) / `TrackedObjects` | `tracker_node` → `distance_fusion_node` | `track_id`, pixel `(center_x, center_y)` & `(velocity_x, velocity_y)`, `estimated_distance`, `threat_score` |
| [WorldObject.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/WorldObject.msg) / `WorldObjects` | `world_model_node` | World ENU `(x_world, y_world)`, `distance`, world `(velocity_x, velocity_y)`, `threat_score`, `last_seen` |
| [HeightMapGrid.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/HeightMapGrid.msg) | `occupancy_manager` | Synchronized `nav_msgs/MapMetaData info` + `float32[] terrain_z` + `float32[] obstacle_top_z` |
| [MissionState.msg](file:///home/vedan/autonomous_drone_ws/src/interfaces/drone_interfaces/msg/MissionState.msg) | `mission_controller` | `state`, `current_waypoint_idx`, `current_target`, `battery_percent`, `failsafe_active` |

### 4.2 Sloped Inverse Perspective Mapping (`monocular_ipm.hpp`)
Read lines 32–74 of [monocular_ipm.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/monocular_ipm.hpp#L32-L74) carefully.

**Base derivation (flat floor):**
A ray leaving at depression angle `depress = pitch_rad + raySlopeRad(y_bot, ...)` below horizontal hits a flat floor `Z_AGL` meters below the camera at:
$$D = \frac{Z_{\text{AGL}}}{\tan(\text{depress})}$$

**Worked Numerical Trace (`640x480`, `cy = 240`, `fy = 462`, `Z_AGL = 2.0 m`, `pitch = 0`):**
- Bounding box bottom sits at `y_bot = 360 px` (120 px below horizon).
- `raySlopeRad = atan((360 - 240) / 462) = atan(0.2597) = 0.2541 rad` (~14.56 deg).
- Flat ground (`ground_pitch_rad = 0`): `D = 2.0 / tan(0.2541) = 7.70 m`.
- **Now put the drone facing a `+15 deg` (`0.2618 rad`) uphill slope!**
  `denom = tan(0.2541) + tan(0.2618) = 0.2597 + 0.2679 = 0.5276`.
  `D = 2.0 / 0.5276 = 3.79 m`!
  Notice what flat-earth code would have assumed: `7.70 m`—**overestimating distance by more than 2x** right before slamming into a hill! That single `+ tan(ground_pitch_rad)` term in line 49 connects `FrontFlowNode` directly into metric 3D obstacle range.

**Obstacle Top Elevation (`estimateObstacleTopZ`):**
- If `y_top <= 8.0` px, the object extends off the top edge of the camera frame -> returns `99.0 m` (treated as "unflyoverable tall wall/pillar").
- Otherwise, `obs_top_z = cam_world_z + dist_m * tan(-depress_top)`. A low box (`obs_top_z = 1.2 m` while drone cruises at `3.0 m`) lets the 3D `LazyThetaStarPlanner` fly **over** it instead of taking a 15-meter horizontal detour!

### 4.3 Continuous ↔ Discrete Grid Math (`grid_utils.hpp`) & Lifecycle Helpers
- [grid_utils.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/grid_utils.hpp#L20-L89) centralizes `worldToGrid`, `gridToWorld` (adding `+ 0.5 * res` cell center offset!), `sampleGridCost`, and `sampleFloatGrid` (`std::isfinite` guarded!). Using `floor` instead of C++ integer truncation `(int)` prevents negative coordinates in `[-res, 0)` from aliasing into cell `0`!
- [lifecycle_helpers.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/lifecycle_helpers.hpp#L21-L80) wraps `rclcpp_lifecycle::LifecycleNode` auto-start (`auto_start:=true` fires a 20 ms one-shot timer to `configure() -> activate()` so `ros2 run` works standalone) and `FrequencyDiagnostic` (`/diagnostics` updater).

---

## Chapter 5 (Hours 9.5–12): Architecture Decisions, Labs & Mastery Quiz

### 5.1 Three Core ADRs
Review [001](file:///home/vedan/autonomous_drone_ws/docs/adr/001-dual-monocular-zero-lidar.md), [002](file:///home/vedan/autonomous_drone_ws/docs/adr/002-esdf-safety-bubble-controller.md), and [003](file:///home/vedan/autonomous_drone_ws/docs/adr/003-dual-autopilot-px4-ardupilot-hal.md):
- **ADR-001:** Dual monocular + barometer + IMU beats LiDAR on mass/wattage/cost while fusing IPM + optical flow + 2.5D log-odds grid.
- **ADR-002:** 2D/2.5D ESDF potential field + 3D weighted path planning + Pure-Pursuit + tangential Safety Bubble replaces oscillating `go_left`/`go_right` bang-bang avoidance.
- **ADR-003:** Upper autonomy is 100% autopilot-agnostic ENU; FCU quirks live strictly inside `src/hardware/autopilot_bridge_pkg/`.

### 5.2 Day 1 Hands-On Lab (90 Minutes)
1. **Verify Release Optimization & Intra-Process Containers:**
   ```bash
   source /opt/ros/lyrical/setup.bash && source /home/vedan/autonomous_drone_ws/install/setup.bash
   ros2 launch launch_pkg pi4b_composable.launch.py use_sim_time:=false &
   sleep 4
   ros2 component list
   ros2 topic info /detections -v
   pkill -f component_container_mt
   ```
   Confirm you see `/vision_perception_container` and `/autonomy_core_container` hosting the 13 components, and verify QoS profiles match without incompatible-QoS warnings.
2. **Trace Truncation vs `std::floor` Bug:** Write a 15-line C++ scratch test comparing `static_cast<int>(x / 0.4f)` vs `std::floor(x / 0.4f)` for `x = -0.15f, -0.01f, +0.01f, +0.15f` around map origin `(0, 0)`. Observe how `static_cast<int>` doubles the width of cell `gx=0`.
3. **Senior Upgrade ("Beat My Code"):** Look at [lifecycle_helpers.hpp](file:///home/vedan/autonomous_drone_ws/src/common/drone_common/include/drone_common/lifecycle_helpers.hpp#L32-L47): `setupAutoStartLifecycle` uses a `shared_ptr<TimerBase::SharedPtr>` self-canceling timer. In a real aerospace safety system, if node `detector_node` crashes or enters `UNCONFIGURED` while `mission_controller` is already airborne, auto-activating components independently lacks dependency ordering (`lifecycle_manager` Bond protocol). Design a Nav2-style ordered lifecycle bringup state table for this repo's 13 components!

### 5.3 Day 1 Mastery Quiz
1. **Q1:** Why does `drone_common::bearingRadFromPixelX` return **`-`**`atan2(x_px - cx, fx)` instead of `+atan2(...)`?
2. **Q2:** A forward camera sees the bottom of a pillar at `y_bot = 300 px` (`cy = 240, fy = 462`). Drone pitch is `0`, `Z_AGL = 2.0 m`. What range does `floorContactDistance` compute on flat ground (`ground_pitch = 0`) vs a `+0.20 rad` uphill slope?
3. **Q3:** Why does `detector_node` keep `PendingMsg::ConstSharedPtr` in `imageCallback` instead of calling `cv_ptr->image.clone()`?
4. **Q4:** If all 13 nodes left OpenCV at default threading on a 4-core Pi 4B, what failure mode hits first?

<details>
<summary><strong>Click to Verify Day 1 Answers</strong></summary>

1. In optical coordinates (`+X` right in image), `x_px > cx` lies to the drone's **right**, whereas in REP-103 FLU / ENU right-hand yaw around `+Z Up`, positive azimuth angles point **left** (`+Y`). Negating maps right pixels to negative azimuth.
2. `raySlopeRad = atan(60 / 462) = 0.1291 rad`. Flat (`tan(0.1291) = 0.1299`): `2.0 / 0.1299 = 15.40 m`. Uphill (`0.1299 + tan(0.20) = 0.3326`): `2.0 / 0.3326 = 6.01 m`.
3. Copying `640x480x3` (`921.6 KB`) on dropped frames wastes LPDDR4 bandwidth and heap allocations; retaining the `ConstSharedPtr` bumps a refcount in O(1) and `cv_bridge::toCvShare` runs only inside the rate-gated `processFrame()`.
4. Thread oversubscription (`~4 * 13 = 52` worker threads contending for 4 Cortex-A72 cores and trashing the shared 1 MB L2 cache, spiking scheduling latency and thermal throttling).

</details>
