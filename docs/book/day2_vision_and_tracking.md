# Day 2 (Hours 13–24): Zero-LiDAR Perception, Optical Flow & Object Tracking

> **Reading Budget:** 12 Hours · **Chapters 6–10** · **Packages Covered:** `vision_pkg`, `tracking_pkg`

---

## Chapter 6 (Hours 13–15): Plugin Detection Architecture (`IDetector` & `DetectorNode`)

### 6.1 The Base Model: Abstracting "What Sees Obstacles" Behind `pluginlib`
In robotics, hardcoding Gazebo color thresholds inside your ROS node guarantees a rewrite the day you step outdoors with an ONNX YOLO model or thermal sensor. So [detector_node.hpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/include/vision_pkg/detector_node.hpp) separates **ROS transport + rate control + IPM** (`DetectorNode`) from **pixel classification** (`vision_pkg::IDetector`), dynamically loaded via `pluginlib::ClassLoader`:
- [yolo_onnx_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/yolo_onnx_detector.cpp) — Real-world YOLO11n/v8 ONNX inference (`320x320` input + OpenCV `NMSBoxes`) for trained object classes (`person`, `pillar`, etc.).
- [gazebo_color_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/gazebo_color_detector.cpp) — HSV segmentation for Gazebo actor cylinders/people.
- [floor_seam_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/floor_seam_detector.cpp) — Sobel vertical gradient & saturation horizon/wall-seam detector for textureless walls in both indoor/Gazebo environments.

### 6.2 The Naive Trap: Sky Hallucinations, Wall Slicing & Per-Frame `clone()`
Three classic bugs happen when wiring a 2D detector onto a quadrotor:
1. **Callback Copy Tax:** Storing `pending_frame_ = cv_ptr->image.clone()` inside `imageCallback` copies `921.6 KB` (`640x480x3`) on every incoming Gazebo camera message—even on skipped frames! Instead, `DetectorNode` saves `sensor_msgs::msg::Image::ConstSharedPtr pending_msg_` in O(1) and runs zero-copy `cv_bridge::toCvShare` only inside `processFrame()` when due.
2. **Thread Contention:** `DetectorNode` calls `cv::setNumThreads(2)` so ONNX / HSV operations don't spawn an unbounded OpenCV TBB pool across 4 Cortex-A72 cores.
3. **Zero-Copy Pubs:** `/detections` and `/mono_scan` publish as `std::make_unique<...>()` so intra-process subscribers in `vision_perception_container` receive ownership directly without serialization.

### 6.3 "Suddenly WOW": Swap the Brain Without Touching C++
Changing one launch parameter (`use_yolo_onnx` / plugin list) swaps a live aircraft from Gazebo simulation detectors to real ONNX neural weights + seam fallback without changing a single line of tracking, mapping, or planning code.

> **Where `OpenCV DNN` Hits Its Ceiling on Pi 4B:** [yolo_onnx_detector.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/plugins/yolo_onnx_detector.cpp#L26-L48) uses `cv::dnn::readNetFromONNX` (`FP32` `320x320`) on `DNN_TARGET_CPU`. Expect ~1–4 FPS in FP32 vs 20+ FPS with **NCNN INT8** quantized weights (`YOLOv11n`), because INT8 activations fit much better inside BCM2711's shared 1 MB L2 cache!

> **Beat My Code (Ch 6 Lab):** Create a `NcnnYoloDetector : public vision_pkg::IDetector` plugin (zero edits to `DetectorNode`!) that loads `.param`/`.bin` weights and uses preallocated `ncnn::Mat` buffers.

---

## Chapter 7 (Hours 15–17.5): Forward Optical Flow Looming, TTC & Slope (`FrontFlowNode`)

### 7.1 The Base Geometry: Why Blank Walls Still Move in Pixel Space
What if the drone flies straight toward a smooth beige drywall with zero YOLO classes and zero strong wall-floor seam color contrast? As distance $Z(t)$ shrinks at speed $V_z$, every surface micro-feature at radial offset $r$ from the Focus of Expansion (FOE) moves outward at:
$$\dot{r} = r \cdot \frac{V_z}{Z} \quad \Longrightarrow \quad \text{Divergence} = \frac{\Delta r}{r \cdot \Delta t} = \frac{1}{\text{TTC}}$$
Notice the miracle: **Time-to-Collision ($\text{TTC} = Z / V_z$)** requires zero camera metric scale and zero prior knowledge of object size!

### 7.2 The Naive Trap: Pitching Confuses Expansion for Approaching Obstacles!
Wait—when a quadrotor pitches forward to accelerate, every pixel in the forward image shifts downward by $\Delta v_{\text{rot}} \approx f_y \cdot \omega_y \cdot \Delta t$! If you feed raw optical flow straight into TTC, tilting forward triggers phantom looming warnings, while yawing left/right fakes lateral motion.

And on a Raspberry Pi 4B, computing dense Farnebäck optical flow (`640x480`) blows away your entire frame budget. So `front_flow_node.cpp` solves both:
1. **Sparse `320x240` PyrLK + Gyro Derotation:** Downsamples to `320x240`, tracks Shi-Tomasi corners via sparse `cv::calcOpticalFlowPyrLK`, and subtracts rotational flow computed from `/imu/data` angular velocity (`omega_y`, `omega_z`).
2. **Triple Sector Looming (`FlowStatus.msg`):** Splits image rays into Left, Center, Right sectors producing `left_ttc`, `center_ttc`, `right_ttc`, `steer_bias`, `obstacle_looming`, and `texture_dropout`—plus synthesizes `/flow_mono_scan` (`MonoScan.msg`) for unknown textureless obstacles!
3. **Lower-Band Ground Slope ([optical_flow_estimators.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/core/optical_flow_estimators.cpp#L159-L200)):** `FrontFlowSlopeAnalyzer::analyze` compares observed optical expansion `ground_divs` in the bottom ground band against what a flat floor predicts (`ground_expected_divs`). Notice line 195:
   ```cpp
   out.ahead_pitch_rad = std::clamp(0.42 * (med_ratio - 1.0), -0.45, 0.45);
   ```
   If `med_ratio > 1.0`, pixels on the road ahead are expanding *faster* than flat ground allows—meaning a hill or ramp is rising into your path! It emits `/front_terrain_cue` so forward IPM shortens range estimates immediately.

### 7.3 Rockstar Optimization Deep Dive: Dual-Pyramid Buffer Swap (`O(1)` Alloc)
Before optimization, `front_flow_node.cpp` cloned gray frames and passed raw `cv::Mat` to `cv::calcOpticalFlowPyrLK`, rebuilding **two** Gaussian/derivative pyramids every 20 Hz tick. Now it:
- Rate-gates `flow_fps` (`20 Hz`) *before* `cv::resize` (skipping work completely on dropped camera frames).
- Maintains persistent `prev_gray_buf_`, `curr_gray_buf_`, `prev_pyr_`, and `next_pyr_` (`cv::Size(15, 15)`, `maxLevel = 2`).
- Calls `cv::buildOpticalFlowPyramid(curr_gray_buf_, next_pyr_, ...)` once per accepted tick, runs `calcOpticalFlowPyrLK(prev_pyr_, next_pyr_, ...)`, and executes `std::swap(prev_pyr_, next_pyr_)`!

**Cache Impact:** Zero heap `malloc`/`free` during steady flight; every pyramid mip level stays warm in L2!

---

## Chapter 8 (Hours 17.5–20): Downward Motion-Scaled AGL, 4-Quadrant Slope & ArUco (`DownwardVisionNode`)

### 8.1 The Base Equation: Turning Speed + Pixels into Meters Above Ground
Barometers tell you height above sea level/takeoff origin (**AMSL**), NOT height above a bumpy hillside or rooftop (**AGL**)! With a Pixhawk 6C Mini's IMU + velocity `(vx_world, vy_world)` over textured ground photographed by our downward 2D camera (`focal length f`), true height `Z_AGL` equals:
$$Z_{\text{AGL}} = \frac{f \cdot \|\vec{V}_{xy}\| \cdot \Delta t}{\|\vec{flow}_{\text{px}}\|}$$

Inspect [optical_flow_estimators.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/core/optical_flow_estimators.cpp#L37-L157) to see `OpticalFlowAglEstimator::update` turn this one equation into five mission-critical outputs (`TerrainStatus.msg`):

| Step | Logic in `OpticalFlowAglEstimator::update` | Why Naive Code Breaks Without It |
| :--- | :--- | :--- |
| **1. Hover Anchor (Lines 56–65)** | Tracks barometer delta `baro_z - last_baro_z_` | When hovering (`speed_xy < 0.75 m/s`), optical flow is ~0 px (`0 / 0 = NaN`!). Baro delta keeps `agl_est_` alive while stationary. |
| **2. Priority Hierarchy (Lines 98–122)** | **ArUco (`alpha=0.92`) > Rangefinder > Motion-Scaled Flow** (`high_innovation_streak_ >= 3` for roof step-changes) | Rejects 1-frame noise spikes (`innov <= 1.5 m` smooths at `0.20`), yet climbs quickly onto a real rooftop after 3 consistent frames (`0.35`). |
| **3. 4-Quadrant Slope & Clearance (Lines 71–143, 150)** | Separates `front_mags`, `back_mags`, `left_mags`, `right_mags`; computes `z_front`, `z_back`, `z_left`, `z_right` and `atan2(z_back - z_front, baseline)` | Single-point AGL misses a drop-off or steep hillside right beneath one landing skid! |
| **4. Roof Hold Cue (Line 150)** | `under_belly_clearance_m = min({agl_est_, z_front, z_back})` | Prevents landing/descending prematurely while half the fuselage is still passing over a low obstacle or wall crest. |
| **5. Safe-to-Land Check (Lines 152–155)** | `has_aruco \|\| (\|pitch\| < 0.22 && \|roll\| < 0.22 && quad_rel_spread < 0.38)` | Blocks autonomous touchdown on sloped rocks or roof edges! |

### 8.2 Real-World Lesson: Why Gazebo Checkerboards Lied to `PyrLK`
*Bug Hunt War Story (from this repo's history):* Early terrain tests painted crisp repeating checkerboard stripes (`x % 32 == 0`) on Gazebo ground tiles. At ~4 m/s over periodic grids, Lucas-Kanade occasionally snapped features onto the *next* stripe (`alias`), spitting out `slope_pitch_rad = +-0.55` and wildly fluctuating `Z_AGL`! Replacing artificial periodic lines with non-repeating multi-scale rocky procedural texture—and clamping slope baseline `max(0.6, 0.70 * agl_est_)`—stabilized `TerrainStatus` immediately.

### 8.3 Decoupled ArUco Precision Landing
ArUco marker (`ID = 0`) detection runs decoupled at **6.0 Hz** inside `downward_vision_node.cpp`, while optical flow runs at **20.0 Hz** (same swapped-pyramid engine!). Seeing `ID=0` jumps downward confidence to `0.95` and overrides `safe_to_land = true` even over textured landing pads.

---

## Chapter 9 (Hours 20–22): Monocular Ray Projection & 2.5D Height Extraction (`MonoScanBuilder`)

Read [mono_scan_builder.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/core/mono_scan_builder.cpp#L42-L218) alongside `monocular_ipm.hpp`:
1. **`scene_active` Dark-Frame Gate (Lines 68–72):** Checks `meanStdDev` (`std_px[0] > 2.5`) so a covered/uninitialized camera doesn't publish phantom all-clear rays.
2. **Three-Way Distance Synthesis (Lines 102–129):**
   - **Clipped close wall (`y_bot >= rows - 14`):** Blends `clippedWallDistance` with `wall_k / height`; if `wide_blocking_wall && det.y <= 8`, clamps aggressively to `<= 0.95 m` so a wall filling the lens stops the drone fast.
   - **Visible ground contact (`wall`):** Calls sloped `floorContactDistance(..., ground_pitch_rad)` from Chapter 4.
   - **Object (`pillar`, `person`, etc.):** Fuses `0.5 * (k / height) + 0.5 * floorContactDistance(...)` when ground contact is visible.
3. **Horizontal Azimuth Fanning (Lines 138–152):** Projects `[det.x, det.x + det.width]` into `[right_az, left_az]` and stamps every intersecting scan ray (`[k_min, k_max]`) with `min(range)` and **`max(obstacle_tops_z)`**.
4. **Optional Monocular Depth NN Fusion (Lines 171–215):** When a lightweight ONNX relative inverse-depth network is loaded (`has_depth_dnn_`), `MonoScanBuilder` robustly solves for **metric scale** from the median ratio `range_ipm * inv_depth` across valid rays, filling in unknown geometry between sparse detections!

---

## Chapter 10 (Hours 22–24): Multi-Object Tracking (`cv::KalmanFilter` + Hungarian) & Collision Prediction

### 10.1 Constant-Velocity Kalman + Hungarian Assignment ([track_manager.hpp](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/include/tracking_pkg/track_manager.hpp) & `track_manager.cpp`)
Instead of greedy frame-by-frame nearest-neighbor matching (which steals IDs when two people cross paths), `TrackManager` runs:
- **4-State Constant-Velocity `cv::KalmanFilter`** per tracked object: state `[cx, cy, vx, vy]^T`, measuring `[cx, cy]^T`.
- **Global Optimal Bipartite Assignment (`hungarianAssign`)**: Minimizes total Euclidean pixel cost across all `(N tracks x M detections)` simultaneously, rejecting pairs exceeding `max_match_distance` (`90 px` scaled dynamically by `0.7 * max(w, h)`).
- **Zero-Allocation Flat Matrix:** Replacing `std::vector<std::vector<double>>` jagged arrays (which did `N+1` heap allocations per frame) with 1D flattened `cost_scratch_` + `hungarianAssignFlat` scratch vectors inside `TrackManager` guarantees deterministic O(1)-allocation matching on Pi 4B.

### 10.2 Dual Threat Model: `DistanceFusionNode` + `CollisionPredictor`
- [distance_fusion_node.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/distance_fusion_node.cpp#L101-L186) enriches `/tracked_objects` into `/tracked_objects_enriched` using IMU-compensated `horizon_y`, `TerrainStatus.agl_m`, `front_terrain_cue` slope, bbox expansion rate `dh_rel` (`> 0` looming), and `proximity_threat` (`< 2.5 m`).
- `CollisionPredictor` evaluates both 2D pixel area expansion (`growth_rate`) and 3D Closest Point of Approach (**CPA TTC**), publishing `/collision_warning` whenever an object is closing dangerously.

### 10.3 Day 2 Hands-On Lab (90 Minutes)
1. **Inspect Live Optical Flow & Tracker Under Motion:**
   Run the simulation stack or Gazebo, then check active rates & outputs:
   ```bash
   ros2 topic hz /detections /tracked_objects /terrain_agl /front_terrain_cue
   ros2 topic echo /flow_status --once
   ```
2. **Verify Flat Hungarian GTests:**
   ```bash
   colcon test --packages-select tracking_pkg vision_pkg --event-handlers console_direct+
   ```
   Inspect [test_tracker.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/tracking_pkg/test/test_tracker.cpp) to see how `TrackManager` identity persistence under occlusion & crossing paths is unit-tested in pure C++ without Gazebo.
3. **Senior Upgrade ("Beat My Code"):** Look at `TrackManager`: its Kalman Filter runs purely in 2D *image pixel* coordinates `(cx, cy, vx, vy)`. What happens to `vx, vy` when the drone **yaws** rapidly by `45 deg/s`? The static tree pans horizontally across the image at `~360 px/s`, tricking pixel velocity into predicting fake obstacle motion! Design and add **gyro yaw derotation** (`delta_u = fx * yaw_rate * dt`) before the Kalman update step!

### 10.4 Day 2 Mastery Quiz
1. **Q1:** Why does `DownwardVisionNode` keep both optical flow (`20 Hz`) and ArUco (`6 Hz`) rate-gated inside `Front/Downward` callbacks *before* `cv::resize`?
2. **Q2:** When a drone flies uphill toward a ramp, why is `ground_divs / ground_expected_divs > 1.0`?
3. **Q3:** What is the fatal flaw of computing `Z_AGL = (f * speed * dt) / flow_mag` during a stationary hover? How does `OpticalFlowAglEstimator::update` avoid NaN explosions?
4. **Q4:** Why is a flat 1D `size * size` cost buffer strictly faster on Cortex-A72 than `std::vector<std::vector<double>>`?

<details>
<summary><strong>Click to Verify Day 2 Answers</strong></summary>

1. Skipping `cv::resize` + grayscale conversion when the frame interval hasn't elapsed avoids ~30% unnecessary memory bandwidth on dropped camera ticks; keeping ArUco at 6 Hz preserves landing alignment precision without burning CPU every flow tick.
2. An uphill slope decreases distance `Z` between camera and road ahead faster than a level plane, making downward ground texture appear to diverge radially *faster* (`> 1.0x`) than flat-earth optical flow prediction.
3. During hover, `speed -> 0` and `flow_mag -> 0`, giving `0 / 0`. `OpticalFlowAglEstimator` gates flow updates on `speed_xy >= 0.75 && med_mag >= 2.2 && all_mags.size() >= 8`, otherwise anchoring AGL via `(baro_z - last_baro_z_)`.
4. One contiguous allocation (or pre-reserved scratch buffer) eliminates `N` pointer chases and heap metadata overhead, keeping rows sequential in cache lines.

</details>
