# Day 3 (Hours 25–36): 2.5D Log-Odds Costmaps, ESDF & World Memory

> **Reading Budget:** 12 Hours · **Chapters 11–13** · **Packages Covered:** `world_model_pkg`, `navigation_pkg`, `vision_pkg/obstacle_manager`

---

## Chapter 11 (Hours 25–29): Probabilistic Log-Odds Raycasting & 2D ESDF (`LogOddsGrid`)

### 11.1 The Base Math: Why Boolean Grids Flicker and Why Probabilities Multiply into Addition
If a noisy camera ray puts an obstacle at cell `(x, y)` on frame `t` and misses it on frame `t+1`, a boolean `occupied[i] = true/false` array flashes on and off like a strobe light—driving A* crazy!

Instead, we store **Log-Odds** $L(c) = \log \frac{P(c)}{1 - P(c)}$ in [log_odds_grid.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/core/log_odds_grid.cpp#L127-L145). Bayes' rule turns messy probability multiplication into one scalar add/subtract per raycast cell:
- **Hit cell:** `log_odds_[i] = min(log_odds_max, log_odds_[i] + log_odds_hit)` (`+0.42`, ceiling `+3.0`).
- **Free ray interior (`miss`):** `log_odds_[i] = max(log_odds_min, log_odds_[i] - log_odds_miss)` (`-0.45`, floor `-2.0`).
- **Threshold (`log_odds_thresh = 0.80`):** Needs **2 consistent hits** (`0.42 + 0.42 = 0.84 >= 0.80`) to mark cell occupied, filtering out 1-frame specular glitches automatically while clearing stale dynamic obstacles cleanly when rays pass through empty air!

### 11.2 Wait—Look Closely at Scan Stamping & OpenCV `LineIterator`
Look at lines 56–83 and 106–125 of [log_odds_grid.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/core/log_odds_grid.cpp#L56-L125):
1. All `32–64` angular rays accumulate into scratch bitmasks (`scan_hits_buf_`, `scan_misses_buf_`) **first**, and apply log-odds updates **once per cell** (lines 127–145). Why? Otherwise, near the drone where multiple rays cross the same pixel, a cell would subtract `log_odds_miss` 15 times from a single camera frame!
2. `cv::clipLine` + `cv::LineIterator` (lines 65–70) walks exact 8-connected Bresenham coordinates without any manual edge-case bugs.
3. Notice `cost = 100` vs **Euclidean Signed Distance Field (ESDF)** inflation (`cv::distanceTransform(..., cv::DIST_L2, 5)` at line 268):
   - Occupied core (`free == 0`): `cost = 100` (lethal wall).
   - Inside physical hull (`d_m <= robot_radius = 0.80 m`): `cost = 95..99` (lethal collision collar).
   - Soft repulsion ramp (`0.80 m < d_m < inflation_radius = 2.40 m`):
     $$\text{cost} = 15 + 78 \cdot \left(\frac{\text{infl\_r} - d_m}{\text{infl\_r} - \text{robot\_r}}\right)^{1.35}$$
   **Why a continuous curve instead of flat obstacle padding?** Look at Red Blob Games' distance-field intuition: a smooth `pow(..., 1.35)` hill gives planners and elastic smoothers a *gradient* pointing away from walls—so the drone flows cleanly down corridor centerlines instead of scraping wall boundaries!

### 11.3 2.5D Elevation & Obstacle-Top Dilation (`HeightMapGrid`)
A pure 2D grid cannot tell the difference between a 0.9 m concrete planter box (safe to climb over!) and a 6.0 m building wall. Look at lines 166–205 and 334–357 of [log_odds_grid.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/core/log_odds_grid.cpp#L166-L357):
- **`terrain_z_`:** `integrateDownwardTerrain` rotates downward 4-quadrant terrain slopes `(slope_pitch_rad, slope_roll_rad)` into ENU world offsets across a `1.6 m` radius around `(drone_x, drone_y)`, fusing continuous ground elevation (hills/ramps).
- **`obstacle_top_z_`:** Forward `MonoScan` stamps each hit cell's estimated top altitude (`99.0 m` if clipped off top of lens). Then lines 338–356 run `cv::dilate` using a cached elliptical structuring element (`cached_rad_px_`, zero per-tick kernel reallocation!) across `0.75 * inflation_radius`—meaning `PathPlanner` knows obstacle roof height *even across the safety buffer zone* before clipping edges!

### 11.4 Rockstar Caching Trick: Headless Marker Culling
Building a `visualization_msgs::msg::Marker` (`CUBE_LIST` with hundreds of `Point` + `ColorRGBA` pushes) wastes CPU & DDS bandwidth on a headless flight Pi 4B where RViz2 is NOT open! In `OccupancyManager` (`occupancy_manager.cpp`) and `LogOddsGrid::buildGridAndMarkers(..., bool build_markers = true)`:
- `marker_pub_->get_subscription_count() > 0` dynamically skips filling `mk.points`/`mk.colors` whenever no GUI visualizer is attached!

---

## Chapter 12 (Hours 29–32): Hysteresis & Dynamic Memory (`OccupancyManager`, `ObstacleManager`, `WorldModelNode`)

### 12.1 Time-Synchronized Pose Lookups & Hysteresis
Read [occupancy_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/occupancy_manager.cpp#L1-L60) and [obstacle_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/obstacle_manager.cpp#L41-L100):
- **`ObstacleManager` Hysteresis:** Requires `min_track_hits >= 2` (`track_id` persistent across >=2 frames) inside front corridor `|center_x - 320| <= 170 px`, and notice line 62:
  ```cpp
  const double eff_max_dist = (obj.label == "wall") ? std::min(max_dist, 1.25) : max_dist;
  ```
  *Why `1.25 m` for `wall` instead of `2.2 m`?* We'll dissect this War Story in Chapter 18—when `wall` triggered emergency avoids at `2.2 m`, `ObstacleManager` kept fighting `LazyThetaStar` on long corridor runs!

### 12.2 `WorldModelNode` Static vs. Dynamic Persistence
Read [world_model_node.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/world_model_pkg/src/world_model_node.cpp#L121-L200):
- Static landmarks (`wall`, `pillar`, `unknown_obstacle`) smooth world coordinates `(0.3 * new + 0.7 * old)`, clamp velocity to zero, and persist across a longer `static_memory_timeout`.
- Dynamic actors (`person`, `car`) integrate smoothed velocity `x += vx * dt` through short occlusions (`(now - last_seen) > 0.1` up to `memory_timeout`), and `LogOddsGrid::buildGridAndMarkers` lines 262–264 projects dynamic velocity `0.35 s` forward so moving obstacles paint a predictive lead buffer!
- Remember **QoS Rule:** `world_model_node.cpp` subscribes to `/odom` with `rclcpp::SensorDataQoS()`—compatible with both Gazebo's `BestEffort` bridge and real PX4/ArduPilot odometry streams without silent QoS drop!

---

## Chapter 13 (Hours 32–36): Pose Fusion & Rolling Local Grid (`StateEstimator`, `LocalMapBuilder`)

### 13.1 `StateEstimator` ([state_estimator.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/state_estimator.cpp#L19-L95))
Fuses `/odom`, downward `/visual_odom`, and `/imu/data` at `50 Hz` onto `/local_pose`:
- On first IMU + odom lock, `imu_yaw_offset_ = angles::shortest_angular_distance(raw_yaw, yaw_)` aligns relative IMU magnetometer/gyro heading to initial `odom` ENU yaw without jumps!
- Horizontal velocity blends downward optical flow velocity aid via `(1 - vo_vel_alpha) * vx_ + vo_vel_alpha * vo_vx`.

### 13.2 `LocalMapBuilder` ([local_map_builder.cpp](file:///home/vedan/autonomous_drone_ws/src/navigation/navigation_pkg/src/local_map_builder.cpp#L39-L78))
Publishes a lightweight `40x40` (`0.5 m` cells = `20x20 m`) **drone-centered** (`origin = cx - half_extent`) `/local_map` from `/world_model` entries with 3x3 neighbor dilation (`100` high threat, `75` moderate threat, `50` collar)—handy for immediate reactive visualization and unit-level contract tests.

### 13.3 Day 3 Hands-On Lab (90 Minutes)
1. **Verify `LogOddsGrid` Unit Tests:**
   ```bash
   colcon test --packages-select world_model_pkg navigation_pkg --event-handlers console_direct+
   ```
2. **Trace Log-Odds Convergence:** Suppose an empty corridor cell has `log_odds = -1.35` (3 prior clear rays at `-0.45` each). A real wall suddenly appears and stays hit across frames. How many consecutive scans at `log_odds_hit = +0.42` does it take to cross `log_odds_thresh = 0.80`? Check line 129 (`+0.42`): at `ceil((0.80 - (-1.35)) / 0.42) = 6` scans (~0.3 s at 20 Hz)! Think about what happens if `log_odds_min = -2.0` vs `-10.0`: clamping at `-2.0` is an intentional **forgetting floor** so dynamic/newly discovered obstacles don't stay invisible behind "-10.0" stale confidence!
3. **Senior Upgrade ("Beat My Code"):** In `LogOddsGrid::integrateScan`, notice scan rays update in 2D (`gx, gy`) without masking out rays whose `est_range` hit a *different* height layer than what a steep hillside `terrain_z_` predicts behind it. Also, `buildGridAndMarkers` runs `cv::distanceTransform` over the *entire* `200x200` (or `400x400`) grid even when only a `40x40` local window changed! Design a **dirty-bounding-box ESDF patch updater** (plus `2*infl_px` overlap halo) and benchmark speedup on a `400x400` grid!

### 13.4 Day 3 Mastery Quiz
1. **Q1:** Why does `LogOddsGrid` accumulate `scan_hits_buf_` and `scan_misses_buf_` across all rays of a frame before updating `log_odds_`?
2. **Q2:** Why does `world_model_pkg` clamp `log_odds_min` to `-2.0` instead of letting clear space decay down to `-50.0`?
3. **Q3:** Why does `HeightMapGrid` dilate `obstacle_top_z` across `0.75 * inflation_radius` instead of leaving height un-dilated on the 1-cell thin wall?
4. **Q4:** What breaks silently if `world_model_node` subscribes to Gazebo `/odom` using default `rclcpp::QoS(10)` (`Reliable`) when the publisher uses `SensorDataQoS` (`BestEffort`)?

<details>
<summary><strong>Click to Verify Day 3 Answers</strong></summary>

1. Multiple angular rays overlap near the sensor origin; accumulating binary hit/miss flags per scan prevents cells close to the drone from receiving N duplicate `-0.45` miss updates per frame (with hits winning if any ray hit the cell).
2. An unbounded negative log-odds floor makes once-empty air resist new obstacles for seconds (`(-50 + 0.8) / 0.42` -> >100 frames!). Clamping at `-2.0` bounds max recovery latency to ~7 frames (~0.35 s).
3. Both the planner and safety bubble keep horizontal clearance around walls (`robot_radius = 0.80 m` .. `inflation_radius = 2.40 m`). Dilating `obstacle_top_z` guarantees that a cell inside the safety collar knows how high to climb to clear an adjacent barrier rather than treating the inflation collar as `0 m` ground height.
4. In DDS, a `Reliable` subscriber **never receives messages** from a `BestEffort` publisher (incompatible QoS policy), leaving `has_odom_ = false` with zero compile errors! `BestEffort` (`SensorDataQoS`) cleanly accepts both `BestEffort` and `Reliable` publishers.

</details>
