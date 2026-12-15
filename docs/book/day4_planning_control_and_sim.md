# Day 4 (Hours 37–48): 3D Any-Angle Planning, Elastic B-Splines, Safety Bubbles & War Stories

> **Reading Budget:** 12 Hours · **Chapters 14–18** · **Packages Covered:** `planning_pkg`, `mission_pkg` (`isdc_autonomy`), `launch_pkg/gazebo.launch.py`

---

## Chapter 14 (Hours 37–40): 3D `LazyThetaStarPlanner` & `O(1)` `PlannerSearchArena`

### 14.1 The Base Intuition: Why A* Staircases and Theta* Fixes Angles
A standard 8-connected A* grid locks headings to `0, 45, 90 deg`—producing jagged zigzags that make a quadrotor bleed momentum at every corner. **Any-Angle Theta\*** tests line-of-sight straight back to `grandparent` *on every neighbor edge expansion*, costing dozens of expensive raycasts per expanded cell.

**Nash et al. Lazy Theta\*** flips that order:
1. Optimistically assume parent shortcut works when pushing neighbor `n` (`tentative = g(grandparent) + chord_cost`) — **zero raycasts during expansion**.
2. **Only when popping `cur` off the heap** (`SetVertex`, [lazy_theta_star_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/plugins/lazy_theta_star_planner.cpp#L198-L240)), verify `PathSmoother::lineOfSightFree3D(parent, cur)`. If blocked, fall back to the cheapest closed 8-neighbor! That slashes raycast checks by ~10x.

### 14.2 2.5D Climb-vs-Detour Tradeoff (`evaluateLazyStep`)
Inspect `evaluateLazyStep` ([lazy_theta_star_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/plugins/lazy_theta_star_planner.cpp#L22-L81)):
For every neighbor cell `(nx, ny)` with ESDF cost `c`, ground height `tz`, and obstacle roof `top_z`, the planner evaluates **two paths cleanly**:
- **`low_cost` (horizontal detour around ESDF gradient):**
  $$\text{esdf\_pen} = 1 + w_{\text{esdf}} c + w_{\text{quad}} \left(\frac{\max(0, c - 20)}{80}\right)^2$$
- **`climb_cost` (overfly obstacle roof if `top_z < tz + max_climb_agl`):**
  Climbs to `req_z = max(z_cruise, top_z + vertical_clearance)` weighted by `climb_weight * climb_dz`.
Whichever is strictly cheaper wins (`next_z_out = climb_z` or `low_z`)! Tall clipped walls (`top_z = 99 m`) automatically fail `climbable`, forcing lateral detours, while low barriers allow smooth 3D hop-overs.

### 14.3 Rockstar Cache Design: `PlannerSearchArena` (`search_arena.hpp`)
Read [search_arena.hpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/include/planning_pkg/search_arena.hpp#L17-L96) carefully. Earlier planners allocated fresh `vector<double> g_score(40000)` + `vector<int> parent(40000)` + `vector<uint8_t> closed(40000)` + `std::priority_queue` **10 times per second** (~`800 KB * 10 = 8 MB/s` of churn on Cortex-A72).

`PlannerSearchArena` stores tightly packed Structure-of-Arrays (`float g_score_`, `float node_z_`, `int32_t parent_`, `uint32_t open_gen_`, `uint32_t closed_gen_`, `heap_buf_`) and clears the entire 40,000-cell search space inside `beginSearch()` with **one integer increment**:
```cpp
gen_id_++;
```
Only every $2^{32}$ plans (`gen_id_ == 0U`) does it zero the generation arrays—making normal plan resets **$O(1)$ CPU and zero heap allocation**.

---

## Chapter 15 (Hours 40–42.5): Elastic ESDF Relaxation & C2 Cubic B-Splines (`PathSmoother`)

Raw shortest paths from any visibility-graph / Theta* algorithm still **kiss obstacle corners** cleanly along tangent edges. Read [path_smoother.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/core/path_smoother.cpp#L120-L305) to see our 3-stage trajectory polish (`PathSmoother::shortcutAndSmooth`):

1. **Greedy 3D Line-of-Sight Shortcut (Lines 275–293):** Walks backwards from end of path (`probe = raw.size()-1`) checking `lineOfSightFree3D` against both `OccupancyGrid` cost *and* `HeightMapGrid` clearances (`min_agl`, `top_z + vertical_clearance`), pruning redundant jagged vertices.
2. **EGO-Planner Style `elasticRelax` (Lines 120–185):** Runs 5 iterative passes pulling intermediate points gently toward chord midpoints while applying finite-difference ESDF repulsion (`-grad(cost)`) whenever `c_cur >= 20`—pushing corner vertices safely out into corridor centerlines! Every point update also enforces `terrain_z + min_agl` and `top_z + vertical_clearance`.
3. **Uniform Clamped Cubic B-Spline (`smoothBspline`, Lines 187–259):**
   Using the exact cubic basis weights `b0, b1, b2, b3` (lines 237–240):
   $$q(u) = \frac{(1-u)^3}{6}P_0 + \frac{3u^3 - 6u^2 + 4}{6}P_1 + \frac{-3u^3 + 3u^2 + 3u + 1}{6}P_2 + \frac{u^3}{6}P_3$$
   Every spline sample is verified via `cellTraversable3D` (lines 247–249) and final segments re-checked via `lineOfSightFree3D` (lines 299–303)—so if spline rounding ever bends a curve toward a lethal wall, `shortcutAndSmooth` safely rejects the smoothed candidate and returns the guaranteed-valid path!

---

## Chapter 16 (Hours 42.5–44): Tactical Arbitration (`BehaviorManager` & `AvoidancePlanner`)

Read [behavior_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/behavior_manager.cpp#L25-L100) and [avoidance_planner.cpp](file:///home/vedan/autonomous_drone_ws/src/planning/planning_pkg/src/avoidance_planner.cpp#L26-L48):
- `BehaviorManager` arbitrates tactical state (`FOLLOW_MISSION`, `AVOID_LEFT`, `AVOID_RIGHT`, `CLIMB`, `DESCEND`, `RETURN_HOME`, `LAND`) across `/collision_warning`, `/tracked_objects_enriched`, `/flow_status`, `/occupancy_grid`, `/battery`, and `/mission_state`, enforcing `min_dwell_sec = 0.6 s` hysteresis so noisy perception edges don't flip `LEFT <-> RIGHT` at 20 Hz!
- `AvoidancePlanner` translates discrete string behaviors onto `/avoidance_offset` vectors (`forward_step = -0.4`, `lateral_step = 2.0`, `vertical_step = 1.2`).

---

## Chapter 17 (Hours 44–46): Flight Control FSM, Pure Pursuit, TerrainFollower & Safety Bubble (`MissionController`)

Read [pursuit_controller.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/pursuit_controller.cpp), [safety_bubble.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/safety_bubble.cpp), [terrain_follower.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/terrain_follower.cpp), and [mission_controller_node.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/nodes/mission_controller_node.cpp):

| Component | Key Responsibility | Highlighted Production Detail |
| :--- | :--- | :--- |
| **`PursuitController`** | Lookahead carrot selection + yaw-aligned body velocity (`Eigen::Rotation2Dd(-cyaw)`) | Shrinks `lookahead_dist` (`1.45 m -> 0.95 m`) when `local_cost >= 25` to corner tighter near clutter; applies `slewStep` acceleration limit (`max_accel = 2.2 m/s^2`) on all velocity axes. |
| **`SafetyBubble`** | Last-millisecond reflex overriding FSM velocity ([safety_bubble.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/safety_bubble.cpp#L111-L200)) | Computes ESDF outward normal `(nx, ny)` when `local_cost >= 40`, cancels inward velocity (`v_outward`), adds **tangential wall-slide** `(tx, ty)` so the drone glides parallel instead of bouncing, brakes on `/mono_scan` (`0.85 m` stop / `1.65 m` slow), and caps `bx = 0.35 m/s` on `flow.texture_dropout`. |
| **`TerrainFollower`** | Bounded world-Z altitude + rooftop hold + floor TTC guard ([terrain_follower.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/terrain_follower.cpp#L12-L72)) | Raises `target_z` when downhill/uphill `ahead_slope_rad > 0.08` or downward `under_belly_clearance_m < agl_m - 0.55`, and boosts climb + slows `vx` if `agl_m < min_agl` (`0.95 m`) or `floor_ttc_s < 1.25 s`. |
| **`FailsafeMonitor`** | Stale-odom & progress stall watchdogs | Escalates cleanly: `0.5 s` -> `FREEZE` -> `1.0 s` -> `HOVER` -> `3.0 s` -> `EMERGENCY_LAND`; battery `< 30%` triggers `RETURN_HOME` and `< 15%` triggers immediate `LAND`. |

---

## Chapter 18 (Hours 46–48): Gazebo Arena Physics, CAD Normals & Five Real Bug War Stories

Every line of robotics robustness in this repository was forged against concrete failures in our `80x80 m` (`[-40, +40]`, `arena7575.STL` + `arena7575_hills.obj`, [arena7575_mission.yaml](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/config/arena7575_mission.yaml)) tour:

| # | Bug Symptom Observed | Root Cause Found in Code/Sim | Production Fix Locked In |
| :---: | :--- | :--- | :--- |
| **1** | Gazebo **Dartsim `OdeMesh::fillArrays` segfault** on world boot | `.obj` hill visual mesh lacked vertex normals (`vn`), while concave visual triangle soup doubled as physics collider | Emitted smooth vertex normals (`vn`) into `arena7575_hills.obj` and exported binary manifold STL (`arena7575_hills_col.stl`) for Gazebo collision |
| **2** | **Infinite climb runaway (`14.87 m`)** in open air | `TerrainFollower::computeTargetWorldZ` computed `rise_cap = cur_world_z + lookahead_rise`, creating positive feedback between `cur_world_z` and target `z`! | Clamped climb ceiling strictly against `base_terrain_z + desired_agl + 1.5` ([terrain_follower.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/terrain_follower.cpp#L44-L46)) |
| **3** | **64 px sliced CAD walls causing `wall #11988` ping-pong** | `ObstacleManager` fired emergency `/obstacle_detected` on wide `wall` detections up to `2.2 m`, interrupting smooth `LazyThetaStar` routing | Tightened `wall` emergency distance threshold in [obstacle_manager.cpp](file:///home/vedan/autonomous_drone_ws/src/perception/vision_pkg/src/nodes/obstacle_manager.cpp#L62) to `std::min(max_dist, 1.25)` while `LazyThetaStar` + `SafetyBubble` handle far routing |
| **4** | **Planners dropped >3.2 m boundary paths on 40 m legs** | `PursuitController::selectLookahead` rejected any `/planned_path` whose endpoint ended `> 3.2 m` from final goal—throwing away valid local-grid frontier paths and flying straight into West barrier (`y=-14`)! | Added progress dot-product check `(d_last_to_goal + 0.5 < d_cur_to_goal && progress_dot > 0)` ([pursuit_controller.cpp](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/src/core/pursuit_controller.cpp#L35-L39)) |
| **5** | **Periodic ground stripes aliased `PyrLK` slope** | Artificial `x % 32` texture lines jumped discrete feature patches by 1 period at ~4 m/s, faking `slope_pitch_rad = +-0.55` | Switched Gazebo ground texture to non-repeating multi-scale rocky stone + normalized `baseline = max(0.6, 0.70 * agl_est_)` |

### 18.1 Day 4 Hands-On Lab (90 Minutes)
1. **Launch Full `arena7575` Hills Gazebo Simulation & Inspect Live Replanning:**
   ```bash
   source /opt/ros/lyrical/setup.bash && source /home/vedan/autonomous_drone_ws/install/setup.bash
   ros2 launch launch_pkg gazebo.launch.py
   ```
   Observe in RViz2: red walls (`cost = 100`), orange-yellow ESDF gradient collar (`cost = 15..99`), and green `/planned_path` curving smoothly *around* corners rather than grazing them. Notice the 5-leg tour (`[-32, 32] -> [32, -32] -> [32, 32] -> [-32, -32] -> [0, 0]`) defined in [arena7575_mission.yaml](file:///home/vedan/autonomous_drone_ws/src/control/mission_pkg/config/arena7575_mission.yaml).
2. **Trace `SafetyBubble` Tangential Slide Math:** Pick `(vx_w, vy_w) = (1.0, 0.0)`, ESDF normal `(nx, ny) = (-0.8, 0.6)`, `local_cost = 80`, `safety_bubble_cost = 40`. Compute `v_outward`, corrected `(vx_w, vy_w)`, and which tangent `(tx, ty)` wins (`(-0.6, -0.8)` vs `(0.6, 0.8)`).
3. **Senior Upgrade ("Beat My Code"):** Notice `PlannerSearchArena` currently flattens a 2D `w * h` array and stores only **one** height `node_z_` per `(x, y)` grid cell. What happens in a **multi-story overhang** (like flying *under* a bridge at `z = 1.5 m` vs *over* the bridge deck at `z = 5.0 m` at the exact same `(x, y)`)? Extend `PlannerSearchArena` to support a 2-layer vertical voxel stack or multi-state `(idx, z_layer)` index!

### 18.2 Day 4 Mastery Quiz
1. **Q1:** Why does Lazy Theta* postpone `lineOfSightFree3D(parent, cur)` until popping `cur` from `heap_buf_` instead of checking it on every neighbor edge?
2. **Q2:** Why does `SafetyBubble::apply` add a tangential velocity vector `(tx, ty)` aligned with existing velocity instead of purely radial repulsion `(nx, ny)`?
3. **Q3:** In `PathSmoother::smoothBspline`, what happens if the cubic B-spline rounds a corner inside a `cost >= safe_cost` zone?
4. **Q4:** Why did clamping `rise_cap` to `base_terrain_z + desired_agl + 1.5` stop the `14.87 m` climb bug even when `ahead_slope_rad` stayed positive across several ticks?

<details>
<summary><strong>Click to Verify Day 4 Answers</strong></summary>

1. Most neighbors pushed to the open heap are never popped as shortest paths before reaching the goal (or are superseded by cheaper paths). Deferring LOS checks until `popOpen()` removes ~90% of redundant 3D raycasts.
2. Pure radial repulsion fights head-on against forward pursuit velocity, deadlocking the drone in front of a perpendicular wall (`vx_net = 0`) or causing bounce oscillation. Tangential projection steers sideways along the contour smoothly.
3. Line 247 detects `!cellTraversable3D(...)` and aborts `smoothBspline`, returning the pre-verified polyline `poly` cleanly without risking obstacle clipping.
4. `base_terrain_z` comes from downward optical flow relative to ground level rather than integrating commanded altitude back into the ceiling, breaking the positive feedback loop between `cur_world_z` and target `z`.

</details>
