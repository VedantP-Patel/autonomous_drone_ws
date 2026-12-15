# isdc_autonomy (`mission_pkg`)

Core flight state machine, safety watchdogs, lookahead S-curve controller, Gazebo `mars_arena.sdf` world (`Part2.STL`), and kinematic simulation helpers.

## Nodes & Files
- **`mission_controller` (`src/mission_controller.cpp`)**:
  - 6-state FSM (`TAKEOFF`, `FLY_TO_WAYPOINT`, `HOVER`, `AVOID_OBSTACLE`, `RETURN_HOME`, `LAND`) at `20 Hz` synced to `/clock` when `use_sim_time:=true`.
  - Follows ESDF A\* B-spline `/planned_path` using monotonic lookahead pursuit (`lookahead_dist = 1.45 m`, shrinking to `0.85 m` near walls, `3.2 m` snapped-goal tolerance), accepts planner-snapped safe arrivals, advances blocked corner waypoints (`>= 3` avoids / `14 s` stalled near goal), smoothly pre-yaws in `HOVER`, respects an in-FOV Look-Where-You-Fly yaw gate (`|yaw_error| <= 0.42 rad`, strictly inside the `±30°` front camera cone), and applies acceleration slew limiting (`max_accel = 2.2 m/s²`).
  - Runs a **20 Hz Reactive ESDF + `/mono_scan` Safety Bubble** (`apply_safety_bubble`) that projects out inward velocity against `cost >= 65` cells, damps forward speed inside `1.15 -> 0.75 m` scan rays, caps speed on `texture_dropout`, and validates `AVOID_OBSTACLE` exit vectors against `/occupancy_grid`.
  - Timeout-differentiated stall guard (`1.4 s` translating / `3.2 s` yawing) triggering a `0.95 s` direct body-frame reverse unstick pulse in `AVOID_OBSTACLE` before yielding back to A\*.
  - 3-level odometry watchdog (`FREEZE` -> `HOVER` -> `EMERGENCY_LAND`), battery failsafe (`< 30%` RTL, `< 15%` LAND), ArUco visual centering + `/land_detected` touchdown, configurable `pose_topic` (`"/odom"` / `"/local_pose"`), and `tf2_ros` `odom -> base_link` broadcaster.
- **`mock_drone` (`src/mock_drone.cpp`)**: 50 Hz kinematic simulator integrating body FLU `/cmd_vel` into `/odom`.
- **`twist_relay` (`src/twist_relay.cpp`)**: Relays `/cmd_vel` (`TwistStamped`) to Gazebo `/gz_cmd_vel` (`Twist`).
- **`moving_obstacle` (`src/moving_obstacle.cpp`)**: Moves `moving_person` in Gazebo and publishes simulated `/battery`.
- **`worlds/mars_arena.sdf`**: `25m x 25m` custom CAD mesh (`Part2.STL`), 3 pillars, `moving_person`, `DICT_4X4_50` ArUco `landing_pad`, IMU, and dual mono RGB cameras.

## Build & Run
```bash
cd ~/autonomous_drone_ws
colcon build --packages-select isdc_autonomy
source install/setup.bash
ros2 launch launch_pkg gazebo.launch.py
```
