# planning_pkg

ESDF-weighted A\* + Uniform Cubic B-Spline trajectory generation and costmap-validated behavior arbitration.

## Nodes

### 1. `path_planner` (`src/path_planner.cpp`)
- **Subscribes:** `/odom`, `/mission_waypoint`, `/occupancy_grid`
- **Publishes:** `/planned_path` (`nav_msgs::msg::Path`, 10 Hz), `/safe_waypoint` (`geometry_msgs::msg::PointStamped`)
- **Parameters:** `lethal_cost_threshold` (`95`), `los_cost_threshold` (`76`), `replan_cost_threshold` (`60`), `lookahead_distance` (`1.45` m), `replan_improvement_ratio` (`0.88`), `esdf_weight` (`0.12`)
- **Behavior:** Runs 8-connected ESDF-weighted A\* (with inflated-start escape radius `<= 7.5` cells), string-pulls line-of-sight segments, and refines waypoints with a collision-checked Uniform Cubic B-Spline smoother.

### 2. `behavior_manager` (`src/behavior_manager.cpp`)
- **Subscribes:** `/collision_warning`, `/tracked_objects_enriched`, `/flow_status`, `/occupancy_grid`, `/odom`, `/battery`, `/mission_state`
- **Publishes:** `/behavior_command` (`std_msgs::msg::String`)
- **Behavior:** Validates `AVOID_LEFT` vs. `AVOID_RIGHT` vs. `CLIMB` against actual `/occupancy_grid` corridor clearance with `0.6 s` dwell hysteresis.

### 3. `avoidance_planner` (`src/avoidance_planner.cpp`)
- **Subscribes:** `/behavior_command`
- **Publishes:** `/avoidance_offset` (`geometry_msgs::msg::Point`)
- **Parameters:** `forward_step` (`-0.4` m), `lateral_step` (`2.0` m), `vertical_step` (`1.2` m).
