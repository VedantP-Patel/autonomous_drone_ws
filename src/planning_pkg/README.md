# planning_pkg

Version 5 decision-making, obstacle avoidance, and path-planning package.

## Nodes

### 1. `behavior_manager` (`src/behavior_manager.cpp`)
- **Subscribes:** `/collision_warning`, `/tracked_objects_enriched`, `/battery`, `/mission_state`
- **Publishes:** `/behavior_command` (`std_msgs::msg::String`: `FOLLOW_MISSION`, `AVOID_LEFT`, `AVOID_RIGHT`, `CLIMB`, `DESCEND`, `RETURN_HOME`, `LAND`)
- **Parameters:** `image_width` (`640.0`), `safe_distance` (`3.0` m), `threat_threshold` (`0.5`)

### 2. `avoidance_planner` (`src/avoidance_planner.cpp`)
- **Subscribes:** `/behavior_command` (`std_msgs::msg::String`)
- **Publishes:** `/avoidance_offset` (`geometry_msgs::msg::Point`)
- **Parameters:** `lateral_step` (`2.0` m), `vertical_step` (`1.5` m)

### 3. `path_planner` (`src/path_planner.cpp`)
- **Subscribes:** `/odom`, `/mission_waypoint`, `/avoidance_offset`
- **Publishes:** `/safe_waypoint` (`geometry_msgs::msg::PointStamped`)

## Build & Run

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces planning_pkg
source install/setup.bash
ros2 run planning_pkg behavior_manager
ros2 run planning_pkg avoidance_planner
ros2 run planning_pkg path_planner
```
