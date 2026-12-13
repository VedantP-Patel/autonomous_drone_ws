# world_model_pkg

Version 6.0 persistent object memory and occupancy grid package.

## Nodes

### 1. `world_model_node` (`src/world_model_node.cpp`)
- **Subscribes:** `/tracked_objects_enriched` (`drone_interfaces::msg::TrackedObjects`), `/odom` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/world_model` (`drone_interfaces::msg::WorldObjects`, 10 Hz)
- **Parameters:** `memory_timeout` (default: `2.0` s), `image_width` (`640.0`), `fov_scale` (`0.002`)
- **Behavior:** Predicts occluded object positions (`x += vx * dt; y += vy * dt;`) until `memory_timeout` expires.

### 2. `occupancy_manager` (`src/occupancy_manager.cpp`)
- **Subscribes:** `/world_model` (`drone_interfaces::msg::WorldObjects`), `/odom` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/occupancy_grid` (`nav_msgs::msg::OccupancyGrid`, `20x20` grid centered on the drone)
- **Parameters:** `resolution` (default: `1.0` m/cell), `high_threat_threshold` (`0.5`)

## Build & Run

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select drone_interfaces world_model_pkg
source install/setup.bash
ros2 run world_model_pkg world_model_node
ros2 run world_model_pkg occupancy_manager
```
