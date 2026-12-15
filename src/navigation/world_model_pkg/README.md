# world_model_pkg

World-fixed Log-Odds Bayesian occupancy mapping, OpenCV Euclidean Signed Distance Field (ESDF) inflation, persistent object memory, and shader-free RViz2 markers.

## Nodes

### 1. `world_model_node` (`src/world_model_node.cpp`)
- **Subscribes:** `/tracked_objects_enriched` (`drone_interfaces::msg::TrackedObjects`), `/odom` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/world_model` (`drone_interfaces::msg::WorldObjects`, 10 Hz)
- **Parameters:** `memory_timeout` (`1.5` s dynamic), `static_memory_timeout` (`8.0` s walls/pillars), `static_dedup_radius` (`0.70` m), `max_tracked_range` (`10.0` m)
- **Behavior:** Projects tracked detections (`<= 10.0 m`) into ENU `odom` coordinates with yaw rotation and short linear motion prediction for occluded moving obstacles.

### 2. `occupancy_manager` (`src/occupancy_manager.cpp`)
- **Subscribes:** `/mono_scan` (`drone_interfaces::msg::MonoScan`), `/world_model` (`drone_interfaces::msg::WorldObjects`), `/odom` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/occupancy_grid` (`nav_msgs::msg::OccupancyGrid`, `120x120 @ 0.25 m`), `/occupancy_markers` (`visualization_msgs::msg::Marker`, 3-tier `CUBE_LIST` for RViz2)
- **Parameters:** `grid_size` (`120`), `resolution` (`0.25` m), `world_fixed` (`true`), `robot_radius` (`0.55` m), `inflation_radius` (`1.45` m), `log_odds_hit` (`0.42`), `log_odds_miss` (`0.45`), `log_odds_thresh` (`0.80`), `pose_topic` (`"/odom"` / `"/local_pose"`)
- **Behavior:** Looks up pose-synchronized odometry from a 60-entry `pose_history_` ring buffer, runs multi-frame hit-wins `cv::LineIterator` raycasting on `/mono_scan` (requiring `2+` consistent hits to turn lethal red), separates raw obstacle cores (`cost = 100`) from `robot_radius` inflation buffers (`95..99`), runs `cv::distanceTransform` (`DIST_L2`) ESDF inflation, and publishes 3-tier Red/Coral/Amber RViz markers.
