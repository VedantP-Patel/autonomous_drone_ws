# world_model_pkg

World-fixed Log-Odds Bayesian occupancy mapping, OpenCV Euclidean Signed Distance Field (ESDF) inflation, persistent object memory, and shader-free RViz2 markers.

## Nodes

### 1. `world_model_node` (`src/world_model_node.cpp`)
- **Subscribes:** `/tracked_objects_enriched` (`drone_interfaces::msg::TrackedObjects`), `/flow_status` (`drone_interfaces::msg::FlowStatus`), `/odom` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/world_model` (`drone_interfaces::msg::WorldObjects`, 10 Hz)
- **Parameters:** `memory_timeout` (`1.5` s dynamic), `static_memory_timeout` (`30.0` s walls/pillars), `static_dedup_radius` (`0.70` m)
- **Behavior:** Projects detections into ENU `odom` coordinates with yaw rotation and short linear motion prediction for occluded moving obstacles.

### 2. `occupancy_manager` (`src/occupancy_manager.cpp`)
- **Subscribes:** `/mono_scan` (`drone_interfaces::msg::MonoScan`), `/world_model` (`drone_interfaces::msg::WorldObjects`), `/odom` (`nav_msgs::msg::Odometry`)
- **Publishes:** `/occupancy_grid` (`nav_msgs::msg::OccupancyGrid`, `120x120 @ 0.25 m`), `/occupancy_markers` (`visualization_msgs::msg::Marker`, `CUBE_LIST` for RViz2)
- **Parameters:** `grid_size` (`120`), `resolution` (`0.25` m), `world_fixed` (`true`), `robot_radius` (`0.70` m), `inflation_radius` (`1.65` m)
- **Behavior:** Executes single-scan hit-wins Bresenham DDA raycasting on `/mono_scan` (clearing dynamic trails while preserving walls outside FOV), overlays dynamic actors with velocity lookahead, runs `cv::distanceTransform` (`DIST_L2`) ESDF inflation, and publishes shader-free 3D RViz markers.
