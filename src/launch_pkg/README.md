# launch_pkg

Top-level ROS 2 launch package for running the full autonomous drone stack (V1–V6).

## Launch Files

- **`autonomy.launch.py`**: Launches `mission_controller`, `camera_node`, `detector_node`, `obstacle_manager`, `tracker_node`, `collision_predictor`, `distance_fusion_node`, `behavior_manager`, `avoidance_planner`, `path_planner`, `world_model_node`, and `occupancy_manager`.
- **`simulation.launch.py`**: Launches `mock_drone` alongside `autonomy.launch.py` for lightweight kinematic testing.
- **`gazebo.launch.py`**: Launches Gazebo Sim (`mars_arena.sdf` with obstacles and a 640×480 front camera), `ros_gz_bridge` (`/odom`, `/cmd_vel`, `/camera/image_raw`), and `autonomy.launch.py`.

## Usage

### Mock Drone Simulation
```bash
ros2 launch launch_pkg simulation.launch.py
```

### Gazebo Sim
```bash
ros2 launch launch_pkg gazebo.launch.py
```
Or headless:
```bash
ros2 launch launch_pkg gazebo.launch.py gz_args:="-r -s $(ros2 pkg prefix isdc_autonomy)/share/isdc_autonomy/worlds/mars_arena.sdf"
```

### Map Visualization (RViz2)
```bash
rviz2 -d $(ros2 pkg prefix launch_pkg)/share/launch_pkg/config/drone_map.rviz
```
