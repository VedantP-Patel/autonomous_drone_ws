# launch_pkg

Top-level ROS 2 launch package for running the full autonomous drone stack (V1–V5).

## Launch Files

- **`autonomy.launch.py`**: Launches `mission_controller`, `camera_node`, `detector_node`, `obstacle_manager`, `tracker_node`, `collision_predictor`, `distance_fusion_node`, `behavior_manager`, `avoidance_planner`, and `path_planner`.
- **`simulation.launch.py`**: Launches `mock_drone` alongside `autonomy.launch.py` for full simulated end-to-end testing.

## Usage

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select launch_pkg
source install/setup.bash
ros2 launch launch_pkg simulation.launch.py
```
