# launch_pkg

Top-level ROS 2 launch package for Gazebo Sim, mock simulation, and real Pixhawk 6C Mini hardware (PX4 & ArduPilot).

## Launch Files
- **`autonomy.launch.py`**: Launches static sensor TFs + core V7 autonomy nodes (`mission_controller`, `front_flow_node`, `downward_vision_node`, `detector_node`, `obstacle_manager`, `tracker_node`, `collision_predictor`, `state_estimator`, `distance_fusion_node`, `local_map_builder`, `behavior_manager`, `avoidance_planner`, `path_planner`, `world_model_node`, `occupancy_manager`). Exposes `use_sim_time`, `use_stub_camera`, `model_path`, `depth_model_path`, and `gazebo_color_mode` (default `false` for hardware safety).
- **`gazebo.launch.py`**: Starts Gazebo Sim (`mars_arena.sdf`), `ros_gz_bridge` (including `/world/mars_arena/clock -> /clock` and `/camera/*/camera_info`), `twist_relay`, `moving_obstacle`, `autonomy.launch.py` (`gazebo_color_mode:=true`, `pose_topic:=/local_pose`), and delayed (`3.5 s`) side-by-side **RViz2** (`QT_QPA_PLATFORM=xcb`) using shader-free `/occupancy_markers`.
- **`px4_autonomy.launch.py`**: Hardware launch for Pixhawk 6C Mini PX4 (`MicroXRCEAgent`, `px4_offboard_bridge` with `gps_denied:=true` VIO relay on `/visual_odom -> /fmu/in/vehicle_visual_odometry` + `/mono_scan -> /fmu/in/obstacle_distance`, optional ESP32 agent, forwards `model_path` & `depth_model_path`, `gazebo_color_mode:=false`).
- **`ardupilot_autonomy.launch.py`**: Hardware launch for Pixhawk 6C Mini ArduPilot (`mavros`, `ardupilot_mavros_bridge` in `GUIDED` mode relaying `/visual_odom -> /mavros/vision_pose/pose` and `/mono_scan -> /mavros/obstacle/send` with `NaN` for invalid rays, optional ESP32 agent, forwards `model_path` & `depth_model_path`, `gazebo_color_mode:=false`).
- **`simulation.launch.py`**: Lightweight headless/kinematic stack using `mock_drone` + `use_stub_camera:=true`.

## Usage
```bash
# Gazebo Sim + RViz2:
ros2 launch launch_pkg gazebo.launch.py

# Headless Gazebo (no GUI):
ros2 launch launch_pkg gazebo.launch.py use_rviz:=false gz_args:="-r -s $(ros2 pkg prefix isdc_autonomy)/share/isdc_autonomy/worlds/mars_arena.sdf"

# PX4 / ArduPilot Real Hardware (provide ONNX weights for real-world obstacles):
ros2 launch launch_pkg px4_autonomy.launch.py model_path:=/path/to/yolo11n.onnx depth_model_path:=/path/to/depth.onnx
ros2 launch launch_pkg ardupilot_autonomy.launch.py model_path:=/path/to/yolo11n.onnx
```
