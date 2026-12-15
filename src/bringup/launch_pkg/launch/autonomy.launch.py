import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_mission_params = os.path.join(
        get_package_share_directory('isdc_autonomy'),
        'config',
        'mission_params.yaml',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_stub_camera = LaunchConfiguration('use_stub_camera')
    front_image_topic = LaunchConfiguration('front_image_topic')
    downward_image_topic = LaunchConfiguration('downward_image_topic')
    model_path = LaunchConfiguration('model_path')
    depth_model_path = LaunchConfiguration('depth_model_path')
    gazebo_color_mode = LaunchConfiguration('gazebo_color_mode')
    grid_size = LaunchConfiguration('grid_size')
    resolution = LaunchConfiguration('resolution')
    mission_params_file = LaunchConfiguration('mission_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_stub_camera', default_value='false'),
        DeclareLaunchArgument('front_image_topic', default_value='/camera/front/image_raw'),
        DeclareLaunchArgument('downward_image_topic', default_value='/camera/downward/image_raw'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('depth_model_path', default_value=''),
        DeclareLaunchArgument('gazebo_color_mode', default_value='false'),
        DeclareLaunchArgument('grid_size', default_value='120'),
        DeclareLaunchArgument('resolution', default_value='0.25'),
        DeclareLaunchArgument('mission_params_file', default_value=default_mission_params),

        # REP-103 / REP-105 static sensor transforms relative to base_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0.20', '--y', '0', '--z', '0.04',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'base_link', '--child-frame-id', 'front_camera_link',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '-1.5707963', '--pitch', '0', '--yaw', '-1.5707963',
                '--frame-id', 'front_camera_link', '--child-frame-id', 'front_camera_optical',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '-0.06',
                '--roll', '0', '--pitch', '1.5707963', '--yaw', '0',
                '--frame-id', 'base_link', '--child-frame-id', 'downward_camera_link',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        Node(
            package='isdc_autonomy',
            executable='mission_controller',
            output='screen',
            parameters=[mission_params_file, {'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
        ),
        Node(
            package='vision_pkg',
            executable='camera_node',
            output='screen',
            condition=IfCondition(use_stub_camera),
            parameters=[{
                'use_sim_time': use_sim_time,
                'width': 640,
                'height': 480,
                'frame_id': 'front_camera_link',
            }],
        ),
        Node(
            package='vision_pkg',
            executable='front_flow_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'image_topic': front_image_topic,
            }],
        ),
        Node(
            package='vision_pkg',
            executable='downward_vision_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'image_topic': downward_image_topic,
            }],
        ),
        Node(
            package='vision_pkg',
            executable='detector_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'detection_fps': 10.0,
                'image_topic': front_image_topic,
                'model_path': model_path,
                'depth_model_path': depth_model_path,
                'gazebo_color_mode': gazebo_color_mode,
            }],
        ),
        Node(
            package='vision_pkg',
            executable='obstacle_manager',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'min_confidence': 0.5,
                'min_track_hits': 2,
            }],
        ),
        Node(
            package='tracking_pkg',
            executable='tracker_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='tracking_pkg',
            executable='collision_predictor',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
        ),
        Node(
            package='navigation_pkg',
            executable='state_estimator',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='navigation_pkg',
            executable='distance_fusion_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='navigation_pkg',
            executable='local_map_builder',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='planning_pkg',
            executable='behavior_manager',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
        ),
        Node(
            package='planning_pkg',
            executable='avoidance_planner',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='planning_pkg',
            executable='path_planner',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
        ),
        Node(
            package='world_model_pkg',
            executable='world_model_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
        ),
        Node(
            package='world_model_pkg',
            executable='occupancy_manager',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'pose_topic': '/local_pose',
                'grid_size': ParameterValue(grid_size, value_type=int),
                'resolution': ParameterValue(resolution, value_type=float),
            }],
        ),
    ])
