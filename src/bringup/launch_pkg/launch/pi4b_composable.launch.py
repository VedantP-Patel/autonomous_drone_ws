import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    model_path = LaunchConfiguration('model_path')
    depth_model_path = LaunchConfiguration('depth_model_path')

    vision_cfg = os.path.join(
        get_package_share_directory('vision_pkg'), 'config', 'detector_pi4b.yaml')
    planner_cfg = os.path.join(
        get_package_share_directory('planning_pkg'), 'config', 'planner.yaml')
    mission_cfg = os.path.join(
        get_package_share_directory('isdc_autonomy'), 'config', 'mission_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('depth_model_path', default_value=''),

        # Zero-copy intra-process container for Raspberry Pi 4B vision & tracking pipeline
        ComposableNodeContainer(
            name='vision_perception_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=[
                ComposableNode(
                    package='vision_pkg',
                    plugin='vision_pkg::DetectorNode',
                    name='detector_node',
                    parameters=[
                        vision_cfg,
                        {
                            'use_sim_time': use_sim_time,
                            'model_path': model_path,
                            'depth_model_path': depth_model_path,
                        },
                    ],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='vision_pkg',
                    plugin='vision_pkg::FrontFlowNode',
                    name='front_flow_node',
                    parameters=[{'use_sim_time': use_sim_time}],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='vision_pkg',
                    plugin='vision_pkg::DownwardVisionNode',
                    name='downward_vision_node',
                    parameters=[{'use_sim_time': use_sim_time}],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='tracking_pkg',
                    plugin='tracking_pkg::TrackerNode',
                    name='tracker_node',
                    parameters=[{'use_sim_time': use_sim_time}],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
            ],
            output='screen',
        ),

        # Composable Planning + Control container
        ComposableNodeContainer(
            name='autonomy_core_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_mt',
            composable_node_descriptions=[
                ComposableNode(
                    package='world_model_pkg',
                    plugin='world_model_pkg::OccupancyManager',
                    name='occupancy_manager',
                    parameters=[{'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='planning_pkg',
                    plugin='planning_pkg::PathPlannerNode',
                    name='path_planner',
                    parameters=[planner_cfg, {'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
                ComposableNode(
                    package='isdc_autonomy',
                    plugin='isdc_autonomy::MissionControllerNode',
                    name='mission_controller',
                    parameters=[mission_cfg, {'use_sim_time': use_sim_time, 'pose_topic': '/local_pose'}],
                    extra_arguments=[{'use_intra_process_comms': True}],
                ),
            ],
            output='screen',
        ),

        Node(package='navigation_pkg', executable='state_estimator', output='screen'),
        Node(package='navigation_pkg', executable='distance_fusion_node', output='screen'),
        Node(package='world_model_pkg', executable='world_model_node', output='screen'),
        Node(package='navigation_pkg', executable='local_map_builder', output='screen'),
        Node(package='tracking_pkg', executable='collision_predictor', output='screen'),
        Node(package='planning_pkg', executable='behavior_manager', output='screen'),
    ])
