from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='isdc_autonomy',
            executable='mission_controller',
            output='screen'
        ),
        Node(
            package='vision_pkg',
            executable='camera_node',
            output='screen',
            parameters=[{
                'width': 640,
                'height': 480,
                'frame_id': 'camera_link'
            }]
        ),
        Node(
            package='vision_pkg',
            executable='detector_node',
            output='screen',
            parameters=[{
                'detection_fps': 5.0
            }]
        ),
        Node(
            package='vision_pkg',
            executable='obstacle_manager',
            output='screen',
            parameters=[{
                'min_confidence': 0.5,
                'min_track_hits': 2
            }]
        ),
        Node(
            package='tracking_pkg',
            executable='tracker_node',
            output='screen'
        ),
        Node(
            package='tracking_pkg',
            executable='collision_predictor',
            output='screen'
        ),
        Node(
            package='navigation_pkg',
            executable='distance_fusion_node',
            output='screen'
        ),
        Node(
            package='planning_pkg',
            executable='behavior_manager',
            output='screen'
        ),
        Node(
            package='planning_pkg',
            executable='avoidance_planner',
            output='screen'
        ),
        Node(
            package='planning_pkg',
            executable='path_planner',
            output='screen'
        ),
        Node(
            package='world_model_pkg',
            executable='world_model_node',
            output='screen'
        ),
        Node(
            package='world_model_pkg',
            executable='occupancy_manager',
            output='screen'
        ),
    ])
