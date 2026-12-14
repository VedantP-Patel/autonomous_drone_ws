from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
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
            executable='front_flow_node',
            output='screen',
            parameters=[{
                'image_topic': '/camera/image_raw'
            }]
        ),
        Node(
            package='vision_pkg',
            executable='detector_node',
            output='screen',
            parameters=[{
                'detection_fps': 5.0,
                'image_topic': '/camera/image_raw'
            }]
        ),
        Node(
            package='vision_pkg',
            executable='obstacle_manager',
            output='screen',
            parameters=[{
                'min_confidence': 0.5
            }]
        )
    ])
