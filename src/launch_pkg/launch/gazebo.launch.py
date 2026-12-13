import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    world_path = os.path.join(
        get_package_share_directory('isdc_autonomy'),
        'worlds',
        'mars_arena.sdf'
    )
    ros_gz_sim_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'),
        'launch',
        'gz_sim.launch.py'
    )
    autonomy_launch = os.path.join(
        get_package_share_directory('launch_pkg'),
        'launch',
        'autonomy.launch.py'
    )
    rviz_config = os.path.join(
        get_package_share_directory('launch_pkg'),
        'config',
        'drone_map.rviz'
    )

    gz_args = LaunchConfiguration('gz_args')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_args',
            default_value=f'-r {world_path}',
            description='Arguments passed to gz sim (use "-r -s <world>" for headless)'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 side-by-side for live occupancy map visualization'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ros_gz_sim_launch),
            launch_arguments={'gz_args': gz_args}.items()
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/gz_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/moving_person_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            ],
            output='screen'
        ),
        Node(
            package='isdc_autonomy',
            executable='twist_relay',
            output='screen'
        ),
        Node(
            package='isdc_autonomy',
            executable='moving_obstacle',
            output='screen'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(autonomy_launch)
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            additional_env={'QT_QPA_PLATFORM': 'xcb'},
            condition=IfCondition(use_rviz),
            output='screen'
        ),
    ])
