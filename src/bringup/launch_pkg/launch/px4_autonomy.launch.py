import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    autonomy_launch = os.path.join(
        get_package_share_directory('launch_pkg'),
        'launch',
        'autonomy.launch.py'
    )
    composable_launch = os.path.join(
        get_package_share_directory('launch_pkg'),
        'launch',
        'pi4b_composable.launch.py'
    )

    serial_dev = LaunchConfiguration('serial_dev')
    baud = LaunchConfiguration('baud')
    auto_arm = LaunchConfiguration('auto_arm')
    gps_denied = LaunchConfiguration('gps_denied')
    launch_agent = LaunchConfiguration('launch_agent')
    esp32_dev = LaunchConfiguration('esp32_dev')
    launch_esp32_agent = LaunchConfiguration('launch_esp32_agent')
    use_composable = LaunchConfiguration('use_composable')
    model_path = LaunchConfiguration('model_path')
    depth_model_path = LaunchConfiguration('depth_model_path')
    front_image_topic = LaunchConfiguration('front_image_topic')
    downward_image_topic = LaunchConfiguration('downward_image_topic')

    return LaunchDescription([
        DeclareLaunchArgument('serial_dev', default_value='/dev/serial0'),
        DeclareLaunchArgument('baud', default_value='921600'),
        DeclareLaunchArgument('auto_arm', default_value='false'),
        DeclareLaunchArgument('gps_denied', default_value='false'),
        DeclareLaunchArgument('launch_agent', default_value='true'),
        DeclareLaunchArgument('esp32_dev', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('launch_esp32_agent', default_value='false'),
        DeclareLaunchArgument('use_composable', default_value='true'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('depth_model_path', default_value=''),
        DeclareLaunchArgument('front_image_topic', default_value='/camera/front/image_raw'),
        DeclareLaunchArgument('downward_image_topic', default_value='/camera/downward/image_raw'),

        ExecuteProcess(
            cmd=['MicroXRCEAgent', 'serial', '--dev', serial_dev, '-b', baud],
            condition=IfCondition(launch_agent),
            output='screen',
        ),
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            arguments=['serial', '--dev', esp32_dev, '-b', '115200'],
            condition=IfCondition(launch_esp32_agent),
            output='screen',
        ),
        Node(
            package='autopilot_bridge_pkg',
            executable='px4_offboard_bridge',
            output='screen',
            parameters=[{
                'auto_arm': auto_arm,
                'relay_visual_odom': gps_denied,
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(composable_launch),
            condition=IfCondition(use_composable),
            launch_arguments={
                'use_sim_time': 'false',
                'model_path': model_path,
                'depth_model_path': depth_model_path,
                'front_image_topic': front_image_topic,
                'downward_image_topic': downward_image_topic,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(autonomy_launch),
            condition=UnlessCondition(use_composable),
            launch_arguments={
                'use_sim_time': 'false',
                'use_stub_camera': 'false',
                'gazebo_color_mode': 'false',
                'model_path': model_path,
                'depth_model_path': depth_model_path,
                'front_image_topic': front_image_topic,
                'downward_image_topic': downward_image_topic,
            }.items(),
        ),
    ])
