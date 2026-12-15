import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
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
    arena_mission_params = os.path.join(
        get_package_share_directory('isdc_autonomy'),
        'config',
        'arena7575_mission.yaml'
    )

    gz_args = LaunchConfiguration('gz_args')
    use_rviz = LaunchConfiguration('use_rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        additional_env={'QT_QPA_PLATFORM': 'xcb'},
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_args',
            default_value=f'-r {world_path}',
            description='Arguments passed to gz sim (use "-r -s <world>" for headless)'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 side-by-side for live occupancy map and A* path visualization'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ros_gz_sim_launch),
            launch_arguments={'gz_args': gz_args}.items()
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/world/mars_arena/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
                '/gz_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/moving_person_cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/camera/front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/front/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/camera/downward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/downward/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ],
            remappings=[('/world/mars_arena/clock', '/clock')],
            output='screen'
        ),
        Node(
            package='isdc_autonomy',
            executable='twist_relay',
            parameters=[{'use_sim_time': True}],
            output='screen'
        ),
        Node(
            package='isdc_autonomy',
            executable='moving_obstacle',
            parameters=[{'use_sim_time': True, 'publish_battery': True}],
            output='screen'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(autonomy_launch),
            launch_arguments={
                'use_sim_time': 'true',
                'use_stub_camera': 'false',
                'gazebo_color_mode': 'true',
                'front_image_topic': '/camera/front/image_raw',
                'downward_image_topic': '/camera/downward/image_raw',
                'grid_size': '200',
                'resolution': '0.40',
                'mission_params_file': arena_mission_params,
            }.items()
        ),
        # Delay RViz2 launch by 3.5s so Gazebo finishes mapping its window first and RViz pops cleanly on top
        TimerAction(
            period=3.5,
            actions=[rviz_node],
        ),
    ])
