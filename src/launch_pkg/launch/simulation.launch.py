import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    autonomy_launch = os.path.join(
        get_package_share_directory('launch_pkg'),
        'launch',
        'autonomy.launch.py'
    )

    return LaunchDescription([
        Node(
            package='isdc_autonomy',
            executable='mock_drone',
            output='screen'
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(autonomy_launch),
            launch_arguments={
                'use_sim_time': 'false',
                'use_stub_camera': 'true',
            }.items()
        ),
    ])
