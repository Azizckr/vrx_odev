import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('vrx_odev')
    pid_yaml = os.path.join(pkg_share, 'config', 'pid.yaml')

    return LaunchDescription([
        Node(
            package='vrx_odev',
            executable='hedef_pid',
            name='hedef_pid',
            output='screen',
            parameters=[pid_yaml, {'use_sim_time': True}],
        )
    ])
