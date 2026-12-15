"""不接车的自检：同一套建图链路，数据源换成模拟房间。

    ros2 launch maturo_map selftest.launch.py
    # 等 40 秒左右，另开终端
    ros2 run maturo_map save_map ~/maps/selftest
    ros2 run maturo_map map_quality ~/maps/selftest.pgm
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from maturo_map.launch_helpers import common_nodes


def generate_launch_description():
    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument('rate', default_value='30.0'))
    ld.add_action(DeclareLaunchArgument('dt_scale', default_value='1.5'))

    common_nodes(ld, [
        Node(
            package='maturo_map', executable='sim_world', name='sim_world',
            output='screen',
            parameters=[{'rate': LaunchConfiguration('rate'),
                         'dt_scale': LaunchConfiguration('dt_scale')}],
        ),
    ])
    return ld