"""定位基线：tf 桥接 + 地图服务 + AMCL 重定位。

不启动规划/控制器，不下发速度，只验证 map→odom→base_link→laser 链与定位收敛。

    ros2 launch maturo_map nav_localization.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    lifecycle_nodes = ['map_server', 'amcl']

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='/home/dev/maps/room.yaml',
            description='地图 yaml 路径'),
        DeclareLaunchArgument(
            'params_file', default_value='/home/dev/maps/nav2_params.yaml',
            description='Nav2 参数文件'),

        # /odom -> base_link -> laser_frame TF 桥接（复用建图同款）
        Node(
            package='maturo_map', executable='tf_bridge', name='tf_bridge',
            output='screen', parameters=[{'laser_z': 0.12}]),

        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen',
            parameters=[params_file, {'yaml_filename': map_yaml}]),

        Node(
            package='nav2_amcl', executable='amcl', name='amcl',
            output='screen', parameters=[params_file]),

        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{'autostart': True, 'node_names': lifecycle_nodes}]),
    ])
