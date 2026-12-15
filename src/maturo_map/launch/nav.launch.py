"""实车到点导航：在定位基线上叠加规划、控制、行为树。

    ros2 launch maturo_map nav.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

    localization_nodes = ['map_server', 'amcl']
    navigation_nodes = [
        'planner_server', 'controller_server',
        'behavior_server', 'bt_navigator',
        'smoother_server', 'velocity_smoother',
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='/home/dev/maps/room.yaml',
            description='地图 yaml 路径'),
        DeclareLaunchArgument(
            'params_file', default_value='/home/dev/maps/nav2_params.yaml',
            description='Nav2 参数文件'),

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
            parameters=[{'autostart': True, 'node_names': localization_nodes}]),

        Node(
            package='nav2_planner', executable='planner_server', name='planner_server',
            output='screen', parameters=[params_file]),
        Node(
            package='nav2_controller', executable='controller_server', name='controller_server',
            output='screen', parameters=[params_file]),
        Node(
            package='nav2_behaviors', executable='behavior_server', name='behavior_server',
            output='screen', parameters=[params_file]),
        Node(
            package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
            output='screen', parameters=[params_file]),
        Node(
            package='nav2_smoother', executable='smoother_server', name='smoother_server',
            output='screen', parameters=[params_file]),
        Node(
            package='nav2_velocity_smoother', executable='velocity_smoother',
            name='velocity_smoother', output='screen', parameters=[params_file]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{'autostart': True, 'node_names': navigation_nodes}]),
    ])
