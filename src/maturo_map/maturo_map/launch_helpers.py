"""map.launch.py 和 selftest.launch.py 共用的节点装配。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def common_nodes(ld, extra):
    pkg = get_package_share_directory('maturo_map')

    laser_z = LaunchConfiguration('laser_z')
    png = LaunchConfiguration('png')
    explore = LaunchConfiguration('explore')

    ld.add_action(DeclareLaunchArgument(
        'laser_z', default_value='0.12', description='雷达安装高度（米）'))
    ld.add_action(DeclareLaunchArgument(
        'png', default_value=os.path.expanduser('~/maps/live_map.png'),
        description='实时地图 PNG 输出路径'))
    ld.add_action(DeclareLaunchArgument(
        'explore', default_value='false', description='是否启动前沿自主探索'))
    ld.add_action(DeclareLaunchArgument(
        'slam_params', default_value=os.path.join(pkg, 'config', 'slam.yaml')))

    for n in extra:
        ld.add_action(n)

    ld.add_action(Node(
        package='maturo_map', executable='tf_bridge', name='tf_bridge',
        output='screen',
        parameters=[{'laser_z': laser_z}],
    ))

    ld.add_action(Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', output='screen',
        parameters=[LaunchConfiguration('slam_params'), {'use_sim_time': False}],
    ))

    ld.add_action(Node(
        package='maturo_map', executable='live_map', name='live_map',
        output='screen',
        parameters=[{'png': png, 'scale': 2}],
    ))

    ld.add_action(Node(
        package='maturo_map', executable='explore', name='explore',
        output='screen', condition=IfCondition(explore),
        parameters=[{'max_linear': 0.08, 'max_angular': 0.25, 'obstacle_distance': 0.30}],
    ))
    return ld