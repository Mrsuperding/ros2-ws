#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Maturo 小车 SLAM 建图一键启动

节点构成：
  1. static_transform_publisher  base_link -> laser_frame   （雷达安装外参）
  2. odom_tf_bridge              /odom -> TF odom->base_link（小车本身不发 TF）
  3. slam_toolbox                async_slam_toolbox_node      （建图核心）
  4. live_map_view               /map -> PNG 实时出图          （无 GUI 也能看）

用法：
  ros2 launch maturo_slam slam.launch.py
  ros2 launch maturo_slam slam.launch.py laser_z:=0.12 png:=/tmp/m.png
  ros2 launch maturo_slam slam.launch.py rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('maturo_slam')
    slam_params = os.path.join(pkg, 'config', 'slam_toolbox.yaml')

    laser_x = LaunchConfiguration('laser_x')
    laser_y = LaunchConfiguration('laser_y')
    laser_z = LaunchConfiguration('laser_z')
    laser_yaw = LaunchConfiguration('laser_yaw')
    png = LaunchConfiguration('png')
    rviz = LaunchConfiguration('rviz')

    args = [
        DeclareLaunchArgument('laser_x', default_value='0.0',
                              description='雷达相对 base_link 的 x 偏移(m)'),
        DeclareLaunchArgument('laser_y', default_value='0.0',
                              description='雷达相对 base_link 的 y 偏移(m)'),
        DeclareLaunchArgument('laser_z', default_value='0.12',
                              description='雷达相对 base_link 的高度(m)'),
        DeclareLaunchArgument('laser_yaw', default_value='0.0',
                              description='雷达安装偏航角(rad)'),
        DeclareLaunchArgument('png', default_value='/tmp/maturo_map.png',
                              description='实时地图 PNG 输出路径'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='是否额外开 RViz'),
    ]

    # 1. 雷达安装外参（固定不变 -> 静态 TF）
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='laser_static_tf',
        arguments=[
            '--x', laser_x, '--y', laser_y, '--z', laser_z,
            '--yaw', laser_yaw, '--pitch', '0', '--roll', '0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'laser_frame',
        ],
        output='screen',
    )

    # 2. 把 /odom 话题补成 TF
    odom_tf = Node(
        package='maturo_slam',
        executable='odom_tf_bridge',
        name='odom_tf_bridge',
        output='screen',
        parameters=[{
            'odom_topic': '/odom',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'publish_rate': 30.0,
        }],
    )

    # 3. slam_toolbox
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params],
    )

    # 4. 实时出图
    viewer = Node(
        package='maturo_slam',
        executable='live_map_view',
        name='live_map_view',
        output='screen',
        parameters=[{
            'map_topic': '/map',
            'out_png': png,
            'min_period': 2.0,
        }],
    )

    # 5. 可选 RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(rviz),
    )

    return LaunchDescription(
        args + [
            static_tf,
            odom_tf,
            # 等 TF 起来再让 slam 开始，避免开局刷一堆 TF 报错
            TimerAction(actions=[slam], period=3.0),
            TimerAction(actions=[viewer], period=4.0),
            TimerAction(actions=[rviz_node], period=6.0),
        ]
    )