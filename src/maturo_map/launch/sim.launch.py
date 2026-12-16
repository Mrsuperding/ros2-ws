"""仿真世界到点导航：用 map_to_world 生成的世界 + 仿真小车跑同一套 Nav2 链路。

与实车 nav.launch.py 的区别只有数据源：
  - 实车: micro-ROS agent -> tf_bridge 补 TF -> /scan /odom
  - 仿真: gzserver + diff_drive/ray 插件直接发 /scan /odom + TF（不需要 tf_bridge）

地图和 nav2_params 是同一份——这正是"物理世界 <-> 仿真世界切换"的意义：
先在仿真里用真实地图预演导航，验证通过再上实车。

前置:
    ros2 run maturo_map map_to_world ~/maps/room.pgm   # 生成 room.world

用法:
    ros2 launch maturo_map sim.launch.py \
        map:=/home/dev/maps/room.yaml \
        world:=/home/dev/maps/room.world \
        params_file:=/home/dev/maps/nav2_params.yaml

    # 无外网时 Gazebo 会报 fuel.ignitionrobotics.org 解析失败，可忽略
    # （ground_plane/sun 是本地模型，不依赖在线模型库）
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('maturo_map')

    map_yaml = LaunchConfiguration('map')
    world = LaunchConfiguration('world')
    params_file = LaunchConfiguration('params_file')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')
    use_sim_time = LaunchConfiguration('use_sim_time')

    localization_nodes = ['map_server', 'amcl']
    navigation_nodes = [
        'planner_server', 'controller_server',
        'behavior_server', 'bt_navigator',
        'smoother_server', 'velocity_smoother',
    ]

    # 仿真时间统一注入：混用会导致 TF 时间戳错乱、AMCL 收敛失败
    sim_params = {'use_sim_time': use_sim_time}

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='/home/dev/maps/room.yaml',
            description='地图 yaml 路径（与实车同一份）'),
        DeclareLaunchArgument(
            'world', default_value='/home/dev/maps/room.world',
            description='Gazebo 世界（map_to_world 生成）'),
        DeclareLaunchArgument(
            'params_file', default_value='/home/dev/maps/nav2_params.yaml',
            description='Nav2 参数文件（与实车同一份）'),
        DeclareLaunchArgument(
            'x', default_value='-2.0',
            description='小车初始位姿 x（须在地图 free 区域内）'),
        DeclareLaunchArgument(
            'y', default_value='-1.5',
            description='小车初始位姿 y'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0',
            description='小车初始朝向'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='仿真模式必须为 true'),
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='是否启动 gzclient（headless/远程场景保持 false）'),

        # ---------- 仿真层：gzserver + 机器人 ----------
        Node(
            package='gazebo_ros', executable='gzserver',
            name='gzserver', output='screen',
            arguments=['-s', 'libgazebo_ros_init.so',
                       '-s', 'libgazebo_ros_factory.so',
                       world]),
        Node(
            package='gazebo_ros', executable='gzclient',
            name='gzclient', output='screen',
            condition=IfCondition(LaunchConfiguration('gui'))),

        Node(
            package='gazebo_ros', executable='spawn_entity.py',
            name='spawn_maturo', output='screen',
            arguments=[
                '-entity', 'maturo_sim',
                '-topic', 'robot_description',
                '-x', x, '-y', y, '-z', '0.05', '-Y', yaw]),

        # 机器人状态发布：URDF -> TF (base_footprint -> base_link -> laser_frame)
        # odom->base_footprint 由 diff_drive 插件发布
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[sim_params],
            arguments=[os.path.join(pkg_share, 'urdf', 'maturo_sim.urdf.xacro')]),

        # ---------- 定位层（与实车同一份地图 + 参数） ----------
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen',
            parameters=[params_file, sim_params, {'yaml_filename': map_yaml}]),
        Node(
            package='nav2_amcl', executable='amcl', name='amcl',
            output='screen', parameters=[params_file, sim_params]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{'autostart': True, 'node_names': localization_nodes,
                        'use_sim_time': use_sim_time}]),

        # ---------- 导航层（与实车完全一致） ----------
        Node(
            package='nav2_planner', executable='planner_server', name='planner_server',
            output='screen', parameters=[params_file, sim_params]),
        Node(
            package='nav2_controller', executable='controller_server', name='controller_server',
            output='screen', parameters=[params_file, sim_params]),
        Node(
            package='nav2_behaviors', executable='behavior_server', name='behavior_server',
            output='screen', parameters=[params_file, sim_params]),
        Node(
            package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
            output='screen', parameters=[params_file, sim_params]),
        Node(
            package='nav2_smoother', executable='smoother_server', name='smoother_server',
            output='screen', parameters=[params_file, sim_params]),
        Node(
            package='nav2_velocity_smoother', executable='velocity_smoother',
            name='velocity_smoother', output='screen', parameters=[params_file, sim_params]),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{'autostart': True, 'node_names': navigation_nodes,
                         'use_sim_time': use_sim_time}]),
    ])
