"""网页可视化台（web/）的 ROS 侧入口：一条命令启动 rosbridge + rosapi + sim_manager。

以后 ROS 主机上只需要这一条命令，其余操作（配置链接、地图建模、设起点、启动 / 停止仿真）
全部在网页"仿真世界"面板里完成：
    ros2 launch maturo_map web.launch.py
    ros2 launch maturo_map web.launch.py port:=9090 maps_dir:=~/maps params_file:=~/maps/nav2_params.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    maps_dir = LaunchConfiguration('maps_dir')
    params_file = LaunchConfiguration('params_file')

    rosbridge_launch = os.path.join(
        get_package_share_directory('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='9090', description='rosbridge WebSocket 端口'),
        DeclareLaunchArgument('maps_dir', default_value='~/maps', description='地图与仿真世界文件的输出目录'),
        DeclareLaunchArgument('params_file', default_value='~/maps/nav2_params.yaml',
                              description='启动仿真时使用的 Nav2 参数文件'),
        # rosbridge_websocket + rosapi（话题列表、参数读取需要 rosapi）
        IncludeLaunchDescription(AnyLaunchDescriptionSource(rosbridge_launch), launch_arguments={'port': port}.items()),
        # 仿真世界管理服务：build_world / start / stop / status
        Node(
            package='maturo_map', executable='sim_manager', name='sim_manager', output='screen',
            parameters=[{'maps_dir': maps_dir, 'params_file': params_file}]),
    ])
