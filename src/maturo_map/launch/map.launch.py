"""实车建图：TF 桥接 + slam_toolbox + 实时预览 (+ 可选自主探索)。

    ros2 launch maturo_map map.launch.py
    ros2 launch maturo_map map.launch.py laser_z:=0.10 png:=$HOME/maps/live_map.png
    ros2 launch maturo_map map.launch.py explore:=true
"""

from launch import LaunchDescription

from maturo_map.launch_helpers import common_nodes


def generate_launch_description():
    ld = LaunchDescription()
    common_nodes(ld, [])
    return ld