#!/usr/bin/env python3
"""把 /map 直接写成标准 map_server 格式（pgm + yaml）。

不依赖 slam_toolbox 的 save_map 服务——那个服务的命名规则各版本不一致，
经常出现 "<name>.pgm.pgm" 或者写进 install 目录的问题。这里直接从 /map 话题
取最新一帧自己落盘，路径写哪儿就是哪儿，Nav2 能直接加载。

用法:
    ros2 run maturo_map save_map ~/maps/room
    ros2 run maturo_map save_map ~/maps/room --wait 30
"""

import os
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid


def write_pgm(path, grid_hw):
    """grid_hw 已经是图像行序（第 0 行在顶部）。"""
    h, w = grid_hw.shape
    with open(path, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h))
        f.write(grid_hw.astype(np.uint8).tobytes())


def main(args=None):
    argv = sys.argv[1:]
    if not argv or argv[0].startswith('-'):
        print('用法: ros2 run maturo_map save_map <输出路径(不含扩展名)> [--wait 秒]')
        return 1
    base = os.path.expanduser(argv[0])
    wait = 20.0
    if '--wait' in argv:
        try:
            wait = float(argv[argv.index('--wait') + 1])
        except (IndexError, ValueError):
            pass

    rclpy.init()
    node = Node('save_map')
    holder = {}

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, '/map', lambda m: holder.setdefault('m', m), qos)

    t0 = time.time()
    while 'm' not in holder and time.time() - t0 < wait:
        rclpy.spin_once(node, timeout_sec=0.2)
    if 'm' not in holder:
        print('没有收到 /map，检查 slam_toolbox 是否在跑：ros2 topic list | grep /map')
        node.destroy_node()
        rclpy.try_shutdown()
        return 2

    msg = holder['m']
    w, h = msg.info.width, msg.info.height
    data = np.array(msg.data, dtype=np.int8).reshape(h, w)
    img = np.full((h, w), 205, dtype=np.uint8)
    img[data == 0] = 254
    img[data >= 65] = 0
    img = img[::-1, :]

    os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
    pgm = base + '.pgm'
    yml = base + '.yaml'
    write_pgm(pgm, img)

    with open(yml, 'w') as f:
        f.write('image: %s\n' % os.path.basename(pgm))
        f.write('resolution: %.6f\n' % msg.info.resolution)
        f.write('origin: [%.6f, %.6f, 0.0]\n'
                % (msg.info.origin.position.x, msg.info.origin.position.y))
        f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')

    known = int(np.count_nonzero(data >= 0))
    occupied = int(np.count_nonzero(data >= 65))
    print('已保存:')
    print('  %s  (%.1f KB)' % (pgm, os.path.getsize(pgm) / 1024.0))
    print('  %s' % yml)
    print('  尺寸 %dx%d  %.2f x %.2f 米  分辨率 %.3f m/px'
          % (w, h, w * msg.info.resolution, h * msg.info.resolution, msg.info.resolution))
    print('  已知 %d px (%.1f%%)  占用 %d px'
          % (known, 100.0 * known / (w * h), occupied))

    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())