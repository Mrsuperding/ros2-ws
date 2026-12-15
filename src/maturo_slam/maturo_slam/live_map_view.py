#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""订阅 /map（OccupancyGrid），实时渲染成 PNG 图片落盘。

为什么不用 RViz：
  WSLg 里 RViz 能跑但吃内存、窗口容易被挡；这个节点无界面，
  把地图直接写成 PNG，图片查看器一开就能看到最新一帧，路径固定，
  看图软件每次覆盖刷新即可。

颜色约定（和 RViz map 显示一致）：
  空闲  -> 白
  占据  -> 黑
  未知  -> 灰
"""

import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from nav_msgs.msg import OccupancyGrid

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


class LiveMapView(Node):
    def __init__(self):
        super().__init__('live_map_view')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('out_png', '/tmp/maturo_map.png')
        self.declare_parameter('min_period', 2.0)   # 最短出图间隔，防 CPU 打满
        self.declare_parameter('dpi', 130)

        self.map_topic = self.get_parameter('map_topic').value
        self.out_png = self.get_parameter('out_png').value
        self.min_period = self.get_parameter('min_period').value
        self.dpi = self.get_parameter('dpi').value

        # /map 是 latched（TRANSIENT_LOCAL），晚了也能拿到最后一帧
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.last_render = 0.0
        self.msg_count = 0
        self.sub = self.create_subscription(
            OccupancyGrid, self.map_topic, self.map_cb, qos)

        self.get_logger().info(
            f'live_map_view 启动: {self.map_topic} -> {self.out_png}')

    def map_cb(self, msg: OccupancyGrid):
        self.msg_count += 1
        now = time.time()
        if now - self.last_render < self.min_period:
            return
        self.last_render = now
        try:
            self.render(msg)
        except Exception as e:                        # noqa: BLE001
            self.get_logger().error(f'渲染失败: {e}')

    def render(self, msg: OccupancyGrid):
        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        data = np.array(msg.data, dtype=np.int16).reshape((h, w))

        img = np.zeros((h, w, 3), dtype=np.uint8)
        img[:, :] = (128, 128, 128)          # 未知 = 灰
        img[data == 0] = (255, 255, 255)     # 空闲 = 白
        img[data >= 50] = (20, 20, 20)       # 占据 = 黑

        occupied = int(np.count_nonzero(data >= 50))
        known = int(np.count_nonzero(data >= 0))
        ratio = 100.0 * known / max(1, w * h)

        fig, ax = plt.subplots(figsize=(8, 8), dpi=self.dpi)
        ax.imshow(img, origin='lower',
                  extent=[ox, ox + w * res, oy, oy + h * res])
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
        ax.set_aspect('equal')
        ax.grid(color='#dddddd', lw=0.4, alpha=0.6)
        ax.set_title(
            f'maturo map  {w}x{h} @ {res:.3f} m/px\n'
            f'known {known} ({ratio:.1f}%)  occupied {occupied}  '
            f'update #{self.msg_count}', fontsize=10)

        tmp = self.out_png + '.tmp.png'
        fig.tight_layout()
        fig.savefig(tmp, facecolor='white')
        plt.close(fig)
        os.replace(tmp, self.out_png)        # 原子替换，看图软件不会读到半个文件

        self.get_logger().info(
            f'地图已更新 #{self.msg_count}: {w}x{h}, '
            f'已知 {ratio:.1f}%, 占据像素 {occupied}')


def main(args=None):
    rclpy.init(args=args)
    node = LiveMapView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()