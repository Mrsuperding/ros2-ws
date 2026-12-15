#!/usr/bin/env python3
"""把 /map 实时渲染成 PNG，不用 RViz 也能盯着地图长大。

每收到一帧 /map（slam_toolbox 默认 1 秒更新一次）就重绘，用 os.replace 原子替换，
所以外部看图软件（VS Code 预览、eog、feh）不会读到半张图。

同时输出同名的 .json，记录尺寸、分辨率、已知/占用像素比例，便于脚本判断"扫够了没有"。
"""

import json
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from PIL import Image, ImageDraw


class LiveMap(Node):

    def __init__(self):
        super().__init__('live_map')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('png', os.path.expanduser('~/maps/live_map.png'))
        self.declare_parameter('scale', 2)          # 每个栅格放大几倍
        self.declare_parameter('min_interval', 1.0)  # 最小重绘间隔（秒）

        self.png_path = os.path.expanduser(self.get_parameter('png').value)
        self.scale = max(1, int(self.get_parameter('scale').value))
        self.min_interval = float(self.get_parameter('min_interval').value)
        self.last_write = 0.0
        self.frame_count = 0

        os.makedirs(os.path.dirname(self.png_path) or '.', exist_ok=True)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, self.get_parameter('map_topic').value,
                                 self.on_map, qos)
        self.get_logger().info('live_map 启动: /map -> %s' % self.png_path)

    def on_map(self, msg: OccupancyGrid):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_write < self.min_interval:
            return
        self.last_write = now
        self.frame_count += 1

        w, h = msg.info.width, msg.info.height
        if w == 0 or h == 0:
            return

        data = np.array(msg.data, dtype=np.int8).reshape(h, w)
        img = np.full((h, w), 205, dtype=np.uint8)      # 未知 = 灰
        img[data == 0] = 254                            # 空闲 = 白
        img[data >= 65] = 0                             # 占用 = 黑
        img = img[::-1, :]                              # 栅格第 0 行在底部，图像第 0 行在顶部

        known = float(np.count_nonzero(data >= 0))
        occupied = float(np.count_nonzero(data >= 65))
        total = float(w * h)
        res = msg.info.resolution

        pic = Image.fromarray(img, mode='L')
        if self.scale > 1:
            pic = pic.resize((w * self.scale, h * self.scale), Image.NEAREST)

        bar_h = 26
        canvas = Image.new('L', (pic.width, pic.height + bar_h), 30)
        canvas.paste(pic, (0, 0))
        draw = ImageDraw.Draw(canvas)
        draw.rectangle([0, 0, canvas.width - 1, canvas.height - 1], outline=80)
        text = '%dx%d px  %.2fm x %.2fm  known %.1f%%  occupied %.2f%%'
        draw.text((6, pic.height + 6), text % (
            w, h, w * res, h * res,
            100.0 * known / total, 100.0 * (occupied / known if known else 0)), fill=230)

        tmp = self.png_path + '.tmp'
        canvas.save(tmp, format='PNG')
        os.replace(tmp, self.png_path)

        meta = {
            'width': w, 'height': h, 'resolution': res,
            'origin': [msg.info.origin.position.x, msg.info.origin.position.y],
            'size_m': [w * res, h * res],
            'known_ratio': known / total,
            'occupied_ratio_in_known': occupied / known if known else 0.0,
            'stamp': msg.header.stamp.sec,
        }
        with open(os.path.splitext(self.png_path)[0] + '.json', 'w') as f:
            json.dump(meta, f, indent=2)

        if self.frame_count % 5 == 1:
            self.get_logger().info(
                '地图 %dx%d  %.1fx%.1f m  已知 %.1f%%  占用 %.2f%%'
                % (w, h, w * res, h * res, 100 * known / total,
                   100 * occupied / known if known else 0))


def main(args=None):
    rclpy.init(args=args)
    node = LiveMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()