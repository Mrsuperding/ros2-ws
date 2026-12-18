#!/usr/bin/env python3
"""雷达扫描清洗节点：/scan -> /scan_clean。

小车固件把打不到的回波填成 0.00（实测占比约 37%），另有少量点低于最小量程。
这些点若直接进 slam_toolbox，会在原点周围堆出伪占用栅格，地图糊成团。

本节点订阅原始 /scan，把无效/过近点统一置为 inf（下游 SLAM 一律忽略），
再以 /scan_clean 发出。保持数组长度与角度序列不变，下游索引不会错位。
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('out_topic', '/scan_clean')
        self.declare_parameter('min_range', 0.12)

        self.min_range = float(self.get_parameter('min_range').value)
        in_topic = self.get_parameter('scan_topic').value
        out_topic = self.get_parameter('out_topic').value

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, in_topic, self.cb, qos)
        self.pub = self.create_publisher(LaserScan, out_topic, qos)

        self.frame_count = 0
        self.dropped = 0
        self.get_logger().info(
            'scan_filter 启动: %s -> %s，min_range=%.2fm' % (in_topic, out_topic, self.min_range))

    def cb(self, msg: LaserScan):
        clean = []
        for v in msg.ranges:
            if (not math.isfinite(v)) or v <= 0.0 or v < self.min_range:
                clean.append(float('inf'))
                self.dropped += 1
            else:
                clean.append(v)
        msg.ranges = clean
        self.pub.publish(msg)

        self.frame_count += 1
        if self.frame_count % 200 == 0:
            total = self.frame_count * len(clean)
            self.get_logger().info(
                '已清洗 %d 帧，累计置 inf %d 点（占 %.1f%%）'
                % (self.frame_count, self.dropped,
                   100.0 * self.dropped / total if total else 0.0))


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
