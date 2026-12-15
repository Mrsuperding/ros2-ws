#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 /odom 话题桥接成 TF：odom -> base_link

Maturo 小车只发 /odom 话题，完全不发 /tf。
slam_toolbox / Nav2 / RViz 全部依赖 TF 树，没有这条 TF 就什么都做不了。

本节点订阅 /odom，用里面的 pose 发 TransformStamped，
同时用定时器按固定频率重复广播（slam_toolbox 有时序要求，频率要够）。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomTfBridge(Node):
    def __init__(self):
        super().__init__('odom_tf_bridge')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_rate', 30.0)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        rate = self.get_parameter('publish_rate').value

        self.last_pose = None
        self.msg_count = 0

        # 小车端 /odom 是 BEST_EFFORT，这里必须匹配，否则静默收不到
        self.sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_cb, qos_profile_sensor_data)

        self.br = TransformBroadcaster(self)
        self.timer = self.create_timer(1.0 / rate, self.broadcast)

        self.get_logger().info(
            f'odom_tf_bridge 启动: {self.odom_topic} -> TF {self.odom_frame}->{self.base_frame} '
            f'@ {rate:.0f}Hz')

    def odom_cb(self, msg: Odometry):
        self.last_pose = msg.pose.pose
        self.msg_count += 1
        if self.msg_count == 1:
            self.get_logger().info('收到第一帧 /odom，开始发布 TF')

    def broadcast(self):
        if self.last_pose is None:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.last_pose.position.x
        t.transform.translation.y = self.last_pose.position.y
        t.transform.translation.z = self.last_pose.position.z
        t.transform.rotation = self.last_pose.orientation
        self.br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()