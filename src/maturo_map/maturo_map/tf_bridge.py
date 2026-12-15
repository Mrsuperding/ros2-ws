#!/usr/bin/env python3
"""把 /odom 转成 TF，并补齐 base_link -> 雷达坐标系。

小车只发 /odom 话题（nav_msgs/Odometry），不发任何 TF；
slam_toolbox 需要完整的 odom -> base_link 链，所以这里做桥接。

TF 用 /odom 自带的 header.stamp 打时间戳，保证和 /scan 的时间轴一致——
这是之前地图发散的隐藏原因之一：用本机时间打戳会和车的时间对不上。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


class TfBridge(Node):

    def __init__(self):
        super().__init__('tf_bridge')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('laser_frame', '')      # 留空 = 从 /scan 自动识别
        self.declare_parameter('laser_x', 0.0)
        self.declare_parameter('laser_y', 0.0)
        self.declare_parameter('laser_z', 0.12)
        self.declare_parameter('publish_laser_tf', True)
        self.declare_parameter('tf_rate', 50.0)        # 用最新位姿补发 TF 的频率

        p = self.get_parameter
        self.odom_frame = p('odom_frame').value
        self.base_frame = p('base_frame').value
        self.laser_frame = p('laser_frame').value
        self.laser_xyz = (p('laser_x').value, p('laser_y').value, p('laser_z').value)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.laser_tf_sent = False
        self.odom_count = 0
        self.last_stamp = None
        self.last_pose = None
        self.clock_warned = False

        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST)

        self.create_subscription(Odometry, p('odom_topic').value, self.on_odom, qos)
        self.create_subscription(LaserScan, p('scan_topic').value, self.on_scan, sensor_qos)

        # 2 秒内没看到 /scan 就按参数里的默认名字把静态 TF 发出去
        self.create_timer(2.0, self.send_laser_tf_if_needed)

        self.create_timer(1.0 / max(1.0, float(p('tf_rate').value)), self.repeat_last_tf)

        self.create_timer(5.0, self.report)
        self.get_logger().info(
            'tf_bridge 启动: %s -> %s（跟 /odom 同时间戳）' % (self.odom_frame, self.base_frame))

    # ---------- /odom -> TF ----------
    def on_odom(self, msg: Odometry):
        self.odom_count += 1
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()
            if not self.clock_warned:
                self.get_logger().warning('/odom 的时间戳为 0，已回退到本机时间')
                self.clock_warned = True
        self.last_stamp = stamp

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)
        self.last_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                          msg.pose.pose.orientation)

    # ---------- 高频补发，让 TF 缓冲区始终包住扫描时间戳 ----------
    def repeat_last_tf(self):
        if self.last_pose is None:
            return
        x, y, q = self.last_pose
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

    # ---------- base_link -> laser ----------
    def on_scan(self, msg: LaserScan):
        if self.laser_tf_sent:
            return
        frame = self.laser_frame or msg.header.frame_id
        if not frame:
            return
        if self.laser_frame and msg.header.frame_id and msg.header.frame_id != self.laser_frame:
            self.get_logger().warning(
                '/scan 的 frame_id 是 "%s"，和参数 laser_frame="%s" 不一致，以 /scan 为准'
                % (msg.header.frame_id, self.laser_frame))
            frame = msg.header.frame_id
        self.publish_laser_tf(frame)

    def send_laser_tf_if_needed(self):
        if not self.laser_tf_sent:
            self.publish_laser_tf(self.laser_frame or 'laser_frame')

    def publish_laser_tf(self, frame):
        if not self.get_parameter('publish_laser_tf').value:
            self.laser_tf_sent = True
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.base_frame
        t.child_frame_id = frame
        t.transform.translation.x = self.laser_xyz[0]
        t.transform.translation.y = self.laser_xyz[1]
        t.transform.translation.z = self.laser_xyz[2]
        t.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(t)
        self.laser_tf_sent = True
        self.get_logger().info(
            '静态 TF 已发布: %s -> %s  z=%.3fm' % (self.base_frame, frame, self.laser_xyz[2]))

    def report(self):
        if self.odom_count == 0:
            self.get_logger().error('/odom 一条都没收到，检查 agent 是否在跑、ROS_DOMAIN_ID 是否一致')
        self.odom_count = 0


def main(args=None):
    rclpy.init(args=args)
    node = TfBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()