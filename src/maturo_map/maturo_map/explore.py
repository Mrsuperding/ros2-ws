#!/usr/bin/env python3
"""前沿自主探索：让小车自己把未知区域走完，不用人一直按遥控。

算法很朴素，够用就行：
  1. 在 /map 上找"前沿"——本身是空闲、但四邻有未知的栅格
  2. 把前沿按 0.5 米粗网格聚类，取离当前位置最近的簇中心当目标
  3. 朝目标走，前向 60 度扇形里最小距离小于阈值就停车左转找路
  4. 前沿清零就认为扫完了，停车退出

安全兜底：只在 /scan 有效时运动，超过 3 秒没有新地图或新雷达就自动停车。
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time


class Explore(Node):

    def __init__(self):
        super().__init__('explore')

        self.declare_parameter('max_linear', 0.18)
        self.declare_parameter('max_angular', 0.7)
        self.declare_parameter('obstacle_distance', 0.35)
        self.declare_parameter('frontier_cluster_m', 0.5)
        self.declare_parameter('frontier_min_cells', 4)

        self.max_v = float(self.get_parameter('max_linear').value)
        self.max_w = float(self.get_parameter('max_angular').value)
        self.obs_dist = float(self.get_parameter('obstacle_distance').value)
        self.cluster = float(self.get_parameter('frontier_cluster_m').value)
        self.min_cells = int(self.get_parameter('frontier_min_cells').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_msg = None
        self.map_time = 0.0
        self.scan = None
        self.scan_time = 0.0
        self.target = None
        self.finished = False

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE,
                              history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, scan_qos)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.1, self.control)
        self.create_timer(2.0, self.pick_target)
        self.get_logger().info('explore 启动: 前沿探索，最大线速度 %.2f m/s' % self.max_v)

    def on_map(self, msg):
        self.map_msg = msg
        self.map_time = time.time()

    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = time.time()

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return tr.x, tr.y, yaw

    def pick_target(self):
        if self.map_msg is None or time.time() - self.map_time > 3.0:
            return
        pose = self.robot_pose()
        if pose is None or self.finished:
            return

        info = self.map_msg.info
        w, h = info.width, info.height
        data = np.array(self.map_msg.data, dtype=np.int8).reshape(h, w)
        free = data == 0
        unknown = data < 0
        # 前沿 = 空闲格，且 4 邻里有未知
        neigh = np.zeros_like(unknown)
        neigh[1:, :] |= unknown[:-1, :]
        neigh[:-1, :] |= unknown[1:, :]
        neigh[:, 1:] |= unknown[:, :-1]
        neigh[:, :-1] |= unknown[:, 1:]
        frontier = free & neigh
        if not frontier.any():
            if not self.finished:
                self.get_logger().info('没有前沿了，探索结束，停车')
                self.finished = True
                self.pub.publish(Twist())
            self.target = None
            return

        ys, xs = np.nonzero(frontier)
        wx = info.origin.position.x + (xs + 0.5) * info.resolution
        wy = info.origin.position.y + (ys + 0.5) * info.resolution

        # 粗网格聚类
        keys = np.stack([np.round(wx / self.cluster).astype(np.int32),
                         np.round(wy / self.cluster).astype(np.int32)], axis=1)
        uniq, inverse, counts = np.unique(keys, axis=0, return_inverse=True,
                                          return_counts=True)
        keep = counts >= self.min_cells
        if not keep.any():
            self.target = None
            return
        cx = np.array([wx[inverse == i].mean() for i in np.nonzero(keep)[0]])
        cy = np.array([wy[inverse == i].mean() for i in np.nonzero(keep)[0]])

        d = np.hypot(cx - pose[0], cy - pose[1])
        far = np.where(d >= 0.35)[0]
        if len(far):
            i = int(far[np.argmin(d[far])])
        else:
            i = int(np.argmax(d))
        self.target = (float(cx[i]), float(cy[i]))
        self.get_logger().info('目标前沿 (%.2f, %.2f)  距离 %.2f m  剩余簇 %d'
                               % (self.target[0], self.target[1], d[i], len(cx)))

    def front_min_range(self):
        if self.scan is None:
            return None
        r = np.array(self.scan.ranges, dtype=np.float32)
        n = len(r)
        if n == 0:
            return None
        mid = n // 2
        span = max(1, n // 6)                # 中间 60 度
        sector = r[max(0, mid - span):min(n, mid + span)]
        sector = sector[np.isfinite(sector)]
        sector = sector[sector >= 0.15]   # 过滤车身/地面近距噪声
        if sector.size == 0:
            return None
        return float(sector.min())

    def control(self):
        cmd = Twist()
        if self.finished or self.target is None:
            self.pub.publish(cmd)
            return
        if time.time() - self.map_time > 3.0 or time.time() - self.scan_time > 3.0:
            self.get_logger().warning('地图或雷达超过 3 秒没更新，停车', once=False)
            self.pub.publish(cmd)
            return
        pose = self.robot_pose()
        if pose is None:
            self.pub.publish(cmd)
            return

        x, y, yaw = pose
        err = math.atan2(self.target[1] - y, self.target[0] - x) - yaw
        err = (err + math.pi) % (2 * math.pi) - math.pi
        cmd.angular.z = max(-self.max_w, min(self.max_w, 1.5 * err))

        front = self.front_min_range()
        blocked = front is not None and front < self.obs_dist
        dist = math.hypot(self.target[0] - x, self.target[1] - y)
        if blocked:
            cmd.linear.x = 0.0
            cmd.angular.z = self.max_w             # 原地转向找路
        elif abs(err) < 0.5 and dist > 0.25:
            cmd.linear.x = self.max_v * (1.0 - abs(err) / 0.9)
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = Explore()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()