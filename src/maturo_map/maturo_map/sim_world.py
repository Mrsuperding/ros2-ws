#!/usr/bin/env python3
"""离线自检用的模拟小车：在一个 6x5 米的房间里按环形路线走一圈，发布 /scan 和 /odom。

存在的意义：不接实体车、不依赖 agent 和网络，就能验证
"TF -> slam_toolbox -> /map -> PNG -> pgm 保存 -> 质量报告" 整条链路是通的。
自检出来的地图长什么样，实车扫出来就该长什么样。

场景: 6x5 m 房间 + 三件家具，激光 360 线、量程 0.15~6.0 m。
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Quaternion


class SimWorld(Node):

    def __init__(self):
        super().__init__('sim_world')

        self.declare_parameter('rate', 30.0)         # 发布频率
        self.declare_parameter('dt_scale', 1.5)      # 每帧推进的仿真时间倍率
        self.declare_parameter('max_linear', 0.5)
        self.declare_parameter('max_angular', 0.8)
        self.declare_parameter('range_max', 6.0)
        self.declare_parameter('noise', 0.005)

        self.rate = float(self.get_parameter('rate').value)
        self.dt = self.get_parameter('dt_scale').value / self.rate
        self.max_v = float(self.get_parameter('max_linear').value)
        self.max_w = float(self.get_parameter('max_angular').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.noise = float(self.get_parameter('noise').value)

        self.room = (3.0, 2.5)                       # 半宽、半高
        self.boxes = [(-1.2, 0.6, 0.8, 0.8), (1.4, -0.6, 0.6, 1.2), (0.2, 1.6, 0.3, 0.3)]

        # 世界占据栅格（0.02m），射线步进查表
        self.cell = 0.02
        self.ox, self.oy = -3.4, -2.9
        self.gw = int(6.8 / self.cell)
        self.gh = int(5.8 / self.cell)
        self.grid = np.zeros((self.gh, self.gw), dtype=np.uint8)
        self.build_grid()

        self.n_rays = 360
        self.angles = np.linspace(-math.pi, math.pi, self.n_rays, endpoint=False)
        self.ts = np.arange(0.12, self.range_max, 0.02)

        self.waypoints = [(2.2, -1.9), (2.2, 1.9), (-2.2, 1.9), (-2.2, -1.9), (2.2, -1.9)]
        self.wp_idx = 0
        self.x, self.y, self.th = -2.2, -1.9, 0.0
        self.done = False
        self.step_count = 0

        odom_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        scan_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom_pub = self.create_publisher(Odometry, '/odom', odom_qos)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', scan_qos)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            '模拟小车启动: 房间 %.1fx%.1f m，路线 %d 个航点，%d 线激光'
            % (self.room[0] * 2, self.room[1] * 2, len(self.waypoints), self.n_rays))

    def build_grid(self):
        hx, hy = self.room
        xs = self.ox + (np.arange(self.gw) + 0.5) * self.cell
        ys = self.oy + (np.arange(self.gh) + 0.5) * self.cell
        X, Y = np.meshgrid(xs, ys)
        wall = (np.abs(X) > hx) | (np.abs(Y) > hy)
        self.grid[wall] = 1
        for cx, cy, sx, sy in self.boxes:
            inside = (np.abs(X - cx) <= sx / 2) & (np.abs(Y - cy) <= sy / 2)
            self.grid[inside] = 1

    def raycast(self):
        # 关键：扫描角是相对车体的，必须叠加当前朝向，否则车一转图就跟着转
        world_angles = self.angles + self.th
        cx, cy = np.cos(world_angles), np.sin(world_angles)
        ranges = np.full(self.n_rays, self.range_max, dtype=np.float64)
        chunk = 90                                    # 分块，控制内存
        for s in range(0, self.n_rays, chunk):
            a = slice(s, min(s + chunk, self.n_rays))
            px = self.x + np.outer(self.ts, cx[a])     # (N, M)
            py = self.y + np.outer(self.ts, cy[a])
            ix = ((px - self.ox) / self.cell).astype(np.int32)
            iy = ((py - self.oy) / self.cell).astype(np.int32)
            ok = (ix >= 0) & (ix < self.gw) & (iy >= 0) & (iy < self.gh)
            hit = np.zeros_like(ok)
            hit[ok] = self.grid[iy[ok], ix[ok]] > 0
            any_hit = hit.any(axis=0)
            first = hit.argmax(axis=0)
            ranges[a][any_hit] = self.ts[first[any_hit]]
        if self.noise > 0:
            ranges += np.random.normal(0.0, self.noise, self.n_rays)
        return np.clip(ranges, 0.12, self.range_max)

    def step_motion(self):
        if self.done:
            return 0.0, 0.0
        tx, ty = self.waypoints[self.wp_idx]
        dx, dy = tx - self.x, ty - self.y
        dist = math.hypot(dx, dy)
        if dist < 0.15:
            self.wp_idx += 1
            if self.wp_idx >= len(self.waypoints):
                self.done = True
                self.get_logger().info('路线走完，原地保持发布')
            return 0.0, 0.0
        err = math.atan2(dy, dx) - self.th
        err = (err + math.pi) % (2 * math.pi) - math.pi
        w = max(-self.max_w, min(self.max_w, 1.2 * err))
        if abs(err) > 0.6:
            v = 0.0
        else:
            v = min(self.max_v, 0.8 * dist) * max(0.0, 1.0 - abs(err) / 0.6)
        return v, w

    def tick(self):
        v, w = self.step_motion()
        self.th = (self.th + w * self.dt + math.pi) % (2 * math.pi) - math.pi
        self.x += v * math.cos(self.th) * self.dt
        self.y += v * math.sin(self.th) * self.dt
        self.step_count += 1

        stamp = self.get_clock().now().to_msg()

        # 先发里程计再发雷达：TF 必须先于同时间戳的扫描到达，否则 slam 只能用上一帧位姿
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        half = self.th / 2.0
        odom.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'laser_frame'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / self.n_rays
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / self.rate
        scan.range_min = 0.12
        scan.range_max = self.range_max
        scan.ranges = self.raycast().astype(np.float32).tolist()
        self.scan_pub.publish(scan)

        if self.step_count % 60 == 0:
            self.get_logger().info(
                't=%.1fs  pos=(%.2f, %.2f)  yaw=%.2f  v=%.2f  航点 %d/%d'
                % (self.step_count / self.rate, self.x, self.y, self.th, v,
                   min(self.wp_idx + 1, len(self.waypoints)), len(self.waypoints)))


def main(args=None):
    rclpy.init(args=args)
    node = SimWorld()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()