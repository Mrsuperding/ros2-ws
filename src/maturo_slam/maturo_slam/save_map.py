#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""调用 slam_toolbox 的 save_map 服务，把地图存成 .pgm + .yaml（Nav2 能直接加载）。

用法：
    ros2 run maturo_slam save_map /home/dev/maps/my_map
"""

import os
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from slam_toolbox.srv import SaveMap


class SaveMapClient(Node):
    def __init__(self):
        super().__init__('save_map_client')
        self.cli = self.create_client(SaveMap, '/slam_toolbox/save_map')
        self.get_logger().info('等待 /slam_toolbox/save_map 服务...')
        if not self.cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('10 秒内没找到 save_map 服务，slam_toolbox 起来了吗？')
            raise SystemExit(1)

    def save(self, path: str):
        req = SaveMap.Request()
        req.name = String(data=path)
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30.0)
        return future.result()


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    path = argv[0] if argv else '/tmp/maturo_map'

    # 1) 目录必须存在，slam_toolbox 不会替你建目录，这是最常见的“保存失败”
    parent = os.path.dirname(os.path.abspath(path))
    if parent and not os.path.isdir(parent):
        os.makedirs(parent, exist_ok=True)
        print(f'目录不存在，已自动创建: {parent}')

    rclpy.init()
    node = SaveMapClient()
    res = node.save(path)

    # 2) slam_toolbox 部分版本的 result 字段恒为 False，但文件其实写出来了，
    #    所以真正的判据是「pgm 是否存在且非空」
    pgm = path + '.pgm'
    yaml = path + '.yaml'
    file_ok = os.path.isfile(pgm) and os.path.getsize(pgm) > 0
    srv_ok = bool(res is not None and res.result)

    if file_ok or srv_ok:
        node.get_logger().info(f'已保存: {pgm} ({os.path.getsize(pgm)} 字节)')
        node.get_logger().info(f'         {yaml}')
        node.get_logger().info(f'         (服务返回 result={srv_ok})')
        code = 0
    else:
        node.get_logger().error(f'保存失败: {pgm} 没有生成')
        code = 1

    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()