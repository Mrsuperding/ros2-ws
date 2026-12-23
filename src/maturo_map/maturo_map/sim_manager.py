#!/usr/bin/env python3
"""仿真世界管理节点：把「地图 -> Gazebo 世界」「启动 / 停止仿真」做成 ROS 服务，供前端（rosbridge）调用。

以前仿真只能在 ROS 主机的命令行上分步操作（map_to_world 生成世界、sim.launch.py 启动）；
本节点把这两步封装成服务，前端"仿真世界"面板即可完成：选地图 -> 生成世界 -> 设起点 -> 启动 / 停止。
纯逻辑（栅格 -> 地图文件 + 世界文件）在 maturo_map.sim_build 中。

服务（用标准消息类型承载 JSON，避免引入自定义消息包）：
  /sim_manager/build_world  rcl_interfaces/srv/SetParameters
      parameters[0].name == 'request'，string_value 为 JSON 请求；响应 results[0].successful / reason(JSON)
  /sim_manager/start        rcl_interfaces/srv/SetParameters   同上
  /sim_manager/stop         std_msgs/srv/Trigger               message 为 JSON
  /sim_manager/status       std_msgs/srv/Trigger               message 为 JSON

build_world 请求 JSON：
  {"map": {"grid": {"width", "height", "resolution", "origin": [x, y], "data_b64": "<int8 的 base64>"}}
           或 {"pgm": "/path/room.pgm"} 或 {"topic": "/map"},
   "name": "web_sim", "wall_height": 1.0, "min_wall": 0.15}
start 请求 JSON：
  {"world": "...", "map_yaml": "...", "params_file": "...", "x": -2.0, "y": -1.5, "yaw": 0.0, "gui": false}
  world / map_yaml 省略时使用最近一次 build_world 的产物。

运行（ROS 主机）：
    ros2 run maturo_map sim_manager maps_dir:=~/maps params_file:=~/maps/nav2_params.yaml
"""

import json
import os
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.msg import Parameter, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters
from std_msgs.srv import Trigger
from nav_msgs.msg import OccupancyGrid

from maturo_map.sim_build import grid_from_json, grid_from_pgm, build_world

PARAM_STRING = 4


def _request_param(text):
    return Parameter(name='request', value=ParameterValue(type=PARAM_STRING, string_value=text))


def _result(ok, payload):
    """SetParameters 响应：JSON 放在 results[0].reason 里"""
    return SetParameters.Response(results=[SetParametersResult(successful=ok, reason=json.dumps(payload, ensure_ascii=False))])


def _trigger(payload):
    return Trigger.Response(success=bool(payload.get('ok', True)), message=json.dumps(payload, ensure_ascii=False))


class SimManager(Node):

    def __init__(self):
        super().__init__('sim_manager')
        home = os.path.expanduser('~')
        self.declare_parameter('maps_dir', os.path.join(home, 'maps'))
        self.declare_parameter('params_file', os.path.join(home, 'maps', 'nav2_params.yaml'))
        self.declare_parameter('default_wall_height', 1.0)
        self.declare_parameter('default_min_wall', 0.15)
        self.maps_dir = os.path.expanduser(self.get_parameter('maps_dir').value)
        self.params_file = os.path.expanduser(self.get_parameter('params_file').value)
        os.makedirs(self.maps_dir, exist_ok=True)

        self.proc = None
        self.last_build = {}
        self.launch_info = {}
        self.started_at = None
        self.last_exit_code = None
        self.log_path = os.path.join(self.maps_dir, 'sim_launch.log')

        self.create_service(SetParameters, '/sim_manager/build_world', self.cb_build)
        self.create_service(SetParameters, '/sim_manager/start', self.cb_start)
        self.create_service(Trigger, '/sim_manager/stop', self.cb_stop)
        self.create_service(Trigger, '/sim_manager/status', self.cb_status)
        self.get_logger().info('sim_manager 就绪：地图目录 %s，Nav2 参数 %s' % (self.maps_dir, self.params_file))

    # ---------- 工具 ----------

    def _request_json(self, req):
        try:
            return json.loads(req.parameters[0].value.string_value)
        except Exception as e:  # noqa: BLE001
            raise ValueError('请求格式错误（需要 parameters[0].value.string_value 为 JSON）: %s' % e)

    def _running(self):
        if self.proc is not None and self.proc.poll() is not None and self.last_exit_code is None:
            # 进程已自行退出：记下退出码，供状态查询与诊断使用
            self.last_exit_code = self.proc.returncode
        return self.proc is not None and self.proc.poll() is None

    def _log_tail(self, n=40):
        """仿真启动日志的最后 n 行（Gazebo / Nav2 的报错都在这里）"""
        try:
            with open(self.log_path, 'r', errors='replace') as f:
                return ''.join(f.readlines()[-n:])
        except Exception:  # noqa: BLE001
            return ''

    def _grid_from_topic(self, topic, timeout):
        box = {}

        def cb(msg):
            box['msg'] = msg

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        sub = self.create_subscription(OccupancyGrid, topic, cb, qos)
        t0 = time.time()
        while rclpy.ok() and 'msg' not in box and time.time() - t0 < timeout:
            time.sleep(0.05)
        self.destroy_subscription(sub)
        if 'msg' not in box:
            raise ValueError('等待话题 %s 上的 OccupancyGrid 超时（%.0f s）' % (topic, timeout))
        m = box['msg']
        data = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        return data >= 65, data < 0, m.info.resolution, [m.info.origin.position.x, m.info.origin.position.y], m.info.height

    # ---------- 服务 ----------

    def cb_build(self, req, res):
        try:
            r = self._request_json(req)
            map_req = r.get('map') or {}
            name = os.path.basename(str(r.get('name') or 'web_sim'))
            wall_h = float(r.get('wall_height', self.get_parameter('default_wall_height').value))
            min_wall = float(r.get('min_wall', self.get_parameter('default_min_wall').value))
            if 'grid' in map_req:
                occupied, unknown, res_, origin, _ = grid_from_json(map_req['grid'])
            elif 'pgm' in map_req:
                occupied, unknown, res_, origin, _ = grid_from_pgm(map_req['pgm'], map_req.get('yaml'))
            elif 'topic' in map_req:
                occupied, unknown, res_, origin, _ = self._grid_from_topic(map_req['topic'], float(map_req.get('timeout', 8.0)))
            else:
                raise ValueError('map 需要包含 grid / pgm / topic 之一')
            out = build_world(occupied, unknown, res_, origin, os.path.join(self.maps_dir, name), wall_h, min_wall)
            self.last_build = out
            self.get_logger().info('生成仿真世界：%s（%d 段墙，高 %.2f m），地图 %s'
                                   % (out['world'], out['walls'], wall_h, out['map_yaml']))
            return _result(True, out)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('build_world 失败：%s' % e)
            return _result(False, {'ok': False, 'error': str(e)})

    def cb_start(self, req, res):
        try:
            r = self._request_json(req)
            if self._running():
                return _result(False, {'ok': False, 'error': '仿真已在运行（pid %d），请先停止' % self.proc.pid})
            world = os.path.expanduser(r.get('world') or self.last_build.get('world') or '')
            map_yaml = os.path.expanduser(r.get('map_yaml') or self.last_build.get('map_yaml') or '')
            params_file = os.path.expanduser(r.get('params_file') or self.params_file)
            for label, p in (('world', world), ('map', map_yaml), ('params_file', params_file)):
                if not p or not os.path.exists(p):
                    return _result(False, {'ok': False, 'error': '%s 文件不存在：%s（路径是 ROS 主机上的路径）' % (label, p or '(空)')})
            x, y, yaw = float(r.get('x', -2.0)), float(r.get('y', -1.5)), float(r.get('yaw', 0.0))
            gui = 'true' if r.get('gui') else 'false'
            args = ['ros2', 'launch', 'maturo_map', 'sim.launch.py',
                    'map:=%s' % map_yaml, 'world:=%s' % world, 'params_file:=%s' % params_file,
                    'x:=%s' % x, 'y:=%s' % y, 'yaw:=%s' % yaw, 'gui:=%s' % gui]
            with open(self.log_path, 'a') as log:
                log.write('\n===== %s =====\n%s\n' % (time.strftime('%F %T'), ' '.join(args)))
            log = open(self.log_path, 'a')
            # 独立进程组：停止时可整组结束（gzserver + Nav2 各节点）
            self.proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.started_at = time.time()
            self.last_exit_code = None
            self.launch_info = {'world': world, 'map_yaml': map_yaml, 'params_file': params_file,
                                'x': x, 'y': y, 'yaw': yaw, 'gui': bool(r.get('gui'))}
            self.get_logger().info('启动仿真 pid %d：%s' % (self.proc.pid, ' '.join(args)))
            # 等待片刻确认进程没有立刻退出（缺依赖 / launch 报错时通常几秒内就结束）
            time.sleep(3.0)
            if self.proc.poll() is not None:
                code = self.proc.returncode
                tail = self._log_tail(40)
                self.last_exit_code = code
                self.proc = None
                self.started_at = None
                self.get_logger().error('仿真进程启动后立即退出（退出码 %s），日志见 %s' % (code, self.log_path))
                return _result(False, {'ok': False, 'exit_code': code, 'log_tail': tail, 'log': self.log_path,
                                       'error': '仿真进程启动后立即退出（退出码 %s），常见原因：Gazebo 或 Nav2 依赖未安装、'
                                                '参数文件有误、起点不在地图内。日志末尾见 log_tail' % code})
            return _result(True, {'ok': True, 'pid': self.proc.pid, 'log': self.log_path, **self.launch_info})
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('start 失败：%s' % e)
            return _result(False, {'ok': False, 'error': str(e)})

    def cb_stop(self, req, res):
        try:
            if not self._running():
                self.proc = None
                return _trigger({'ok': True, 'running': False, 'note': '仿真未在运行'})
            pid = self.proc.pid
            # 先 SIGINT（让 Nav2 lifecycle 与 gzserver 正常退出），超时再 SIGTERM
            os.killpg(pid, signal.SIGINT)
            t0 = time.time()
            while self.proc.poll() is None and time.time() - t0 < 8:
                time.sleep(0.2)
            if self.proc.poll() is None:
                os.killpg(pid, signal.SIGTERM)
                t0 = time.time()
                while self.proc.poll() is None and time.time() - t0 < 5:
                    time.sleep(0.2)
            self.proc = None
            self.started_at = None
            self.last_exit_code = None  # 手动停止不算异常退出
            self.get_logger().info('仿真已停止（pid %d）' % pid)
            return _trigger({'ok': True, 'running': False})
        except Exception as e:  # noqa: BLE001
            return _trigger({'ok': False, 'error': str(e)})

    def cb_status(self, req, res):
        running = self._running()
        info = {'ok': True, 'running': running, 'last_build': self.last_build, 'maps_dir': self.maps_dir,
                'exit_code': self.last_exit_code, 'log': self.log_path}
        if running:
            info.update({'pid': self.proc.pid, 'started_at': self.started_at,
                         'elapsed_s': round(time.time() - self.started_at, 1) if self.started_at else None,
                         **self.launch_info})
        else:
            # 未运行：附上日志末尾，便于网页直接看到上次启动失败的原因
            info['log_tail'] = self._log_tail(30)
        return _trigger(info)


def main(args=None):
    rclpy.init(args=args)
    node = SimManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._running():
            try:
                os.killpg(node.proc.pid, signal.SIGINT)
            except Exception:  # noqa: BLE001
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
