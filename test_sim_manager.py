# Local test for sim_manager.py without ROS: stub rclpy / message modules and drive the
# service callbacks directly (build_world, start, status, stop), including the
# "simulation exits immediately" path that reports the log tail to the web UI.
#
#   python test_sim_manager.py

import base64
import json
import os
import sys
import tempfile
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, 'src', 'maturo_map')   # maturo_map package lives in src/maturo_map/maturo_map
sys.path.insert(0, PKG)


def make_request(payload):
    """rcl_interfaces SetParameters.Request 的最小替身：parameters[0].value.string_value 为 JSON"""
    value = types.SimpleNamespace(string_value=json.dumps(payload))
    param = types.SimpleNamespace(name='request', value=value)
    return types.SimpleNamespace(parameters=[param])


def install_stubs():
    log = []

    class Logger:
        def info(self, *a):
            log.append(('info', a))

        def error(self, *a):
            log.append(('error', a))

    class Node:
        def __init__(self, name):
            self.name = name
            self.params = {}
            self.services = {}
            self.logger = Logger()

        def declare_parameter(self, name, value):
            self.params[name] = value

        def get_parameter(self, name):
            return types.SimpleNamespace(value=self.params[name])

        def create_service(self, svc_type, name, cb):
            self.services[name] = cb

        def create_subscription(self, *a):
            return object()

        def destroy_subscription(self, sub):
            pass

        def get_logger(self):
            return self.logger

    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda args=None: None
    rclpy.spin = lambda node: None
    rclpy.ok = lambda: True
    rclpy.try_shutdown = lambda: None
    rclpy.node = types.ModuleType('rclpy.node')
    rclpy.node.Node = Node
    rclpy.qos = types.ModuleType('rclpy.qos')
    for cls in ('QoSProfile', 'DurabilityPolicy', 'ReliabilityPolicy'):
        setattr(rclpy.qos, cls, type(cls, (), {'TRANSIENT_LOCAL': 1, 'RELIABLE': 1}))
    sys.modules['rclpy'] = rclpy
    sys.modules['rclpy.node'] = rclpy.node
    sys.modules['rclpy.qos'] = rclpy.qos

    msg = types.ModuleType('rcl_interfaces.msg')
    msg.Parameter = lambda **kw: types.SimpleNamespace(**kw)
    msg.ParameterValue = lambda **kw: types.SimpleNamespace(**kw)
    msg.SetParametersResult = lambda **kw: types.SimpleNamespace(**kw)
    sys.modules['rcl_interfaces.msg'] = msg
    srv = types.ModuleType('rcl_interfaces.srv')
    srv.SetParameters = types.SimpleNamespace(
        Request=lambda: types.SimpleNamespace(parameters=[]),
        Response=lambda **kw: types.SimpleNamespace(**kw))
    sys.modules['rcl_interfaces.srv'] = srv
    std = types.ModuleType('std_msgs.srv')
    std.Trigger = types.SimpleNamespace(Request=lambda: types.SimpleNamespace(),
                                        Response=lambda **kw: types.SimpleNamespace(**kw))
    sys.modules['std_msgs.srv'] = std
    nav = types.ModuleType('nav_msgs.msg')
    nav.OccupancyGrid = type('OccupancyGrid', (), {})
    sys.modules['nav_msgs.msg'] = nav
    return log


def main():
    install_stubs()
    import maturo_map.sim_manager as sm

    tmp = tempfile.mkdtemp(prefix='sim_manager_test_')
    node = sm.SimManager.__new__(sm.SimManager)
    # 不经过 rclpy：手工初始化与 __init__ 相同的字段
    node.maps_dir = tmp
    node.params_file = os.path.join(tmp, 'nav2_params.yaml')
    node.proc = None
    node.last_build = {}
    node.launch_info = {}
    node.started_at = None
    node.last_exit_code = None
    node.log_path = os.path.join(tmp, 'sim_launch.log')
    node.logger = types.SimpleNamespace(info=lambda *a: None, error=lambda *a: None)
    defaults = {'default_wall_height': types.SimpleNamespace(value=1.0), 'default_min_wall': types.SimpleNamespace(value=0.15)}
    node.get_parameter = lambda name: defaults[name]

    # 1) build_world：小房间栅格 -> 地图文件 + 世界文件
    g = np.full((40, 40), -1, dtype=np.int8)
    g[4:36, 4:36] = 0
    g[4:6, 4:36] = 100
    g[34:36, 4:36] = 100
    g[4:36, 4:6] = 100
    g[4:36, 34:36] = 100
    req = make_request({'map': {'grid': {'width': 40, 'height': 40, 'resolution': 0.05, 'origin': [-1.0, -1.0],
                                          'data_b64': base64.b64encode(g.tobytes()).decode()}},
                        'name': 'test_world', 'wall_height': 1.0, 'min_wall': 0.15})
    res = node.cb_build(req, None)
    body = json.loads(res.results[0].reason)
    assert res.results[0].successful, body
    assert os.path.exists(body['world']) and os.path.exists(body['map_yaml']) and body['walls'] >= 4
    print('build_world ok: walls=%d world=%s' % (body['walls'], os.path.basename(body['world'])))

    # 坏请求：没有 map 来源 -> successful=false 且带 error
    res = node.cb_build(make_request({'name': 'x'}), None)
    assert not res.results[0].successful and 'error' in json.loads(res.results[0].reason)
    print('build_world bad request ok')

    # 2) start：Nav2 参数文件不存在 -> 明确报错，不启动进程
    open(node.params_file, 'w').close()
    res = node.cb_start(make_request({'params_file': os.path.join(tmp, 'missing.yaml')}), None)
    body = json.loads(res.results[0].reason)
    assert not res.results[0].successful and 'params_file' in body['error'], body
    print('start missing params ok: %s' % body['error'])

    # 3) start：进程拉起后立即退出 -> 返回退出码 + 日志末尾
    class DeadProc:
        pid = 4321
        returncode = 1

        def poll(self):
            return 1

    with open(node.log_path, 'a') as f:
        f.write('[ERROR] gazebo_ros: package not found\n')
    real_popen, real_sleep = sm.subprocess.Popen, sm.time.sleep
    sm.subprocess.Popen = lambda *a, **k: DeadProc()
    sm.time.sleep = lambda s: None
    try:
        res = node.cb_start(make_request({}), None)
    finally:
        sm.subprocess.Popen, sm.time.sleep = real_popen, real_sleep
    body = json.loads(res.results[0].reason)
    assert not res.results[0].successful, body
    assert body['exit_code'] == 1 and 'package not found' in body['log_tail'], body
    assert node.proc is None
    print('start exit-immediately ok: exit_code=%s log_tail=%r' % (body['exit_code'], body['log_tail'].strip()))

    # 4) status：未运行时带出退出码与日志末尾
    res = node.cb_status(None, None)
    body = json.loads(res.message)
    assert body['running'] is False and body['exit_code'] == 1 and 'package not found' in body['log_tail'], body
    print('status after exit ok')

    # 5) stop：未运行时也应成功返回
    res = node.cb_stop(None, None)
    body = json.loads(res.message)
    assert res.success and body['ok'] and body['running'] is False
    print('stop when idle ok')
    print('PASS')


if __name__ == '__main__':
    main()
