"""极简假 rosbridge（WebSocket + rosbridge v2 协议子集），用于在没有 ROS 的机器上测试前端。

功能：
  - subscribe / unsubscribe：按固定频率发送 /map、/scan、/odom、/tf、/tf_static、/clock、/battery_state、
    /global_costmap/costmap、/local_costmap/costmap、/particlecloud、/amcl_pose、/joint_states
  - advertise / unadvertise / publish：记录日志；/cmd_vel 驱动模拟小车（6x5 m 房间）
  - call_service：/rosapi/get_topics、/rosapi/get_topic_type、/rosapi/get_param（/robot_description）

用法：
    python web/tools/fake_rosbridge.py [--port 9191]
前端：?source=ros&url=ws://127.0.0.1:9191
"""

import argparse
import base64
import hashlib
import json
import math
import struct
import sys
import threading
import time
from pathlib import Path

GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
URDF = (Path(__file__).resolve().parent.parent / 'src' / 'assets' / 'maturo_sim.urdf').read_text(encoding='utf-8')

TOPICS = {
    '/map': 'nav_msgs/msg/OccupancyGrid',
    '/global_costmap/costmap': 'nav_msgs/msg/OccupancyGrid',
    '/local_costmap/costmap': 'nav_msgs/msg/OccupancyGrid',
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/odom': 'nav_msgs/msg/Odometry',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/clock': 'rosgraph_msgs/msg/Clock',
    '/battery_state': 'sensor_msgs/msg/BatteryState',
    '/particlecloud': 'geometry_msgs/msg/PoseArray',
    '/amcl_pose': 'geometry_msgs/msg/PoseWithCovarianceStamped',
    '/joint_states': 'sensor_msgs/msg/JointState',
    '/cmd_vel': 'geometry_msgs/msg/Twist',
    '/plan': 'nav_msgs/msg/Path',
    '/goal_pose': 'geometry_msgs/msg/PoseStamped',
    '/sim_manager/status': 'std_msgs/srv/Trigger',
}

RES = 0.05


def stamp(t):
    return {'sec': int(t), 'nanosec': int((t - int(t)) * 1e9)}


def yaw_q(y):
    return {'x': 0.0, 'y': 0.0, 'z': math.sin(y / 2), 'w': math.cos(y / 2)}


class Sim:
    """6x5 m 房间 + 一个箱子，机器人由 /cmd_vel 驱动。"""

    def __init__(self):
        self.x, self.y, self.th = -2.0, -1.5, 0.0
        self.v, self.w = 0.0, 0.0
        self.last_cmd = 0.0
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.map_msg = self.build_map()
        self.cost = self.build_cost()

    def cmd(self, v, w):
        with self.lock:
            self.v, self.w = v, w
            self.last_cmd = time.time()

    def advance(self, dx, dth):
        """直接按位移 / 转角推进（用于按指令条数驱动的无头测试）"""
        with self.lock:
            self.th += dth
            nx = self.x + dx * math.cos(self.th)
            ny = self.y + dx * math.sin(self.th)
            if abs(nx) < 2.9 and abs(ny) < 2.4:
                self.x, self.y = nx, ny

    def step(self):
        with self.lock:
            if time.time() - self.last_cmd > 0.5:
                self.v = self.w = 0.0
            self.th += self.w * 0.05
            nx = self.x + self.v * math.cos(self.th) * 0.05
            ny = self.y + self.v * math.sin(self.th) * 0.05
            if abs(nx) < 2.9 and abs(ny) < 2.4:
                self.x, self.y = nx, ny

    def build_map(self):
        w, h = 140, 120
        ox, oy = -3.5, -3.0
        data = []
        for r in range(h):
            y = oy + (h - r - 0.5) * RES
            for c in range(w):
                x = ox + (c + 0.5) * RES
                inside = abs(x) <= 3.0 and abs(y) <= 2.5
                box = abs(x - 1.0) <= 0.4 and abs(y - 0.5) <= 0.4
                data.append((100 if box else 0) if inside else -1)
        return {'header': {'stamp': stamp(0), 'frame_id': 'map'},
                'info': {'resolution': RES, 'width': w, 'height': h,
                         'origin': {'position': {'x': ox, 'y': oy, 'z': 0.0}, 'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}},
                         'map_load_time': {'sec': 0, 'nanosec': 0}},
                'data': data}

    def build_cost(self):
        m = self.map_msg
        w, h = m['info']['width'], m['info']['height']
        out = []
        for r in range(h):
            for c in range(w):
                v = m['data'][r * w + c]
                if v < 0:
                    out.append(-1)  # 255 -> int8
                elif v >= 65:
                    out.append(100)
                else:
                    near = any(0 <= r + dr < h and 0 <= c + dc < w and m['data'][(r + dr) * w + c + dc] >= 65
                               for dr in range(-8, 9) for dc in range(-8, 9))
                    out.append(99 if near else 0)
        return out

    def odom(self, t):
        return {'header': {'stamp': stamp(t), 'frame_id': 'odom'}, 'child_frame_id': 'base_link',
                'pose': {'pose': {'position': {'x': self.x, 'y': self.y, 'z': 0.0}, 'orientation': yaw_q(self.th)},
                         'covariance': [0.0] * 36},
                'twist': {'twist': {'linear': {'x': self.v, 'y': 0.0, 'z': 0.0}, 'angular': {'x': 0.0, 'y': 0.0, 'z': self.w}},
                          'covariance': [0.0] * 36}}

    def tf(self, t):
        return {'transforms': [
            {'header': {'stamp': stamp(t), 'frame_id': 'map'}, 'child_frame_id': 'odom',
             'transform': {'translation': {'x': 0.0, 'y': 0.0, 'z': 0.0}, 'rotation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}},
            {'header': {'stamp': stamp(t), 'frame_id': 'odom'}, 'child_frame_id': 'base_link',
             'transform': {'translation': {'x': self.x, 'y': self.y, 'z': 0.0}, 'rotation': yaw_q(self.th)}},
        ]}

    def scan(self, t):
        ranges = []
        for i in range(360):
            a = -math.pi + 2 * math.pi * i / 360 + self.th
            best = 4.0
            for (cx, cy, hw, hh) in [(0, 2.75, 3.5, 0.25), (0, -2.75, 3.5, 0.25), (-3.25, 0, 0.25, 3.0), (3.25, 0, 0.25, 3.0), (1.0, 0.5, 0.4, 0.4)]:
                dx, dy = math.cos(a), math.sin(a)
                ts = []
                for p, d, lo, hi in ((self.x, dx, cx - hw, cx + hw), (self.y, dy, cy - hh, cy + hh)):
                    if abs(d) < 1e-9:
                        if not lo <= p <= hi:
                            ts = None
                            break
                    else:
                        ts.append((lo - p) / d)
                        ts.append((hi - p) / d)
                if ts is None:
                    continue
                t0, t1 = min(ts), max(ts)
                if t1 >= max(t0, 0.0):
                    best = min(best, t0 if t0 >= 0 else t1)
            ranges.append(round(best, 3))
        return {'header': {'stamp': stamp(t), 'frame_id': 'laser_frame'}, 'angle_min': -math.pi, 'angle_max': math.pi,
                'angle_increment': 2 * math.pi / 360, 'time_increment': 0.0, 'scan_time': 0.1,
                'range_min': 0.12, 'range_max': 4.0, 'ranges': ranges, 'intensities': []}


# ---------- /sim_manager/* 服务的模拟（复用仓库里真实的 sim_build 逻辑） ----------

SIM = {'running': False, 'last_build': {}, 'tmp': None}


def sim_manager_service(svc, args):
    """与 maturo_map/sim_manager.py 相同的 JSON 约定；建模逻辑直接调用 maturo_map.sim_build"""
    import tempfile

    def result(ok, payload):
        return {'results': [{'successful': ok, 'reason': json.dumps(payload, ensure_ascii=False)}]}

    if svc.endswith('/status'):
        return {'success': True, 'message': json.dumps({'ok': True, 'running': SIM['running'], 'last_build': SIM['last_build'], 'pid': 4242 if SIM['running'] else None, 'elapsed_s': 1.5 if SIM['running'] else None})}
    if svc.endswith('/stop'):
        SIM['running'] = False
        return {'success': True, 'message': json.dumps({'ok': True, 'running': False})}
    if svc.endswith('/build_world'):
        try:
            # web/tools -> web -> 仓库根目录；Python 包位于 src/maturo_map/maturo_map，需把 src/maturo_map 加入路径
            sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / 'src' / 'maturo_map'))
            from maturo_map.sim_build import grid_from_json, build_world
            req = json.loads(args['parameters'][0]['value']['string_value'])
            occupied, unknown, res, origin, _ = grid_from_json(req['map']['grid'])
            SIM['tmp'] = SIM['tmp'] or tempfile.mkdtemp(prefix='fake_sim_')
            out = build_world(occupied, unknown, res, origin, str(Path(SIM['tmp']) / req.get('name', 'web_sim')),
                              float(req.get('wall_height', 1.0)), float(req.get('min_wall', 0.15)))
            SIM['last_build'] = out
            return result(True, out)
        except Exception as e:  # noqa: BLE001
            return result(False, {'ok': False, 'error': str(e)})
    if svc.endswith('/start'):
        req = json.loads(args['parameters'][0]['value']['string_value'])
        for p in (req.get('world', ''), req.get('map_yaml', '')):
            if not p or not Path(p).exists():
                return result(False, {'ok': False, 'error': '文件不存在：%s' % p})
        SIM['running'] = True
        return result(True, {'ok': True, 'pid': 4242, 'x': req.get('x'), 'y': req.get('y'), 'yaw': req.get('yaw')})
    return None  # 未知子服务：按真实 rosbridge 的方式返回“服务不存在”


# ---------- 最小 WebSocket 服务器（RFC 6455，仅文本帧） ----------

def ws_handshake(conn):
    data = b''
    while b'\r\n\r\n' not in data:
        chunk = conn.recv(4096)
        if not chunk:
            return False
        data += chunk
    headers = dict(line.split(b': ', 1) for line in data.split(b'\r\n')[1:] if b': ' in line)
    key = headers.get(b'Sec-WebSocket-Key', b'').strip()
    accept = base64.b64encode(hashlib.sha1(key + GUID.encode()).digest()).decode()
    conn.sendall(('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                  f'Sec-WebSocket-Accept: {accept}\r\n\r\n').encode())
    return True


def ws_read(conn):
    """读取一帧文本；返回 str，连接关闭返回 None"""
    hdr = recv_exact(conn, 2)
    if not hdr:
        return None
    fin_op, mask_len = hdr[0], hdr[1]
    opcode = fin_op & 0x0F
    length = mask_len & 0x7F
    if length == 126:
        length = struct.unpack('!H', recv_exact(conn, 2))[0]
    elif length == 127:
        length = struct.unpack('!Q', recv_exact(conn, 8))[0]
    mask = recv_exact(conn, 4) if mask_len & 0x80 else None
    payload = recv_exact(conn, length) if length else b''
    if payload is None:
        return None
    if mask:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    if opcode == 0x8:
        return None
    if opcode == 0x9:  # ping -> pong
        ws_send(conn, payload, 0xA)
        return ''
    return payload.decode('utf-8', 'replace')


def recv_exact(conn, n):
    buf = b''
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def ws_send(conn, text, opcode=0x1):
    payload = text.encode('utf-8')
    n = len(payload)
    head = bytes([0x80 | opcode])
    if n < 126:
        head += bytes([n])
    elif n < 65536:
        head += bytes([126]) + struct.pack('!H', n)
    else:
        head += bytes([127]) + struct.pack('!Q', n)
    conn.sendall(head + payload)


class Client:
    def __init__(self, conn, sim, log, fragment=0):
        self.conn = conn
        self.sim = sim
        self.log = log
        self.subs = set()
        self.alive = True
        self.lock = threading.Lock()
        self.fragment = fragment
        self.frag_id = 0

    def send(self, obj):
        with self.lock:
            try:
                text = json.dumps(obj)
                size = self.fragment
                if size and len(text) > size:
                    # 按 rosbridge 协议分片发送，用于测试前端的分片重组
                    fid = f'f{self.frag_id}'
                    self.frag_id += 1
                    chunks = [text[i:i + size] for i in range(0, len(text), size)]
                    for n, chunk in enumerate(chunks):
                        ws_send(self.conn, json.dumps({'op': 'fragment', 'id': fid, 'num': n, 'total': len(chunks), 'data': chunk}))
                else:
                    ws_send(self.conn, text)
            except OSError:
                self.alive = False

    def publish(self, topic, msg):
        self.send({'op': 'publish', 'topic': topic, 'msg': msg})

    def run(self):
        if not ws_handshake(self.conn):
            return
        threading.Thread(target=self.pump, daemon=True).start()
        while self.alive:
            text = ws_read(self.conn)
            if text is None:
                break
            if not text:
                continue
            try:
                m = json.loads(text)
            except json.JSONDecodeError:
                continue
            op = m.get('op')
            if op == 'subscribe':
                self.subs.add(m['topic'])
                self.log['subscribe'] += 1
                self.sample(m['topic'])
                if m['topic'] == '/map':
                    self.publish('/map', self.sim.map_msg)
                if m['topic'] == '/tf_static':
                    self.publish('/tf_static', {'transforms': [
                        {'header': {'stamp': {'sec': 0, 'nanosec': 0}, 'frame_id': 'base_link'}, 'child_frame_id': 'laser_frame',
                         'transform': {'translation': {'x': 0.17, 'y': 0.0, 'z': 0.12}, 'rotation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}}]})
            elif op == 'unsubscribe':
                self.subs.discard(m['topic'])
            elif op == 'advertise':
                self.log.setdefault('advertised', []).append(m['topic'])
                self.log['advertise'] += 1
            elif op == 'unadvertise':
                self.log['unadvertise'] += 1
            elif op == 'publish':
                self.log.setdefault('published', {}).setdefault(m['topic'], 0)
                self.log['published'][m['topic']] += 1
                if m['topic'] == '/cmd_vel':
                    lin = m['msg'].get('linear', {})
                    ang = m['msg'].get('angular', {})
                    v, w = float(lin.get('x', 0.0)), float(ang.get('z', 0.0))
                    self.sim.cmd(v, w)
                    # 按 10 Hz 指令推进位姿并立刻回发，使无头测试不依赖定时器
                    self.sim.advance(v * 0.1, w * 0.1)
                    t = time.time() - self.sim.t0
                    if '/odom' in self.subs:
                        self.publish('/odom', self.sim.odom(t))
                    if '/tf' in self.subs:
                        self.publish('/tf', self.sim.tf(t))
                if m['topic'] in self.subs:
                    self.publish(m['topic'], m['msg'])
            elif op == 'call_service':
                svc, cid = m.get('service'), m.get('id')
                if svc == '/rosapi/get_topics':
                    values = {'topics': list(TOPICS)}
                elif svc == '/rosapi/get_topic_type':
                    values = {'type': TOPICS.get(m.get('args', {}).get('topic'), '')}
                elif svc == '/rosapi/get_param':
                    values = {'value': URDF if m.get('args', {}).get('name') == '/robot_description' else None}
                elif svc == '/rosapi/has_param':
                    values = {'exists': m.get('args', {}).get('name') == '/robot_description'}
                elif svc == '/rosapi/services':
                    values = {'services': ['/rosapi/get_topics', '/rosapi/get_topic_type', '/rosapi/get_param', '/rosapi/has_param', '/rosapi/services',
                                           '/sim_manager/build_world', '/sim_manager/start', '/sim_manager/stop', '/sim_manager/status']}
                elif svc and svc.startswith('/sim_manager/'):
                    values = sim_manager_service(svc, m.get('args', {}))
                else:
                    # 与真实 rosbridge 一致：服务不存在时 values 为异常文本、result 为 false
                    values = None
                if values is None:
                    self.send({'op': 'service_response', 'id': cid, 'service': svc, 'values': 'Service %s does not exist' % svc, 'result': False})
                else:
                    self.send({'op': 'service_response', 'id': cid, 'service': svc, 'values': values, 'result': True})
        self.alive = False

    def sample(self, topic):
        """订阅时立即补发一帧（latched 语义 / 便于无头测试）"""
        t = time.time() - self.sim.t0
        if topic == '/odom':
            self.publish(topic, self.sim.odom(t))
        elif topic == '/tf':
            self.publish(topic, self.sim.tf(t))
        elif topic == '/scan':
            self.publish(topic, self.sim.scan(t))
        elif topic == '/clock':
            self.publish(topic, {'clock': stamp(t)})
        elif topic == '/battery_state':
            self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': ''}, 'voltage': 12.1, 'percentage': 0.8})
        elif topic.endswith('costmap'):
            self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': 'map'}, 'info': self.sim.map_msg['info'], 'data': self.sim.cost})
        elif topic == '/particlecloud':
            self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': 'map'}, 'poses': [
                {'position': {'x': self.sim.x + 0.05 * math.sin(i * 1.7), 'y': self.sim.y + 0.05 * math.cos(i * 2.3), 'z': 0.0},
                 'orientation': yaw_q(self.sim.th)} for i in range(100)]})

    def pump(self):
        """按频率向已订阅话题发送数据"""
        acc = {}
        last = time.time()
        while self.alive:
            time.sleep(0.05)
            try:
                self.tick(acc, last)
            except Exception:  # noqa: BLE001 - 调试工具：打印任何异常
                import traceback
                traceback.print_exc()
                self.alive = False
                return
            last = time.time()

    def tick(self, acc, last):
        now = time.time()
        dt = now - last
        self.sim.step()
        t = now - self.sim.t0
        for topic in list(self.subs):
                hz = {'/odom': 20, '/tf': 20, '/scan': 10, '/clock': 10, '/joint_states': 10, '/battery_state': 1,
                      '/global_costmap/costmap': 1, '/local_costmap/costmap': 2, '/particlecloud': 5, '/amcl_pose': 5}.get(topic, 0)
                if not hz:
                    continue
                acc[topic] = acc.get(topic, 0) + dt
                if acc[topic] < 1 / hz:
                    continue
                acc[topic] = 0
                if topic == '/odom':
                    self.publish(topic, self.sim.odom(t))
                elif topic == '/tf':
                    self.publish(topic, self.sim.tf(t))
                elif topic == '/scan':
                    self.publish(topic, self.sim.scan(t))
                elif topic == '/clock':
                    self.publish(topic, {'clock': stamp(t)})
                elif topic == '/joint_states':
                    self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': 'base_link'},
                                         'name': ['wheel_left_joint', 'wheel_right_joint'], 'position': [t * self.sim.v / 0.05] * 2,
                                         'velocity': [self.sim.v / 0.05] * 2, 'effort': [0.0] * 2})
                elif topic == '/battery_state':
                    self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': ''}, 'voltage': 12.1, 'percentage': 0.8})
                elif topic.endswith('costmap'):
                    m = self.sim.map_msg
                    self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': 'map'}, 'info': m['info'], 'data': self.sim.cost})
                elif topic == '/particlecloud':
                    poses = [{'position': {'x': self.sim.x + 0.05 * math.sin(i * 1.7), 'y': self.sim.y + 0.05 * math.cos(i * 2.3), 'z': 0.0},
                             'orientation': yaw_q(self.sim.th)} for i in range(100)]
                    self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': 'map'}, 'poses': poses})
                elif topic == '/amcl_pose':
                    self.publish(topic, {'header': {'stamp': stamp(t), 'frame_id': 'map'},
                                         'pose': {'pose': {'position': {'x': self.sim.x, 'y': self.sim.y, 'z': 0.0}, 'orientation': yaw_q(self.sim.th)},
                                                  'covariance': [0.05, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0, 0, 0, 0, 0]}})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=9191)
    ap.add_argument('--fragment', type=int, default=0, help='大于该字节数的消息按 rosbridge fragment 协议分片发送（测试前端重组）')
    ns = ap.parse_args()
    import socketserver

    sim = Sim()
    log = {'subscribe': 0, 'advertise': 0, 'unadvertise': 0}

    class Handler(socketserver.BaseRequestHandler):
        def handle(self):
            Client(self.request, sim, log, fragment=ns.fragment).run()

    class Server(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    def report_loop():
        while True:
            time.sleep(3)
            print('STATS', json.dumps(log), flush=True)

    threading.Thread(target=report_loop, daemon=True).start()
    with Server(('127.0.0.1', ns.port), Handler) as srv:
        print(f'fake rosbridge listening on ws://127.0.0.1:{ns.port}', flush=True)
        try:
            while True:
                srv.handle_request()
                print('STATS', json.dumps(log), flush=True)
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
