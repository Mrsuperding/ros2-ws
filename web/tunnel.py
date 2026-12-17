"""本地端口转发：把远端 rosbridge(9090) 映射到本机 127.0.0.1:9090。

公司网络禁止直连 9090 时使用：浏览器连 ws://localhost:9090 即可，流量走 SSH。

凭据全部来自环境变量，不要把密码写进仓库：
    export ROSBRIDGE_HOST=10.83.15.209        # 远端主机（默认 10.83.15.209）
    export ROSBRIDGE_USER=root                # SSH 用户（默认 root）
    export ROSBRIDGE_PASSWORD=xxxx            # SSH 密码（必填）
    export ROSBRIDGE_LOCAL_PORT=9090          # 本地监听端口（默认 9090）
    export ROSBRIDGE_REMOTE_PORT=9090         # 远端 rosbridge 端口（默认 9090）
    python tunnel.py
"""

import os
import select
import socket
import sys
import threading

try:
    import paramiko
except ImportError:  # pragma: no cover
    sys.exit('缺少 paramiko：pip install paramiko')

HOST = os.environ.get('ROSBRIDGE_HOST', '10.83.15.209')
USER = os.environ.get('ROSBRIDGE_USER', 'root')
PW = os.environ.get('ROSBRIDGE_PASSWORD')
LOCAL_PORT = int(os.environ.get('ROSBRIDGE_LOCAL_PORT', '9090'))
REMOTE_PORT = int(os.environ.get('ROSBRIDGE_REMOTE_PORT', '9090'))

if not PW:
    sys.exit('请先设置环境变量 ROSBRIDGE_PASSWORD（SSH 密码不再写入仓库）')

client = paramiko.SSHClient()
client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
client.connect(HOST, username=USER, password=PW, timeout=15)
transport = client.get_transport()


def handler(chan, sock):
    try:
        while True:
            r, _, _ = select.select([chan, sock], [], [], 300)
            if not r:
                break
            if chan in r:
                data = chan.recv(4096)
                if not data:
                    break
                sock.sendall(data)
            if sock in r:
                data = sock.recv(4096)
                if not data:
                    break
                chan.sendall(data)
    finally:
        sock.close()
        chan.close()


server = socket.socket()
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(('127.0.0.1', LOCAL_PORT))
server.listen(5)
print('tunnel %s@%s:%d -> 127.0.0.1:%d' % (USER, HOST, REMOTE_PORT, LOCAL_PORT), flush=True)

while True:
    client_sock, _ = server.accept()
    chan = transport.open_channel('direct-tcpip', ('127.0.0.1', REMOTE_PORT), ('127.0.0.1', 0))
    if chan is None:
        client_sock.close()
        continue
    threading.Thread(target=handler, args=(chan, client_sock), daemon=True).start()
