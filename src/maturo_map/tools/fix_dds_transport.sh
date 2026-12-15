#!/usr/bin/env bash
# WSL mirrored 网络下 UDP 大包修复：slam_toolbox 收不到 /scan 的根因。
#
#   sudo bash tools/fix_dds_transport.sh            # 只修回环 MTU 并验证
#   sudo bash tools/fix_dds_transport.sh --agent    # 顺带把 micro-ROS agent 换成 Humble 版
#
# 为什么是这个：mirrored 模式下 127.0.0.1 的转发路径对超过 1500 字节的 UDP 包
# 直接丢弃（不会分片），而 /scan 一帧有 352 个点、约 1.5KB，正好踩线。
# 把 lo 的 MTU 降到 1400 后，内核会先分片再交给转发层。

set -u

if [ "$(id -u)" -ne 0 ]; then
  echo "需要 root：sudo bash $0 $*"
  exit 1
fi

echo "===== 1. 回环 MTU ====="
LO_MTU=$(cat /sys/class/net/lo/mtu)
echo "当前 lo MTU = $LO_MTU"
if [ "$LO_MTU" -gt 1400 ]; then
  ip link set lo mtu 1400
  echo "已改为 1400"
else
  echo "已经 <= 1400，无需改动"
fi

echo
echo "===== 2. 持久化（systemd）====="
UNIT=/etc/systemd/system/lo-mtu.service
if [ -f "$UNIT" ]; then
  echo "已存在 $UNIT"
else
  cat > "$UNIT" <<'EOF'
[Unit]
Description=Lower loopback MTU for WSL mirrored networking
After=network.target

[Service]
Type=oneshot
ExecStart=/sbin/ip link set lo mtu 1400
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF
  systemctl daemon-reload
  systemctl enable --now lo-mtu.service >/dev/null 2>&1
  echo "已创建并启用 $UNIT"
fi

echo
echo "===== 3. 验证 3000 字节 UDP 回环 ====="
python3 - <<'PY'
import socket
srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
srv.bind(('127.0.0.1', 0))
srv.settimeout(2.0)
port = srv.getsockname()[1]
cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
ok = True
for size in (1400, 3000, 8000):
    try:
        cli.sendto(b'y' * size, ('127.0.0.1', port))
        data, _ = srv.recvfrom(70000)
        state = 'OK' if len(data) == size else 'TRUNCATED'
    except Exception:
        state = 'DROP'
    print('  %5d 字节 -> %s' % (size, state))
    if state != 'OK':
        ok = False
print('结果:', 'PASS' if ok else 'FAIL')
raise SystemExit(0 if ok else 1)
PY
RC=$?

echo
if [ $RC -ne 0 ]; then
  echo "回环大包仍然丢，转用 eth0 方案："
  echo "  1) 把 config/fastdds_eth0.xml 里的地址改成当前的 eth0 IP"
  echo "  2) export FASTRTPS_DEFAULT_PROFILES_FILE=\$HOME/fastdds_eth0.xml"
  echo "  3) 重建 agent 容器时把同一份 XML 挂进去并设同名环境变量"
  echo "     重新执行本脚本并加 --agent 可以自动做第 3 步"
fi

if [ "${1:-}" = "--agent" ]; then
  echo
  echo "===== 4. 重建 micro-ROS agent 容器 ====="
  XML=${XML:-/home/dev/fastdds_eth0.xml}
  if [ ! -f "$XML" ]; then
    echo "找不到 $XML，先执行："
    echo "  cp <项目>/config/fastdds_eth0.xml $XML && sed -i 's/192.168.1.7/'\$(hostname -I | awk '{print \$1}')'/' $XML"
    exit 3
  fi
  OLD=$(docker ps -aq --filter "name=micro-ros-agent" 2>/dev/null)
  if [ -n "$OLD" ]; then
    docker rm -f $OLD >/dev/null && echo "已删除旧容器"
  fi
  docker run -d --name micro-ros-agent --net=host --privileged \
    --restart unless-stopped \
    -v "$XML":/fastdds.xml:ro \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds.xml \
    microros/micro-ros-agent:humble udp4 --port 8888 -v4 \
    && echo "agent 已启动（Humble 版 + eth0 限定）"
  sleep 3
  docker logs --tail 8 micro-ros-agent
fi

echo
echo "下一步（用普通用户，另开终端）："
echo "  source /opt/ros/humble/setup.bash && source ~/maturo_ws2/install/setup.bash"
echo "  ros2 topic echo /scan --once      # 应该打出 header/ranges，不再有 buffer 报错"
echo "  ros2 launch maturo_map map.launch.py"