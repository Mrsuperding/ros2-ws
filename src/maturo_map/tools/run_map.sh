#!/usr/bin/env bash
# 日常建图入口：先体检 /scan，再拉建图。
#
#   bash tools/run_map.sh                      # 手动遥控建图
#   bash tools/run_map.sh explore:=true        # 让车自己扫完
#   bash tools/run_map.sh laser_z:=0.10

WS=${WS:-$HOME/maturo_ws}

# ROS 的 setup.bash 里有未定义变量，必须先关掉 -u 再 source
set +u
source /opt/ros/humble/setup.bash
if [ -f "$WS/install/setup.bash" ]; then
  source "$WS/install/setup.bash"
else
  echo "找不到 $WS/install/setup.bash，先编译：cd $WS && colcon build --symlink-install"
  exit 1
fi
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

echo "===== 预检 ====="

if ! timeout 8 ros2 topic list >/dev/null 2>&1; then
  echo "[x] ros2 topic list 失败，检查 ROS 环境"
  exit 1
fi

echo "话题:"
ros2 topic list 2>/dev/null | grep -E '^/(scan|odom|battery_state)' | sed 's/^/  /'

echo "/scan 解码测试（这是最关键的一项）:"
OUT=$(timeout 10 ros2 topic echo /scan --once --field header.frame_id 2>&1 | head -n 3)
if echo "$OUT" | grep -qi "buffer\|lost"; then
  echo "[x] /scan 收不全：$(echo "$OUT" | head -n 1)"
  echo "    先跑一次：sudo bash $(dirname "$0")/fix_dds_transport.sh"
  exit 2
elif [ -z "$OUT" ]; then
  echo "[x] 10 秒内没有 /scan，确认小车开机、agent 在跑"
  exit 2
else
  echo "  OK  frame_id = $(echo "$OUT" | tr -d '"' | head -n 1)"
fi

echo "/odom:"
OD=$(timeout 8 ros2 topic echo /odom --once --field header.frame_id 2>&1 | head -n 2)
[ -n "$OD" ] && echo "  OK  frame_id = $(echo "$OD" | tr -d '"' | head -n 1)" || echo "  [!] 收不到 /odom"

mkdir -p "$HOME/maps"
echo
echo "===== 启动建图 ====="
exec ros2 launch maturo_map map.launch.py "$@"