# maturo_slam —— Maturo 小车 SLAM 建图

小车（micro-ROS，Maturo_E072A1B4F8A8）只发 `/scan`、`/odom` 话题，**不发 TF**。
本项目补齐 TF 链，接上 `slam_toolbox` 做实时建图，并把 `/map` 直接渲染成 PNG，
不需要 RViz 也能看到地图长什么样。

## 一、TF 链设计

```
map ──(slam_toolbox 发布)──> odom ──(odom_tf_bridge 发布)──> base_link
                                                                  │
                                            (static_transform_publisher)
                                                                  ↓
                                                             laser_frame
```

| TF | 谁发 | 来源 |
|---|---|---|
| `odom → base_link` | `odom_tf_bridge` | 订阅 `/odom` 的 pose |
| `base_link → laser_frame` | `static_transform_publisher` | launch 参数 `laser_z` 等 |
| `map → odom` | `slam_toolbox` | 扫描匹配 + 图优化结果 |

> 注意：`/scan` 的 `frame_id` 就是 `laser_frame`，所以静态 TF 的 child 必须叫这个名字，不能改。

## 二、编译

```bash
mkdir -p ~/maturo_ws/src
cp -r /mnt/c/Users/LenovoTest/Doubao/chats/2026-12-09/new-chat/maturo_slam ~/maturo_ws/src/
cd ~/maturo_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select maturo_slam
source install/setup.bash
```

## 三、运行

先用网页 `http://192.168.1.8` 或遥控脚本让小车动起来，再开建图：

```bash
source /opt/ros/humble/setup.bash
source ~/maturo_ws/install/setup.bash
export ROS_DOMAIN_ID=0

# 默认：不开 RViz，地图写到 /tmp/maturo_map.png
ros2 launch maturo_slam slam.launch.py

# 指定雷达高度和输出位置
ros2 launch maturo_slam slam.launch.py laser_z:=0.12 png:=/mnt/c/Users/LenovoTest/map.png
```

另开一个终端遥控，慢慢走一圈：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# 或
python3 /mnt/c/Users/LenovoTest/Doubao/chats/2026-12-08/new-chat/car_teleop.py
```

## 四、看地图

`live_map_view` 每 2 秒把 `/map` 重绘成 PNG 并原子替换文件。用任意看图工具打开该路径，
设置"自动刷新"即可实时看到地图扩大。

- 白 = 空闲可走
- 黑 = 障碍
- 灰 = 未知

## 五、保存地图（给 Nav2 用）

```bash
ros2 run maturo_slam save_map /home/dev/maps/my_map
# 生成 my_map.pgm + my_map.yaml
```

## 六、调参要点

| 现象 | 调哪个 |
|---|---|
| 地图长得慢 | 减小 `minimum_travel_distance`（0.15→0.08） |
| 走快了地图撕裂 | 降车速，或增大 `correlation_search_space_dimension` |
| 墙重影两层 | 轮距/轮径标定不准，改小车固件里程计参数 |
| TF 报 extrapolation | 检查 `odom_tf_bridge` 是否在跑，频率是否 ≥20Hz |
| 地图整体跳变 | 触发回环优化，属正常；太频繁就调高 `loop_match_minimum_response_*` |

## 七、已知限制

1. Docker 里的 agent 是 `jazzy` 镜像，和本地 Humble 通信会刷 `sequence size exceeds remaining buffer`，
   数据本身没问题；要消掉就换 `micro-ros-agent:humble` 镜像。
2. 小车 `camera` 状态是 `ESP_FAIL`，本项目不用摄像头。
3. 建图时**不要再起 AMCL**，两者都会发 `map→odom`，TF 树会打架。