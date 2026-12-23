# maturo_map —— Maturo 小车完整建图工具链

目标只有一个：**扫出一张能直接喂给 Nav2 的、墙是墙、角是角的详细地图**。

和上一版 `maturo_slam` 的区别在于，这一版把"扫不出来"的每一层原因都拆成了可验证的环节：

- 传输层：`tools/fix_dds_transport.sh` 处理 WSL mirrored 模式下丢大包导致 `/scan` 读不出来的问题
- 时间层：TF 用 `/odom` 自带时间戳，不再和 `/scan` 错位
- 算法层：`slam.yaml` 按低速小车调过门限，走 5cm 就处理一帧
- 验收层：`map_quality` 用量化判据告诉你这张图能不能用
- 自检层：`sim_world` 不接车也能跑通全链路，先在模拟房间里确认地图长什么样

## 目录

```
maturo_map/
├── maturo_map/
│   ├── tf_bridge.py       /odom -> TF odom->base_link，补 base_link->laser_frame
│   ├── live_map.py        /map -> PNG，每帧原子替换，附 .json 统计
│   ├── save_map.py        /map -> 标准 pgm+yaml（不依赖 slam_toolbox 服务）
│   ├── map_quality.py     地图体检：覆盖率、拖影、墙厚、发散
│   ├── explore.py         前沿自主探索，让车自己扫完
│   ├── sim_world.py       6x5m 模拟房间，离线自检用
│   ├── sim_build.py       占据栅格 -> 地图文件 + Gazebo 世界（仿真世界建模）
│   └── sim_manager.py     仿真世界管理服务：build_world / start / stop / status（供网页调用）
├── config/slam.yaml       slam_toolbox 参数
├── config/fastdds_eth0.xml 绕开回环的 DDS 配置（备用方案）
├── launch/map.launch.py   实车建图
├── launch/selftest.launch.py 离线自检
└── tools/
    ├── fix_dds_transport.sh  sudo 跑一次，修 UDP 大包
    └── run_map.sh            日常入口，自带预检
```

## 一、安装

```bash
mkdir -p ~/maturo_ws2/src
cp -r /mnt/c/Users/LenovoTest/Doubao/chats/2026-12-09/new-chat-4/maturo_map ~/maturo_ws2/src/
cd ~/maturo_ws2
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` 别省：改 `config/slam.yaml` 不用重编译。

## 二、先修传输（必须做一次）

```bash
sudo bash tools/fix_dds_transport.sh --agent
```

它做三件事：把 `lo` 的 MTU 降到 1400 并做成 systemd 开机生效、验证 3000 字节 UDP 回环是否还丢、可选地把 micro-ROS agent 重建成 Humble 镜像并限定走 eth0。

验证：

```bash
ros2 topic echo /scan --once       # 应打出 header / angle_min / ranges
ros2 topic hz /scan                # 稳定在雷达实际频率
```

只要还能看到 `sequence size exceeds remaining buffer` 或 `A message was lost`，就先别往下走——那是链路问题，调 SLAM 参数没意义。

## 三、离线自检（不接车）

```bash
ros2 launch maturo_map selftest.launch.py
```

模拟车会在 6x5 米房间里绕一圈，约 30 秒走完。看 `~/maps/live_map.png`，应该能长出一个完整的房间轮廓加三件家具。

跑完存图并体检：

```bash
ros2 run maturo_map save_map ~/maps/selftest
ros2 run maturo_map map_quality ~/maps/selftest.pgm
```

自检地图应该是：已知区域 30% 以上、墙厚中位数 1~2 像素、`PASS`。**如果自检都不 PASS，实车不用试**——问题在软件链路上，不在车上。

### 本机实测结果（WSL 上跑过）

45 秒自检的实际输出：

```
尺寸 122x103  6.10 x 5.15 米  分辨率 0.050 m/px
已知 12005 px (95.5%)  占用 867 px
墙厚中位数 1.0 px   内容边界 6.1 x 5.1 米   结论 PASS
```

房间 6x5 米实测 6.10x5.15，三件家具位置和尺寸都对得上，可以直接拿去 Nav2。

调试过程中修掉的两个真问题，记在这里免得再踩：

1. **扫描角必须叠加车体朝向**。第一版 `sim_world` 用世界系角度做射线，车一转向整间房就反着转，slam 把同一间房画了三四遍，图是歪的。
2. **TF 必须和扫描同时间戳、且要先到**。原来先发 `/scan` 再发 `/odom`，TF 比扫描晚一个周期；30Hz 下转弯时每帧差 1.5°，整张图糊成双层。现在 `tf_bridge` 额外以 50Hz 用最新位姿补发 TF，缓冲区永远包住扫描时间戳，22 秒就能出干净图，不再依赖回环闭合去"事后掰正"。

## 四、实车建图

车放平、雷达前方无遮挡，然后：

```bash
bash tools/run_map.sh
```

脚本会先检查 `/scan` 能否解码、`/odom` 有没有数据，再拉起 tf_bridge + slam_toolbox + live_map。

另开终端遥控，速度控制在 0.1~0.15 m/s：

```bash
python3 ~/car_teleop.py
```

或让车自己扫：

```bash
bash tools/run_map.sh explore:=true
```

走法建议：沿墙绕一圈 → 回原点确认闭合 → 再走中间的障碍物附近。低速直走比边转边走好，转弯尽量停下再转，Karto 的匹配在纯旋转时最不稳。

## 五、收图

```bash
ros2 run maturo_map save_map ~/maps/room
ros2 run maturo_map map_quality ~/maps/room.pgm
```

`map_quality` 的判据：

| 指标 | 正常范围 | 超标说明 |
|---|---|---|
| known_ratio | > 0.15 | 走得太少，没覆盖 |
| occupied/known | < 0.30 | 墙被重复画，位姿在漂 |
| wall_thickness | 1~6 px | 匹配失败在叠加 |
| content bbox | < 60 m | odom 打滑，地图炸开 |

## 六、调参速查

| 现象 | 改哪里 |
|---|---|
| 地图长得慢、转弯处糊 | `minimum_travel_distance` 0.05 → 0.03 |
| 墙线变厚、转弯后整体错位 | `link_match_minimum_response_fine` 0.25 → 0.35 |
| 长直走廊里方向漂 | `minimum_travel_heading` 0.05 → 0.03 |
| 打空出现假墙 | `max_laser_range` 5.0 → 4.5 |
| 原地转弯地图撕裂 | 放慢到 0.3 rad/s 以下，或 `throttle_scans: 2` |

## 七、故障对照

| 症状 | 原因 | 处理 |
|---|---|---|
| `/scan` 读不到，报 buffer/lost | UDP 大包被丢 | `sudo bash tools/fix_dds_transport.sh` |
| publisher 名是 `_CREATED_BY_BARE_DDS_APP_` | agent 版本不对 | 换 `microros/micro-ros-agent:humble` |
| 有 `/scan` 但地图不动 | TF 没通 | `ros2 run tf2_ros tf2_echo odom base_link` |
| 地图有但整体歪、墙成双层 | 雷达高度参数错 | 实测安装高度，改 `laser_z` |
| `map_quality` 报 bbox 过大 | odom 打滑 | 降速；检查轮径/轮距标定 |

## 八、仿真世界建模与启动（供前端调用）

网页可视化台（`web/`）的"仿真世界"面板通过 rosbridge 调用本包的 `sim_manager` 节点，在浏览器里完成"地图 → Gazebo 世界 → 启动仿真"：

```bash
# ROS 主机上运行：同时启动 rosbridge（含 rosapi）与 sim_manager
ros2 launch maturo_map web.launch.py         # port:=9090 maps_dir:=~/maps params_file:=~/maps/nav2_params.yaml
```

| 服务 | 类型 | 请求 / 响应 |
|---|---|---|
| `/sim_manager/build_world` | `rcl_interfaces/srv/SetParameters` | `parameters[0].value.string_value` 为 JSON：`{"map": {"grid": {...}} 或 {"pgm": "..."} 或 {"topic": "/map"}, "name": "web_sim", "wall_height": 1.0, "min_wall": 0.15}`；响应 `results[0].reason` 为 JSON（世界文件、地图文件、墙段数、范围） |
| `/sim_manager/start` | `rcl_interfaces/srv/SetParameters` | `{"world", "map_yaml", "params_file", "x", "y", "yaw", "gui"}`，省略文件时用最近一次生成的结果；等价于 `ros2 launch maturo_map sim.launch.py ...` |
| `/sim_manager/stop` | `std_msgs/srv/Trigger` | 结束整组仿真进程 |
| `/sim_manager/status` | `std_msgs/srv/Trigger` | 运行状态、pid、日志路径、最近一次建模结果 |

`grid` 是前端上传的占据栅格（`width`、`height`、`resolution`、`origin`、`data_b64` 为 int8 的 base64，-1 未知 / 100 占据），这样实车扫出的地图或网页里实时构建的地图都能直接变成仿真世界。建模逻辑在 `maturo_map/sim_build.py`，可单独运行：

```bash
python3 -m maturo_map.sim_build ~/maps/room.pgm -o ~/maps/web_sim --wall-height 1.0
```

输出三份文件：`web_sim.pgm` + `web_sim.yaml`（map_server / AMCL / Nav2 用）和 `web_sim.world`（Gazebo SDF，墙体由地图占据像素矩形分解而来，与 `map_to_world` 一致）。