# ros2-ws

Maturo  differential-drive 小车的 ROS 2 工作空间（Humble）。覆盖从**激光建图（SLAM）→ 地图保存 → AMCL 定位 → Nav2 到点导航**的完整链路，上位机在 WSL2 Ubuntu 22.04 运行，小车通过 micro-ROS（UDP）接入。

---

## 一、硬件与运行环境

| 项 | 说明 |
|---|---|
| 小车底盘 | Maturo 差速小车，设备名 `Maturo_E072A1B4F8A8`，WiFi STA `709dhq`，默认地址 `192.168.1.8` |
| 上位机 | WSL2 Ubuntu 22.04，ROS 2 **Humble**，Python 3.10 |
| 通信 | micro-ROS agent（Docker，host 网络，UDP 8888），DDS 为 Fast DDS |
| 传感器 | 2D 激光雷达（`/scan`）、轮式里程计（`/odom`）、IMU、电池、超声波 |
| 关键约束 | 小车**只发话题、不发 TF**；TF 链由上位机桥接补齐 |

> 雷达安装外参目前为估算值：相对 `base_link` 高度 `laser_z ≈ 0.12 m`，x/y 偏移与偏航角未做实车标定。

## 二、功能概览

| 阶段 | 功能包 | 作用 |
|---|---|---|
| 离线自检 | `maturo_map` | 不接车，在 6×5 m 模拟房间跑通全链路，验证软件链路是否正常 |
| 在线建图 | `maturo_map` / `maturo_slam` | 补齐 TF，接入 slam_toolbox 边定位边建图，实时出 PNG 预览 |
| 地图保存 | 两包均提供 | 把 `/map` 存成 Nav2 可用的标准 `pgm + yaml` |
| 定位 | `maturo_map` | map_server 加载地图 + AMCL 粒子滤波重定位 |
| 导航 | `maturo_map` | Nav2 规划器 / 控制器 / 行为树 / 平滑器 / 速度平滑，到点导航 |
| 仿真 | `maturo_map` | `map_to_world` 把实车地图转成 Gazebo 世界，`sim.launch.py` 用同一套地图与参数预演导航 |
| 前端可视化 | `web/` | 浏览器端 RViz / Gazebo 风格可视化与控制台：2D/3D 视口、导航与遥控、话题浏览、从头建图、离线演示 |
| 仿真世界管理 | `maturo_map`（`sim_manager`） | 网页端配置仿真链接、用当前地图生成 Gazebo 世界、点选起点并启动 / 停止仿真 |

## 三、整体流程与数据流（流程图）

整条链路分 **建图 → 存图 → 定位 → 导航** 四个阶段，小车只上传传感数据、接收速度指令，所有 TF 与算法都在上位机完成。

> 下面的流程图使用 mermaid 绘制，GitHub 可直接渲染。如果所用工具不支持 mermaid，可查看已导出的静态图片（`docs/flow/`）：[端到端总图](docs/flow/3.1-end-to-end.svg) · [前端数据流](docs/flow/3.6-web-dataflow.svg) · [遥控](docs/flow/3.7-teleop.svg) · [导航](docs/flow/3.7-navigation.svg) · [从头建图](docs/flow/3.8-live-mapping.svg) · [连接与数据源](docs/flow/3.9-connection.svg) · [消息类型映射](docs/flow/3.10-message-types.svg) · [测试与自检](docs/flow/3.11-testing.svg) · [仿真世界建模](docs/flow/3.12-sim-modeling.svg)（SVG 矢量图，可任意缩放）。

### 3.1 端到端总图

```mermaid
flowchart TD
  subgraph HW[硬件层 / 仿真层]
    CAR["Maturo 小车<br/>雷达 / 轮式里程计 / IMU / 底盘"]
    GZ["Gazebo 仿真<br/>gzserver + URDF 小车<br/>diff_drive + ray 插件"]
    DEMO["浏览器离线演示<br/>DemoSource（6×5 m 房间仿真）"]
  end
  subgraph LINK[传输层]
    AGENT["micro-ROS agent<br/>Docker · host 网络 · UDP 8888 · Humble"]
    RB["rosbridge_websocket<br/>ws://*:9090（含 rosapi）"]
    TUN["SSH 隧道 tunnel.py<br/>本地 9090 → 远端 9090"]
  end
  subgraph ROS[ROS 2 上位机（Humble）]
    TF["tf_bridge<br/>补 odom→base_link→laser_frame"]
    SLAM["slam_toolbox<br/>扫描匹配 + 图优化"]
    SAVE["save_map / live_map / map_quality"]
    MS["map_server 加载地图"]
    AMCL["amcl 粒子滤波<br/>发布 map→odom"]
    NAV["Nav2<br/>bt_navigator / planner / smoother<br/>controller / velocity_smoother / behavior"]
    VS["velocity_smoother<br/>/cmd_vel"]
    COST["costmap_2d<br/>global / local costmap"]
  end
  subgraph WEB[浏览器 · Maturo 可视化台（web/）]
    CLIENT["rosbridge.js 客户端<br/>订阅 / 发布 / 服务 / 动作 / 重连 / 分片重组"]
    STORE["store.js<br/>订阅管理 · 消息缓存 · TF 树 · Nav2 状态"]
    V2["2D 视口（RViz 风格）<br/>render2d.js"]
    V3["3D 世界（Gazebo 风格）<br/>displays3d.js + URDF 机器人"]
    PANELS["Displays / 话题 / 导航 / 指标 / 遥控 / 检视"]
  end
  MAP[("room.pgm + room.yaml")]

  CAR -->|/scan /odom /imu| AGENT
  AGENT --> TF
  TF --> SLAM
  SLAM -->|/map| SAVE
  SAVE --> MAP
  SAVE --> QUAL["map_quality 地图体检"]
  MAP --> MS --> AMCL
  GZ -->|/scan /odom + TF| RB
  AMCL --> NAV
  COST --> NAV
  NAV --> COST
  NAV --> VS
  VS -->|/cmd_vel| CAR
  NAV -->|/plan /local_plan /action 状态| RB
  COST -->|/global_costmap/costmap<br/>/local_costmap/costmap| RB
  SLAM -->|/map| RB
  AMCL -->|/map→odom /particlecloud /amcl_pose| RB
  TF -->|/tf /tf_static| RB
  RB --- TUN
  TUN --- CLIENT
  DEMO --- CLIENT
  CLIENT --> STORE
  STORE --> V2
  STORE --> V3
  PANELS --> STORE
  PANELS -->|/cmd_vel · /goal_pose · /initialpose · 取消| CLIENT
  CLIENT -->|/cmd_vel| RB
```

> 阶段 A/B/C 与 web 的对应关系：**建图**（A）在 2D 视图里看 `/map` 或用"从头建图"实时长图；**定位**（B）在图上点"初始位姿"发布 `/initialpose`，看粒子云收敛；**导航**（C）在图上点"导航目标"，看 `/plan`、代价地图与 Nav2 状态，全程可用遥控接管。

### 3.2 阶段 A：在线建图数据流

```
雷达 / 轮速 ─→ 小车固件 ─→ micro-ROS(UDP) ─→ agent ─→ ROS2 话题
                                                  /scan ─┐
                                                  /odom ─┼→ tf_bridge(补 TF) → slam_toolbox ─→ /map
                                                  /imu  ─┘        │                 ├→ live_map（PNG 实时预览）
                                                                  │                 └→ save_map → pgm+yaml → map_quality 体检
```

- **输入**：`/scan`（激光）、`/odom`（里程计）、`/imu`
- **处理**：`tf_bridge` 把 `/odom` 转成 `odom→base_link`，并补发 `base_link→laser_frame` 静态外参；`slam_toolbox` 做帧间扫描匹配与回环优化，输出连续的 `map→odom` 校正
- **产物**：`/map` 占据栅格；保存为 `room.pgm + room.yaml`，再由 `map_quality` 量化验收

### 3.3 阶段 B：定位数据流

```
room.yaml ─→ map_server ─┐
/scan,/odom ─→ tf_bridge ┼→ amcl 粒子滤波（用观测匹配地图）→ 发布 map→odom 位姿
                          └─────────────────────────────────┘
```

- **输入**：已保存地图、实时 `/scan` 与 `/odom`
- **处理**：`map_server` 加载栅格地图；`amcl` 用粒子滤波估计小车在地图中的位姿，发布 `map→odom` 坐标变换
- **前提**：Humble 版 AMCL 需先收到一次 `/initialpose` 初始化粒子，之后随运动收敛

### 3.4 阶段 C：到点导航数据流

```
目标点 ─→ bt_navigator(行为树调度)
            ├→ planner_server   全局路径（地图坐标系下的全局路线）
            ├→ smoother_server  路径平滑
            ├→ controller_server 局部轨迹跟踪（DWB，输出角速度/线速度）
            ├→ velocity_smoother 速度限幅与平滑
            └→ behavior_server  卡住/偏离时的恢复行为（重试、回退、旋转）
                                                          │
                                              /cmd_vel ─→ 小车底盘
```

- **输入**：定位位姿、局部/全局代价地图、目标位姿（`/navigate_to_pose`）
- **处理**：行为树串联规划 → 平滑 → 控制 → 速度平滑；局部代价地图实时融合激光与障碍膨胀层
- **输出**：`/cmd_vel` 速度指令下发小车，闭环回到阶段 B 的定位观测

### 3.5 阶段衔接关系

| 衔接 | 上游产物 | 下游消费方 |
|---|---|---|
| A → B | `room.pgm + room.yaml` | `map_server` 加载 |
| B → C | `map→odom` 定位位姿 | 规划器 / 控制器代价地图 |
| C → 车 | `/cmd_vel` | 底盘执行，运动后再被 `/scan /odom` 观测，形成闭环 |
| ROS → Web | 全部话题（`/map` `/scan` `/tf` `/plan` 代价地图 …） | `rosbridge_websocket` → 浏览器 `store.js` → 2D / 3D 视口 |
| Web → ROS | `/cmd_vel`（遥控）、`/goal_pose` 或 NavigateToPose（导航目标）、`/initialpose`（初始位姿）、取消 | 底盘 / `bt_navigator` / `amcl` |

### 3.6 前端可视化台内部数据流

浏览器端只依赖一条 WebSocket 连接；所有显示都从同一个消息缓存取数据，TF 树把各坐标系统一到 Fixed Frame。

```mermaid
flowchart LR
  subgraph SRC[数据源]
    WS["rosbridge_websocket<br/>rosbridge v2 协议（JSON）"]
    DEMO["离线演示 DemoSource<br/>同接口：subscribe / publish / callService"]
  end
  subgraph CLIENT[rosbridge.js]
    SUB["subscribe<br/>type + QoS"]
    PUB["publish<br/>advertise 一次 + publish"]
    SVC["call_service<br/>rosapi：话题列表 / 参数"]
    ACT["send_action_goal<br/>cancel_action_goal"]
    FRAG["fragment 分片重组"]
  end
  subgraph STORE[store.js]
    ONMSG["onMessage(msg, topic)"]
    MSGS["msgs[topic]<br/>最新消息（shallowReactive）"]
    META["meta[topic]<br/>频率 / 计数 / 类型"]
    TF["FrameTree<br/>viz/frames.js"]
    STATE["state<br/>odom · simTime · rtf · battery · nav"]
    REFC["引用计数订阅<br/>显示层 / 检视器 / 核心话题"]
  end
  subgraph VIZ[显示层]
    REG["registry.js<br/>显示类型 · 默认显示 · 属性 schema"]
    DISP["settings.displays<br/>enabled / topic / props / show3d"]
    R2["render2d.js<br/>2D 图层渲染"]
    R3["displays3d.js<br/>Three.js 显示对象"]
    LM["LocalOccupancyGrid<br/>从头建图（viz/localmap.js）"]
  end
  subgraph VIEW[视图]
    V2["Viewport2D<br/>平移缩放 · 工具 · HUD"]
    V3["Viewport3D<br/>相机预设 · 光照阴影 · URDF 机器人"]
    PANEL["面板<br/>Displays / 话题 / 导航 / 指标 / 遥控 / 检视"]
  end

  WS ---> SUB & FRAG
  DEMO ---> SUB
  FRAG --> ONMSG
  SUB --> ONMSG
  ONMSG --> MSGS
  ONMSG --> META
  ONMSG -->|"/tf /tf_static"| TF
  ONMSG -->|"/odom /clock /battery_state"| STATE
  ONMSG -->|"action status / feedback"| STATE
  ONMSG -->|"/scan（LaserScan 显示的话题）"| LM
  TF -->|"传感器位姿"| LM
  LM -->|"2 Hz 刷新"| MSGS
  PANEL --> DISP
  DISP -->|syncDisplayTopics| REFC
  REFC --> SUB
  DISP --> R2
  DISP --> R3
  MSGS --> R2
  MSGS --> R3
  TF --> R2
  TF --> R3
  STATE --> R2
  R2 --> V2
  R3 --> V3
  STATE --> PANEL
  MSGS -->|检视器 JSON| PANEL
  PANEL -->|遥控 / 导航 / 初始位姿| PUB
  PANEL -->|导航目标（动作方式）| ACT
  V2 -->|点击设位姿 / 目标| PUB
  PANEL -->|切换连接 / 刷新话题| SVC
  PUB --> WS
  SVC --> WS
  ACT --> WS
  PUB --> DEMO
```

各显示类型的订阅 QoS 与 2D / 3D 支持情况见 [`web/README.md`](web/README.md)“支持的消息类型”。

### 3.7 遥控与导航控制流

```mermaid
sequenceDiagram
  autonumber
  participant U as 用户
  participant V as 遥控面板 / 键盘
  participant S as store.js
  participant C as rosbridge.js
  participant R as rosbridge
  participant D as 底盘（实车 micro-ROS / Gazebo diff_drive）

  U->>V: 按住方向键（或 W/S/A/D）
  V->>S: drive(v, w)，每 100 ms
  S->>C: publish('/cmd_vel', Twist)
  C->>R: advertise（仅首次）+ publish
  R->>D: /cmd_vel（RELIABLE）
  D-->>R: /odom · /scan · /tf
  R-->>C: publish op
  C->>S: onMessage → state.odom / 激光 / TF
  S-->>V: 指标与视图更新（机器人模型随 TF 移动）
  U->>V: 松开 / 空格 / 窗口失焦
  V->>S: stop() → Twist(0, 0)
```

```mermaid
sequenceDiagram
  autonumber
  participant U as 用户
  participant V as 2D 视口 / 导航面板
  participant S as store.js
  participant R as rosbridge
  participant N as Nav2 bt_navigator
  participant P as planner → smoother → controller → velocity_smoother

  U->>V: 选择"导航目标"，在地图上点击并拖拽定向
  V->>S: sendNavGoal({x, y, yaw})
  alt 下发方式 = /goal_pose 话题
    S->>R: publish('/goal_pose', PoseStamped, frame=Fixed Frame)
    R->>N: bt_navigator 订阅 /goal_pose
  else 下发方式 = NavigateToPose 动作
    S->>R: send_action_goal（失败自动回退到话题）
  end
  N->>P: 规划 → 平滑 → 跟踪 → 速度平滑
  P->>R: /plan · /local_plan · /cmd_vel
  N->>R: /navigate_to_pose/_action/status · feedback
  R-->>S: 状态（已接受 / 执行中 / 已到达…）· 剩余距离 · ETA
  S-->>V: 状态徽标 + 路径 / 代价地图叠加层
  U->>V: 取消
  S->>R: cancel_action_goal + /navigate_to_pose/_cancel (GoalID)
```

初始位姿：在 2D 视图选"初始位姿"点击拖拽 → `publish('/initialpose', PoseWithCovarianceStamped)` → `amcl` 重新撒粒子 → `/particlecloud` 与 `/amcl_pose` 更新。

### 3.8 从头建图（浏览器端实时地图）

`/map` 是锁存话题，页面一连上就会显示 slam_toolbox 已累计的完整地图。"从头建图"改为在浏览器里用激光实时构建显示用的地图（只影响显示，不改变 slam_toolbox）。

```mermaid
flowchart TD
  B["点击 从头建图<br/>startLocalMap()"] --> G["新建 LocalOccupancyGrid<br/>0.05 m 栅格 · 40 m × 40 m<br/>以当前机器人位置为中心"]
  G --> SRC["mapState.source = local"]
  SCAN["/scan（或 LaserScan 显示<br/>配置的话题，如 /scan_clean）"] --> POSE["传感器位姿 = TF(laser_frame → map)<br/>TF 不可用时用 /odom + 0.17 m 偏移近似"]
  POSE --> FILT{"过滤"}
  FILT -->|"距离低于最小距离（默认 0.25 m）<br/>通常是打到了车身"| DROP["忽略"]
  FILT -->|"距离达到 range_max（无回波）"| DROP
  FILT -->|有效| RAY["Bresenham 栅格射线"]
  RAY -->|"沿途格子 −0.4"| LO["log-odds 累积（钳位 ±4）"]
  RAY -->|"终点格子 +0.85"| LO
  LO -->|"高于 1.2（至少 2 次命中）"| OCC["障碍 100"]
  LO -->|"低于 −0.4"| FREE["空闲 0"]
  LO -->|其它| UNK["未知 −1（透明显示）"]
  OCC & FREE & UNK --> MSG["OccupancyGrid 消息<br/>每 500 ms 刷新"]
  MSG --> V2["2D 地图图层"]
  MSG --> V3["3D 贴图平面 + 挤出墙体"]
  C["点击 清空"] -->|reset| G
  S["点击 显示服务器地图"] -->|source = server| M["msgs['/map']<br/>slam_toolbox / map_server"]
```

### 3.9 连接与数据源

```mermaid
flowchart TD
  START["页面加载<br/>settings（localStorage）"] --> SRC{"settings.source"}
  SRC -->|demo| DEMO["离线演示 DemoSource<br/>6×5 m 房间 · 360 线激光 · 导航跟随<br/>发布 /map /scan /odom /tf /tf_static<br/>/plan /particlecloud /amcl_pose /joint_states …"]
  SRC -->|ros| ROS["RosbridgeClient<br/>connect() → 自动重连（0.5 s 起，指数退避至 8 s）"]
  MODE["物理世界 / 仿真世界<br/>各保存一个 rosbridge 地址"] -->|"urls[mode]"| ROS
  ROS -->|"ws://localhost:9090"| TUN["SSH 隧道 tunnel.py<br/>凭据取自环境变量"]
  TUN --> RB["rosbridge_websocket（远端）"]
  ROS -->|"ws://上位机IP:9090"| RB
  DEMO --> CONN["status = connected"]
  RB --> CONN
  CONN --> SUBS["订阅核心话题<br/>/odom /tf /tf_static /clock /battery_state<br/>/joint_states /navigate_to_pose/_action/*"]
  CONN --> DISP["按显示列表订阅（引用计数）"]
  CONN --> API["rosapi：话题列表 / /robot_description<br/>失败时仅显示已订阅话题，URDF 用内置副本"]
  SUBS & DISP & API --> STORE["store.js"]
```

### 3.10 消息类型与显示的对应

```mermaid
flowchart LR
  subgraph MSG[话题消息]
    M1["nav_msgs/OccupancyGrid"]
    M2["nav_msgs/Path"]
    M3["sensor_msgs/LaserScan"]
    M4["geometry_msgs/PoseArray"]
    M5["geometry_msgs/PoseWithCovarianceStamped"]
    M6["geometry_msgs/PoseStamped"]
    M7["tf2_msgs/TFMessage"]
    M8["visualization_msgs/Marker<br/>MarkerArray"]
    M9["sensor_msgs/PointCloud2"]
    M10["sensor_msgs/Image"]
    M11["nav_msgs/Odometry · GridCells<br/>sensor_msgs/Range · PolygonStamped"]
    M12["其它类型"]
  end
  subgraph D2[2D 视图]
    A1["地图 / 代价地图贴图"]
    A2["路径折线"]
    A3["激光点 / 射线"]
    A4["粒子点 / 箭头"]
    A5["位姿箭头 + 协方差椭圆"]
    A6["TF 坐标轴 / 帧名"]
    A7["箭头 / 立方体 / 球 / 圆柱 / 折线 / 点"]
    A8["点云"]
    A9["图像画中画"]
    A10["轨迹 / 栅格 / 测距弧 / 多边形"]
    A11["消息检视器（JSON）"]
  end
  subgraph D3[3D 世界]
    B1["贴图平面 + 挤出墙体"]
    B2["贴地带状路径"]
    B3["点 / 射线"]
    B4["点云粒子"]
    B5["箭头 + 椭圆"]
    B6["坐标轴"]
    B7["几何体 / 箭头 / 线 / 点"]
    B8["点云"]
  end
  M1 --> A1 --> B1
  M2 --> A2 --> B2
  M3 --> A3 --> B3
  M4 --> A4 --> B4
  M5 --> A5 --> B5
  M6 --> A5 --> B5
  M7 --> A6 --> B6
  M8 --> A7 --> B7
  M9 --> A8 --> B8
  M10 --> A9
  M11 --> A10
  M12 --> A11
```

### 3.11 验证与自检流程

```mermaid
flowchart LR
  UT["npm test<br/>Node 单元测试<br/>几何 · TF · 配色 · 栅格预处理<br/>实时地图 · 点云解码 · 机器人模型"]
  BUILD["npm run build<br/>生产构建"]
  SMOKE["tools/smoke-test.ps1<br/>无头 Edge 打开 ?debug=1"]
  FAKE["tools/fake_rosbridge.py<br/>无 ROS 时模拟 rosbridge"]
  REPORT["debugReport.js<br/>连接状态 · 话题频率 · TF 链<br/>2D 像素分类 · WebGL 统计"]
  P1["导航目标链路<br/>下发 → 路径 → 执行中"]
  P2["遥控按钮链路<br/>按钮可用 → /cmd_vel → 位移"]
  P3["地图方向探针<br/>已知障碍 / 空闲坐标取色"]
  P4["从头建图探针<br/>激光长出墙体"]
  SHOT["tools/analyze-shot.py<br/>截图颜色分类统计"]
  UT --> BUILD --> SMOKE
  FAKE -->|ROS 模式 -RosUrl| SMOKE
  SMOKE --> REPORT
  REPORT --> P1 & P2 & P3 & P4
  SMOKE -->|-Shot| SHOT
```

### 3.12 仿真世界建模与启动（网页端）

网页通过 rosbridge 调用 ROS 主机上的 `sim_manager` 节点，把"配置链接 → 地图建模 → 设起点 → 启停仿真"全部搬到前端。

```mermaid
flowchart TD
  A["网页 · 仿真世界面板<br/>① 配置仿真 rosbridge 链接"] --> B["以仿真地址连接 rosbridge"]
  B --> C["② 选择地图来源<br/>当前显示的地图 / 实时构建的地图<br/>ROS 主机上的 pgm / 指定话题"]
  C --> D["gridToSimRequest<br/>裁剪到已观测区域 · int8 base64"]
  D -->|"call_service /sim_manager/build_world"| E["sim_manager（ROS 主机）<br/>sim_build.build_world"]
  E --> F["web_sim.pgm + web_sim.yaml<br/>供 map_server / AMCL / Nav2"]
  E --> G["web_sim.world<br/>Gazebo SDF 墙体（矩形分解）"]
  F --> H["③ 地图上点选起点 → 启动仿真"]
  G --> H
  H -->|"/sim_manager/start"| I["ros2 launch maturo_map sim.launch.py<br/>gzserver + URDF 小车 + 定位 + Nav2"]
  I --> J["网页订阅 /map /scan /tf /plan<br/>2D / 3D 视图显示仿真世界"]
  J --> K["遥控 · 导航目标 · 初始位姿<br/>停止仿真（/sim_manager/stop）"]
```

## 四、仓库目录结构

```
ros2-ws/
├── README.md                         # 本文件
├── .gitignore                        # 排除 build/install/log/缓存/备份
└── src/
    ├── maturo_slam/                  # 早期独立 SLAM 建图包
    │   ├── maturo_slam/
    │   │   ├── odom_tf_bridge.py    # /odom -> TF: odom→base_link
    │   │   ├── live_map_view.py     # /map -> PNG 实时出图
    │   │   └── save_map.py          # /map -> pgm+yaml
    │   ├── launch/slam.launch.py
    │   └── config/slam_toolbox.yaml
    └── maturo_map/                   # 完整建图 + 导航工具链（主用包）
        ├── maturo_map/
        │   ├── tf_bridge.py          # /odom -> TF，并补 base_link→laser_frame
        │   ├── live_map.py           # /map -> PNG，附 .json 统计
        │   ├── save_map.py           # 保存标准占据栅格地图
        │   ├── map_quality.py        # 地图体检：覆盖率/拖影/墙厚/发散
        │   ├── explore.py            # 前沿自主探索
        │   ├── sim_world.py          # 离线模拟房间
        │   └── launch_helpers.py    # 建图 launch 共用节点装配
        ├── launch/
        │   ├── map.launch.py             # 实车建图
        │   ├── selftest.launch.py        # 离线自检
        │   ├── nav_localization.launch.py # 定位基线（不下发速度）
        │   └── nav.launch.py             # 完整到点导航
        ├── config/
        │   ├── slam.yaml              # slam_toolbox 参数
        │   ├── slam_toolbox.yaml      # （slam 包参数）
        │   ├── map.rviz               # RViz 视图配置
        │   └── fastdds_eth0.xml       # Fast DDS 仅绑 eth0（备用）
        └── tools/
            ├── fix_dds_transport.sh   # 修 WSL UDP 大包丢失（需 root）
            └── run_map.sh             # 日常建图入口，自带预检
web/                                  # 前端可视化台（Web 版 RViz / Gazebo，详见 web/README.md）
├── src/                              # Vue 3 + Three.js：2D/3D 视口、Displays、话题浏览器、导航与遥控
├── tunnel.py                         # rosbridge SSH 隧道（密码通过环境变量 ROSBRIDGE_PASSWORD 提供）
└── tools/                            # 无头浏览器冒烟测试与截图分析
```

## 五、依赖与环境准备

### 5.1 ROS 2 与系统依赖

```bash
# ROS 2 Humble 已安装前提下，安装功能包依赖
sudo apt update
sudo apt install -y ros-humble-slam-toolbox \
  ros-humble-nav2-bringup ros-humble-nav2-amcl ros-humble-nav2-map-server \
  ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
  python3-matplotlib python3-numpy
```

### 5.2 必需的环境变量

每个运行 ROS 节点的终端都先 source 并设置：

```bash
source /opt/ros/humble/setup.bash
source ~/maturo_ws/install/setup.bash

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# 如启用 eth0 限定的 DDS 配置（见 5.3），再加上：
# export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds_eth0.xml
```

### 5.3 网络 / DDS 注意事项

- WSL mirrored 模式下回环对超过 MTU 的 UDP 大包会直接丢弃，而一帧激光约 1.5 KB 正好踩线。先用 `tools/fix_dds_transport.sh` 降低 `lo` MTU 并验证大包回环：

  ```bash
  sudo bash src/maturo_map/tools/fix_dds_transport.sh
  # 若需要顺带重建 micro-ROS agent 为 Humble 镜像并限定 eth0：
  sudo bash src/maturo_map/tools/fix_dds_transport.sh --agent
  ```

- `config/fastdds_eth0.xml` 是备用方案：把白名单地址改成本机 eth0 IP，再导出 `FASTRTPS_DEFAULT_PROFILES_FILE`。

## 六、编译

```bash
mkdir -p ~/maturo_ws/src
# 将本仓库 src 下的两个包放入 ~/maturo_ws/src/
cd ~/maturo_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select maturo_slam maturo_map
source install/setup.bash
```

> `--symlink-install` 保留：改 `config/*.yaml` 后无需重新编译即可生效。

## 七、快速上手

### 7.1 离线自检（不接车，先验证软件链路）

```bash
ros2 launch maturo_map selftest.launch.py
```

模拟车在 6×5 m 房间绕一圈（约 30–45 s），实时地图输出到 `~/maps/live_map.png`。自检通过后存图并体检：

```bash
ros2 run maturo_map save_map ~/maps/selftest
ros2 run maturo_map map_quality ~/maps/selftest.pgm
```

判据：已知区域 >15%、占用/已知 <30%、墙厚中位数 1–6 px、内容包围盒不炸开，结论 `PASS`。**自检不 PASS 就不要上实车**，问题在软件链路而非车上。

### 7.2 实车建图（SLAM）

先把车放平、雷达前方无遮挡，确认小车开机、micro-ROS agent 在跑，然后：

```bash
bash src/maturo_map/tools/run_map.sh
# 可选：开启前沿自主探索
bash src/maturo_map/tools/run_map.sh explore:=true
# 可选：指定雷达高度 / 预览图路径
bash src/maturo_map/tools/run_map.sh laser_z:=0.12 png:=$HOME/maps/live_map.png
```

`run_map.sh` 会先预检 `/scan` 能否解码、`/odom` 是否有数据，再拉起 `tf_bridge + slam_toolbox + live_map`。

遥控建议：线速度 0.10–0.15 m/s、角速度 ≤0.3 rad/s；沿墙绕一圈 → 回原点确认闭合 → 再靠近中间障碍物；转弯尽量停稳再转，纯旋转时扫描匹配最不稳。

### 7.3 保存地图与体检

```bash
ros2 run maturo_map save_map ~/maps/room      # 生成 room.pgm + room.yaml
ros2 run maturo_map map_quality ~/maps/room.pgm
```

### 7.4 定位基线（只定位，不下发速度）

```bash
ros2 launch maturo_map nav_localization.launch.py \
  map:=/home/dev/maps/room.yaml \
  params_file:=/home/dev/maps/nav2_params.yaml
```

该链路包含 `tf_bridge + map_server + amcl + 定位 lifecycle_manager`。Humble 版 AMCL 需要收到一次 `/initialpose` 才初始化粒子；可在 RViz 里点 `2D Pose Estimate`，或用客户端发布初始位姿。

### 7.5 到点导航

```bash
ros2 launch maturo_map nav.launch.py \
  map:=/home/dev/maps/room.yaml \
  params_file:=/home/dev/maps/nav2_params.yaml
```

启动后通过 Nav2 的 `NavigateToPose` 动作（RViz `Nav2 Goal` 或客户端）下发目标点。导航节点：`planner_server`、`controller_server`、`behavior_server`、`bt_navigator`、`smoother_server`、`velocity_smoother`。

> 地图 yaml 与 Nav2 参数文件位于运行机 `/home/dev/maps/`（不在本仓库），上线前需准备好并在 launch 中通过 `map` / `params_file` 指定。

## 八、坐标系与 TF 链

小车不发 TF，整条 TF 链由上位机构建：

```
map ──(slam_toolbox 建图 / AMCL 定位 发布)──> odom ──(tf_bridge 订阅 /odom 发布)──> base_link
                                                                                    │
                                                          (static TF, laser_z 外参)  ↓
                                                                               laser_frame
```

| TF 变换 | 发布方 | 数据来源 |
|---|---|---|
| `map → odom` | slam_toolbox（建图）/ AMCL（定位） | 扫描匹配 + 图优化 / 粒子滤波 |
| `odom → base_link` | `tf_bridge`（slam 包为 `odom_tf_bridge`） | 订阅 `/odom` 的位姿，沿用 `/odom` 自带时间戳 |
| `base_link → laser_frame` | 静态 TF（`tf_bridge` / `static_transform_publisher`） | 雷达安装外参 `laser_x/y/z/yaw` |

> `/scan` 的 `frame_id` 即为 `laser_frame`，静态 TF 的 child frame 必须与之保持一致。

## 九、话题与节点对照

### 9.1 话题

| 话题 | 类型 | 方向 | QoS | 说明 |
|---|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 车 → 上位机 | RELIABLE | 激光测距，约 330+ 点/帧 |
| `/odom` | `nav_msgs/Odometry` | 车 → 上位机 | RELIABLE | 轮式里程计位姿 |
| `/imu` | IMU 消息 | 车 → 上位机 | BEST_EFFORT | 惯性测量 |
| `/battery_state` | 电池消息 | 车 → 上位机 | BEST_EFFORT | 电量/温度 |
| `/ultrasonic` | 超声消息 | 车 → 上位机 | BEST_EFFORT | 近距离避障参考 |
| `/cmd_vel` | `geometry_msgs/Twist` | 上位机 → 车 | RELIABLE(depth 10) | 速度指令；用 BEST_EFFORT 会被固件丢弃 |
| `/map` | `nav_msgs/OccupancyGrid` | 上位机 | — | 占据栅格地图 |
| `/scan_clean` | `sensor_msgs/LaserScan` | 上位机 | — | 清洗后的扫描（滤除 0 值/非有限/超近距点） |

> `/scan_clean` 由 `scan_filter` 节点产出（`/scan` → 置 `inf` → `/scan_clean`）；slam_toolbox、AMCL、代价地图统一订阅它，缺这个节点 SLAM 不会出图。

### 9.2 节点

| 阶段 | 节点 | 可执行 / 包 |
|---|---|---|
| 建图 | `scan_filter` | `maturo_map.scan_filter`（`/scan` → `/scan_clean`，坏点置 `inf`；`map.launch.py` / `selftest.launch.py` 默认启动，可 `scan_filter:=false` 关闭） |
| 建图 | `tf_bridge` | `maturo_map.tf_bridge` |
| 建图 | `slam_toolbox` | `async_slam_toolbox_node`（slam_toolbox） |
| 建图 | `live_map` | `maturo_map.live_map` |
| 建图（可选） | `explore` | `maturo_map.explore` |
| 定位 | `map_server` | `nav2_map_server` |
| 定位 | `amcl` | `nav2_amcl` |
| 定位/导航 | `lifecycle_manager_localization` | `nav2_lifecycle_manager` |
| 导航 | `planner_server` | `nav2_planner` |
| 导航 | `controller_server` | `nav2_controller` |
| 导航 | `behavior_server` | `nav2_behaviors` |
| 导航 | `bt_navigator` | `nav2_bt_navigator` |
| 导航 | `smoother_server` | `nav2_smoother` |
| 导航 | `velocity_smoother` | `nav2_velocity_smoother` |

## 十、主要可调参数

### 10.1 SLAM（`config/slam.yaml` / `slam_toolbox.yaml`）

| 参数 | 默认 | 作用 |
|---|---|---|
| `resolution` | 0.05 | 栅格分辨率（米/格） |
| `max_laser_range` | 8.0 | 雷达有效最大量程 |
| `minimum_travel_distance` | 0.15 | 前进多少米处理一帧 |
| `minimum_travel_heading` | 0.15 | 转角多少弧度处理一帧 |
| `correlation_search_space_dimension` | 0.4 | 扫描匹配搜索窗 |
| `link_match_minimum_response_fine` | 0.1 | 帧间匹配响应门限 |
| `map_update_interval` | 2.0 | `/map` 发布周期（秒） |

> 历史踩坑：过度收紧匹配门限（搜索窗、响应门限、行进/转角阈值过小）会触发 slam_toolbox `unable to get pointer in probability search` 致命错误并退出；出问题时回退到上述 legacy 量级。

### 10.2 AMCL / 控制器（`nav2_params.yaml`）

| 段 | 关键参数 | 取值参考 |
|---|---|---|
| amcl | `max_particles` / `min_particles` | 2000 / 500 |
| amcl | `laser_max_range` / `laser_min_range` | 4.0 / 0.12 |
| amcl | `scan_topic` | `/scan_clean` |
| controller | `max_vel_x` / `max_vel_theta` | 0.10 / 0.30 |
| costmap | `robot_radius` / `inflation_radius` | 0.18 / 0.40 |

## 十一、常见故障对照

| 症状 | 可能原因 | 处理 |
|---|---|---|
| `/scan` 读不到，报 buffer / message lost | UDP 大包被 WSL 丢弃 | 跑 `fix_dds_transport.sh`；必要时换 eth0 DDS 配置 |
| 有 `/scan` 但地图不动 | TF 未通 | `ros2 run tf2_ros tf2_echo odom base_link` 检查 |
| 地图墙线变厚、双层、错位 | 位姿漂移 / 雷达外参错 | 降速；核对 `laser_z`；检查轮径轮距标定 |
| 地图整体炸开、包围盒过大 | 里程计打滑 | 进一步降速；检查地面打滑与轮式标定 |
| AMCL 一直提示请设置初始位姿 | 未收到 `/initialpose` | RViz 点 `2D Pose Estimate` 或发初始位姿 |
| publisher 名为 `_CREATED_BY_BARE_DDS_APP_` | agent 镜像版本不匹配 | 换 `microros/micro-ros-agent:humble` |
| 原地转弯地图撕裂 | 纯旋转匹配不稳 | 角速度降到 0.3 rad/s 以下，转弯停稳再转 |

## 十二、已知限制

1. 雷达安装外参（x/y 偏移、俯仰/偏航）未实车标定，低矮物体与边角易漏检。
2. 瓷砖地面打滑，轮式里程计与 IMU 未做融合标定，长距离累积误差会导致轮廓错位。
3. 深色、镂空、镜面、吸光材质（纸箱、镂空层架、光滑柜门、深色箱体）单线雷达回波弱，需多角度近距离补扫。
4. 摄像头状态为 `ESP_FAIL`，本仓库不使用摄像头。
5. 建图阶段不要同时启动 AMCL：两者都会发布 `map→odom`，TF 树会冲突。

## 十三、包内详细文档

- SLAM 建图包：[`src/maturo_slam/README.md`](src/maturo_slam/README.md)
- 建图 + 导航工具链：[`src/maturo_map/README.md`](src/maturo_map/README.md)

## 十四、前端可视化台（Web 版 RViz / Gazebo）

`web/` 是一个浏览器端的可视化与控制台，通过 rosbridge（WebSocket）对接 ROS 2：2D 视图提供 RViz 风格的地图 / 代价地图 / 激光 / 路径 / 粒子 / TF 显示，3D 视图提供 Gazebo 风格的世界与 URDF 机器人模型，并支持点击设初始位姿 / 导航目标、键盘与按钮遥控、话题浏览与消息检视。没有 ROS 时可用内置的离线演示体验全部功能。

```bash
cd web && npm install && npm run dev      # 默认离线演示；在页面"连接设置"中切换到 rosbridge
ros2 launch maturo_map web.launch.py      # ROS 端：rosbridge + 仿真管理节点（首次先 colcon build）；建模 / 启停仿真都在网页里完成
```

实际运行效果（`web/tools/fake_rosbridge.py` 提供仿真数据源，2D 视图 / 3D 世界）：

| 2D 地图视图 | 3D 世界视图 |
|---|---|
| ![2D 地图](docs/screenshots/web-ui-2d-map.png) | ![3D 世界](docs/screenshots/web-ui-3d-world.png) |

详细说明见 [`web/README.md`](web/README.md)。
