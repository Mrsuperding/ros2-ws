# Maturo 可视化台（Web 版 RViz / Gazebo）

基于 Vue 3 + Vite + Three.js 的浏览器端可视化与控制台，通过 rosbridge（WebSocket）对接 ROS 2，把 **RViz 的 2D 显示能力**、**Gazebo 的 3D 世界**、**导航/遥控交互**和**通用话题可视化**集中在一个页面里。没有 ROS 时可使用内置的**离线演示**体验全部功能。

整体流程图（端到端总图、前端数据流、控制流、从头建图、连接与数据源、自检流程）见根目录 [README.md 第三节](../README.md#三整体流程与数据流流程图)。

## 功能概览

| 模块 | 能力 |
|---|---|
| RViz 式 2D 视图 | 地图、全局/局部代价地图（RViz costmap 配色）、激光点/射线、全局/局部路径、AMCL 粒子云、AMCL 位姿（含协方差椭圆）、目标/初始位姿箭头、TF 坐标轴与帧名、里程计轨迹、超声测距弧、多边形、栅格单元、Marker、点云、图像画中画 |
| Gazebo 式 3D 世界 | 天空渐变与地平线雾效、带阴影的太阳光、地面网格、地图贴图平面 + 挤出墙体、从 URDF 构建的机器人模型（轮子随速度转动）、激光点/射线、贴地带状路径、代价地图贴图、粒子、TF 坐标轴、Marker、点云；相机自由/俯视/跟随 |
| 交互工具 | 点击设初始位姿（`/initialpose`）、点击拖拽设导航目标（`/goal_pose` 或 `NavigateToPose` 动作）、取消导航、Nav2 动作状态与反馈（剩余距离/预计时间/恢复次数）、按钮与键盘（WASD/方向键，空格急停）遥控 |
| 通用可视化 | 话题浏览器（rosapi 拉取全部话题与类型，一键"显示"或"检视"）、按消息类型自动选择显示方式、Displays 面板（开关/改话题/调属性/排序/增删）、消息检视器（截断 JSON）、连接设置 |
| 连接管理 | 离线演示 / rosbridge；仿真世界与物理世界各保存一个地址；自动重连；连接状态与错误提示 |
| 仿真世界管理 | 配置仿真 rosbridge 链接；用当前地图（含前端实时构建的地图）或 ROS 主机上的地图文件生成 Gazebo 世界；在地图上点选小车起点；启动 / 停止仿真，查看运行状态与日志（需 ROS 侧运行 `sim_manager`） |

## 快速开始

```bash
cd web
npm install
npm run dev          # 默认 http://localhost:5173
```

打开页面后默认进入**离线演示**：一个与 `sim_world.py` 相同的 6×5 m 房间，机器人原地发布地图、代价地图、激光、TF、粒子等数据；在地图上点击"导航目标"即可看到规划路径与机器人运动。

### 连接到 ROS 2（rosbridge）

ROS 端启动 rosbridge（需包含 rosapi，默认 launch 已带）：

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
```

如需使用"仿真世界"面板（建模、启动 / 停止仿真），改用下面这一条命令，它会同时启动 rosbridge 和仿真管理节点：

```bash
ros2 launch maturo_map web.launch.py          # 首次使用前先 colcon build --packages-select maturo_map
```

在页面右上角点击连接状态 → 选择"ROS rosbridge" → 填写地址 → 连接。

- 仿真世界：一般填 `ws://localhost:9090`（WSL 中运行时用 WSL 的 IP）。
- 物理世界：填上位机地址，如 `ws://192.168.1.8:9090`。
- 顶部的"物理世界 / 仿真世界"切换的就是这两个地址。
- 公司网络禁止直连 9090 时，先用 SSH 隧道转发：

  ```bash
  export ROSBRIDGE_HOST=10.83.15.209 ROSBRIDGE_USER=root ROSBRIDGE_PASSWORD=xxxx
  python tunnel.py            # 本地 127.0.0.1:9090 -> 远端 9090
  ```

  密码只从环境变量读取，不要写进仓库。

## 界面与操作

### 顶部栏

- 连接状态徽标：点击打开连接设置（数据源、地址、连接/断开、错误信息）。
- 物理世界 / 仿真世界：切换 rosbridge 地址（已连接时自动重连）。
- Fixed Frame：固定坐标系（默认 `map`；若尚无 `map→odom`，自动退回 `odom` 并在视口左上角提示）。
- 2D 地图 / 3D 世界：切换视口。

### 2D 视口

- 默认显示集与仓库自带的 `config/map.rviz` 一致：网格、地图、激光点、机器人。代价地图、AMCL 粒子云、AMCL 位姿、TF 坐标轴默认关闭，避免地图被大片渐变色、粒子和多个坐标轴盖住。
- 底部"叠加层"快捷开关可一键显示 / 隐藏代价地图、粒子、TF、激光；更细的控制在左侧 Displays 面板。
- **从头建图**：`/map` 是锁存话题，页面一连上就会显示 slam_toolbox 已累计的完整地图。点击"从头建图"后视图清空，改为在浏览器里用激光实时构建地图（沿射线标记空闲格、命中处标记障碍格），机器人走到哪地图就长到哪，左上角显示已融合的激光帧数；"清空"重新开始，"显示服务器地图"切回 `/map`。该模式只影响网页显示，不改变 slam_toolbox 自身的地图；3D 世界会同步显示实时构建的地图。
  - 实时建图使用"LaserScan"显示所配置的话题（默认 `/scan`；把它改成清洗后的 `/scan_clean` 也会跟随）。
  - 小于"实时建图最小距离"（Displays 中 Map 的属性，默认 0.25 m）的命中会被忽略，避免雷达打到车身后在地图上留下黑点；达到最大量程的无回波射线也会被忽略；一个格子需要被命中两次才判定为障碍。
- 拖拽平移、滚轮缩放（以鼠标为中心）、双击或"适配"按钮适配地图（实时建图模式下按已观测区域取景）、"跟随"按钮让视角跟随机器人。
- 工具"初始位姿"/"导航目标"激活后：单击设置位置（朝向为 0），按住拖拽指定朝向，松开即发布；`Esc` 退出工具。
- 左上角显示当前固定坐标系，左下角为比例尺，右下角为鼠标处世界坐标。

### 3D 视口

- 左键旋转、右键平移、滚轮缩放；"俯视"为 Gazebo 顶视图（屏幕上方为 +y），"跟随"让相机跟随机器人。
- 默认是干净的 Gazebo 风格世界：地图贴图与挤出墙体、地面网格、机器人、路径与目标箭头。激光点、粒子云、代价地图、TF、点云等 RViz 叠加层默认**不**进入 3D；点击工具栏"RViz 叠加层"可一键打开，或在 Displays 面板用每项的"3D"复选框单独控制。
- 首次收到地图时自动把视角对准地图中心（手动移动过相机后不再自动调整）。
- Displays 中 Map 的属性可开关"3D 挤出墙体"与墙体高度；挤出前会自动补墙线缺口、去孤立噪点，真实 SLAM 地图的墙体也是整齐的。

### 仿真世界面板（右侧"仿真"标签页）

前端本身不运行 Gazebo，它通过 rosbridge 调用 ROS 主机上的 `sim_manager` 节点完成建模与启停。ROS 主机上只需启动一次（rosbridge 一并启动）：

```bash
ros2 launch maturo_map web.launch.py          # 参数：port:=9090 maps_dir:=~/maps params_file:=~/maps/nav2_params.yaml
```

面板分三步：

1. **仿真世界链接**：填写仿真 / 实车两个 rosbridge 地址，点击"连接仿真世界"即以仿真地址连接。
2. **仿真世界建模**：选择地图来源——"当前显示的地图"（`/map` 或"从头建图"实时构建的地图，前端会裁剪到已观测区域并压缩后上传）、"ROS 主机上的地图文件"（pgm 路径）或"从话题读取"；设置墙高、最小墙段和输出名，点击"生成仿真世界"。ROS 侧会写出三份文件（默认在 `~/maps/web_sim.*`）：`.pgm` + `.yaml`（供 map_server / AMCL / Nav2 使用）和 `.world`（Gazebo SDF，墙体由地图占据像素矩形分解而来）。
3. **起点与启动**：输入或"在地图上点选起点"（点击定位、拖拽定向），指定 Nav2 参数文件，点击"启动仿真"（等价于 `ros2 launch maturo_map sim.launch.py map:=... world:=... x:=... y:=... yaw:=...`）；"停止仿真"会结束整组进程。面板每 3 秒刷新一次运行状态，底部有调用记录。

注意：面板里的文件路径都是 **ROS 主机上的路径**；服务无响应时说明 `sim_manager` 未运行。

### Displays 面板（左侧）

与 RViz 的 Displays 树对应：每个显示可开关、修改话题（输入框带已知话题补全，并显示该话题频率）、展开 ⚙ 编辑属性（颜色、透明度、样式、线宽等）、上移/下移、删除；顶部下拉可添加任意类型的显示，"重置"恢复默认列表。显示列表与属性会保存在浏览器本地。

### 右侧标签页

- **话题**：ROS 图中的全部话题（名称、类型、频率）。已知类型显示"显示"按钮（按类型创建显示），任何话题都可"检视"。
- **导航**：初始位姿 / 导航目标 / 取消按钮，Nav2 状态与反馈；"下发方式"可切换 `/goal_pose` 话题或 `NavigateToPose` 动作。
- **指标**：位姿、速度、最近障碍、激光点数、电量、电压、仿真时间、实时率。
- **遥控**：线/角速度滑杆，按住即走的方向键，急停；键盘 W/S 前后、A/D 转向（或方向键），空格急停，窗口失焦自动停车。离线演示下遥控驱动的是内置仿真小车，面板会有黄色提示；控制真实小车请先连接 rosbridge。
- **检视**：钉住若干话题查看最新消息（长数组截断显示），可复制。

## 支持的消息类型

| 类型 | 显示 | 2D | 3D | 默认话题 |
|---|---|---|---|---|
| `nav_msgs/OccupancyGrid` | 地图 / 代价地图 | ✓ | ✓ | `/map`、`/global_costmap/costmap`、`/local_costmap/costmap` |
| `nav_msgs/GridCells` | 栅格单元 | ✓ | | |
| `nav_msgs/Path` | 路径 | ✓ | ✓ | `/plan`、`/local_plan` |
| `nav_msgs/Odometry` | 里程计轨迹 | ✓ | | |
| `sensor_msgs/LaserScan` | 激光点 / 射线 | ✓ | ✓ | `/scan` |
| `sensor_msgs/PointCloud2` | 点云 | ✓ | ✓ | |
| `sensor_msgs/Image` | 图像画中画（mono8 / rgb8 / bgr8 / rgba8 / bgra8） | ✓ | | |
| `sensor_msgs/Range` | 测距弧 | ✓ | | |
| `geometry_msgs/PoseArray` | 粒子云 | ✓ | ✓ | `/particlecloud` |
| `geometry_msgs/PoseStamped` | 位姿箭头 | ✓ | ✓ | `/goal_pose` |
| `geometry_msgs/PoseWithCovarianceStamped` | 位姿 + 协方差椭圆 | ✓ | ✓ | `/amcl_pose`、`/initialpose` |
| `geometry_msgs/PolygonStamped` | 多边形 | ✓ | | |
| `tf2_msgs/TFMessage` | TF 坐标轴与帧名 | ✓ | ✓ | `/tf`、`/tf_static` |
| `visualization_msgs/Marker[Array]` | 箭头/立方体/球/圆柱/折线/点 | ✓ | ✓ | |
| 其它类型 | 消息检视器（JSON） | | | |

订阅 QoS 按类型自动选择：地图 / 代价地图 / `/tf_static` 使用 transient_local + reliable，激光 / 点云 / 图像使用 best_effort；rosbridge 不可用时相应显示保持空白。

## URL 参数

| 参数 | 说明 |
|---|---|
| `?view=2d` / `?view=3d` | 初始视口 |
| `?source=demo` / `?source=ros` | 初始数据源 |
| `?url=ws://host:9090` | 覆盖当前模式的 rosbridge 地址 |
| `?connect=0` | 不自动连接 |
| `?debug=1` | 自检模式：运行 5 s 后把报告写入 `<script id="debug-report">`，随后自动下发导航目标、模拟遥控按钮，验证整条链路；不保存设置 |

## 开发与自检

```bash
npm test        # 纯逻辑单元测试（几何、TF、配色、演示房间、注册表、点云解码）
npm run build   # 生产构建到 dist/
```

无头浏览器冒烟测试（需要先启动开发服务器，输出到 `web/.smoke/`）：

```powershell
npm run dev -- --port 5180
pwsh -ExecutionPolicy Bypass -File web/tools/smoke-test.ps1 -Port 5180 -Shot
```

脚本用无头 Edge 打开 `?debug=1` 页面，抓取自检报告（连接状态、话题频率、TF 链、2D 渲染像素分类、WebGL 统计、导航目标链路、遥控按钮是否可用并使机器人运动），并给出 PASS/FAIL；`-Shot` 额外保存截图，可用 `tools/analyze-shot.py` 输出布局缩略图与颜色统计，便于在没有图形界面的环境检查渲染结果。

没有 ROS 也可测试真实 rosbridge 客户端路径：先运行 `python web/tools/fake_rosbridge.py`（标准库实现的假 rosbridge，监听 9191，记录收到的 advertise / publish 并响应 `/cmd_vel`），再执行 `smoke-test.ps1 -RosUrl ws://127.0.0.1:9191`。

## 目录结构

```
web/
├── index.html
├── tunnel.py                  # SSH 端口转发（凭据来自环境变量）
├── tools/                     # 无头冒烟测试、截图分析、假 rosbridge（无 ROS 时测试客户端）
├── test/units.test.js         # 单元测试
└── src/
    ├── App.vue                # 页面布局：顶部栏 + Displays + 视口 + 右侧标签页
    ├── rosbridge.js           # rosbridge v2 协议客户端（订阅/发布/服务/动作/重连/rosapi）
    ├── ros/
    │   ├── store.js           # 连接、引用计数订阅、消息缓存与频率、TF、Nav2 状态、设置持久化
    │   ├── teleop.js          # 键盘 + 按钮遥控
    │   └── debugReport.js     # ?debug=1 自检报告
    ├── demo/
    │   ├── room.js            # 演示房间几何：栅格、射线投射、膨胀代价地图、BFS 寻路
    │   └── demoSource.js      # 离线数据源（与 rosbridge 客户端同接口的小仿真）
    ├── viz/
    │   ├── registry.js        # 显示类型注册表、默认显示、类型推断、属性 schema
    │   ├── render2d.js        # 2D 画布渲染器（全部显示类型）
    │   ├── frames.js / geom.js / colormap.js / pointcloud.js / urdf.js / gridproc.js / localmap.js
    │   └── three/
    │       ├── robot3d.js     # URDF -> Three.js 机器人模型（关节可动）
    │       └── displays3d.js  # 3D 显示对象
    ├── components/            # Viewport2D / Viewport3D / DisplaysPanel / TopicBrowser / MessageInspector / NavPanel / SimPanel / MetricsPanel / TeleopPanel / ConnectionDialog
    └── assets/maturo_sim.urdf # 内置 URDF（来自 src/maturo_map/urdf，连接后优先读取 /robot_description）
```

## 已知限制

- 机器人模型只解析 URDF 的 box / cylinder / sphere 几何，mesh 资源不渲染。
- 导航目标默认通过 `/goal_pose` 话题下发（Humble 版 Nav2 bt_navigator 订阅该话题）；"NavigateToPose 动作"方式需要 rosbridge 支持 `send_action_goal`，失败时自动回退到话题。
- 大体积消息（地图 JSON）在 rosbridge 下传输较慢，首次显示可能需要 1–2 s。
- 图像显示仅支持常见 8 位编码，16 位 / 浮点编码按高位字节近似显示。
