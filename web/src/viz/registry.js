// 显示注册表：定义前端能可视化哪些消息，以及它们的默认外观 / 属性面板 schema。
// "一切东西可视化"的核心：话题浏览器拿到 (topic, type) 后用 suggestKind() 推断显示类型，
// 2D / 3D 渲染器再按 kind 分发。这里只描述数据，不做渲染。

export const KINDS = {
  grid: {
    label: '网格',
    type: null,
    props: { cellSize: { type: 'number', min: 0.1, max: 10, step: 0.5, label: '格距 (m)' }, color: { type: 'color', label: '颜色' } },
  },
  robot: {
    label: '机器人模型',
    type: null,
    props: {
      showFootprint: { type: 'checkbox', label: '显示足迹圈' },
      footprintRadius: { type: 'number', min: 0.05, max: 1, step: 0.01, label: '足迹半径 (m)' },
      color: { type: 'color', label: '颜色' },
    },
  },
  map: {
    label: '地图',
    type: 'nav_msgs/msg/OccupancyGrid',
    qos: 'latched',
    props: {
      alpha: { type: 'range', min: 0, max: 1, step: 0.05, label: '透明度' },
      colorScheme: { type: 'select', options: ['rviz', 'dark', 'costmap'], label: '配色' },
      extrude: { type: 'checkbox', label: '3D 挤出墙体', default: true },
      wallHeight: { type: 'number', min: 0.1, max: 3, step: 0.1, label: '墙体高度 (m)', default: 1 },
      liveMinRange: { type: 'number', min: 0.1, max: 1, step: 0.05, label: '实时建图最小距离 (m)', default: 0.25 },
    },
  },
  costmap: {
    label: '代价地图',
    type: 'nav_msgs/msg/OccupancyGrid',
    qos: 'latched',
    props: { alpha: { type: 'range', min: 0, max: 1, step: 0.05, label: '透明度' } },
  },
  gridcells: {
    label: '栅格单元',
    type: 'nav_msgs/msg/GridCells',
    props: { color: { type: 'color', label: '颜色' }, alpha: { type: 'range', min: 0, max: 1, step: 0.05, label: '透明度' } },
  },
  laserscan: {
    label: '激光扫描',
    type: 'sensor_msgs/msg/LaserScan',
    qos: 'sensor',
    props: {
      color: { type: 'color', label: '颜色' },
      style: { type: 'select', options: ['points', 'rays', 'both'], labels: ['点', '射线', '点+射线'], label: '样式' },
      size: { type: 'range', min: 1, max: 8, step: 1, label: '点大小 (px)' },
      alpha: { type: 'range', min: 0.1, max: 1, step: 0.05, label: '透明度' },
      maxRange: { type: 'number', min: 0.1, max: 50, step: 0.5, label: '最大量程 (m)' },
    },
  },
  pointcloud: {
    label: '点云',
    type: 'sensor_msgs/msg/PointCloud2',
    qos: 'sensor',
    props: {
      color: { type: 'color', label: '颜色' },
      size: { type: 'range', min: 1, max: 8, step: 1, label: '点大小 (px)' },
      alpha: { type: 'range', min: 0.1, max: 1, step: 0.05, label: '透明度' },
      decay: { type: 'number', min: 0, max: 10, step: 0.5, label: '保留时长 (s)' },
    },
  },
  path: {
    label: '路径',
    type: 'nav_msgs/msg/Path',
    props: { color: { type: 'color', label: '颜色' }, lineWidth: { type: 'range', min: 1, max: 8, step: 1, label: '线宽 (px)' }, showPoses: { type: 'checkbox', label: '显示位姿箭头' } },
  },
  posearray: {
    label: '位姿数组（粒子）',
    type: 'geometry_msgs/msg/PoseArray',
    props: { color: { type: 'color', label: '颜色' }, size: { type: 'range', min: 1, max: 8, step: 1, label: '点大小 (px)' }, style: { type: 'select', options: ['points', 'arrows'], labels: ['点', '箭头'], label: '样式' } },
  },
  pose: {
    label: '位姿',
    type: 'geometry_msgs/msg/PoseStamped',
    props: { color: { type: 'color', label: '颜色' }, size: { type: 'number', min: 0.1, max: 2, step: 0.05, label: '箭头长度 (m)' } },
  },
  posecov: {
    label: '带协方差位姿',
    type: 'geometry_msgs/msg/PoseWithCovarianceStamped',
    props: {
      color: { type: 'color', label: '颜色' },
      size: { type: 'number', min: 0.1, max: 2, step: 0.05, label: '箭头长度 (m)' },
      covariance: { type: 'checkbox', label: '显示协方差椭圆' },
    },
  },
  odometry: {
    label: '里程计',
    type: 'nav_msgs/msg/Odometry',
    props: { color: { type: 'color', label: '颜色' }, size: { type: 'number', min: 0.1, max: 2, step: 0.05, label: '箭头长度 (m)' }, keep: { type: 'number', min: 1, max: 500, step: 10, label: '保留历史条数' } },
  },
  range: {
    label: '超声 / 测距',
    type: 'sensor_msgs/msg/Range',
    qos: 'sensor',
    props: { color: { type: 'color', label: '颜色' } },
  },
  polygon: {
    label: '多边形 / 点',
    type: 'geometry_msgs/msg/PolygonStamped',
    props: { color: { type: 'color', label: '颜色' }, lineWidth: { type: 'range', min: 1, max: 8, step: 1, label: '线宽 (px)' } },
  },
  tf: {
    label: 'TF 坐标轴',
    type: 'tf2_msgs/msg/TFMessage',
    topics: ['/tf', '/tf_static'],
    props: { scale: { type: 'number', min: 0.05, max: 2, step: 0.05, label: '轴长 (m)' }, showNames: { type: 'checkbox', label: '显示帧名' }, showAxes: { type: 'checkbox', label: '显示坐标轴' } },
  },
  marker: {
    label: 'Marker',
    type: 'visualization_msgs/msg/MarkerArray',
    props: { alpha: { type: 'range', min: 0.1, max: 1, step: 0.05, label: '透明度', default: 1 } },
  },
  image: {
    label: '图像',
    type: 'sensor_msgs/msg/Image',
    qos: 'sensor',
    props: { width: { type: 'range', min: 120, max: 640, step: 20, label: '显示宽度 (px)' } },
  },
}

export const KIND_LIST = Object.entries(KINDS).map(([id, k]) => ({ id, label: k.label, type: k.type }))

/**
 * 3D 世界中的默认显示策略：Gazebo 风格默认"干净"，只保留环境与机器人相关的显示；
 * 激光点、粒子云、代价地图、TF、点云等 RViz 叠加层默认不进 3D（可在 Displays 面板逐项打开）。
 */
export const OVERLAY_KINDS = new Set(['laserscan', 'posearray', 'costmap', 'tf', 'pointcloud', 'posecov', 'odometry', 'range', 'gridcells', 'polygon'])
export const DEFAULT_SHOW3D = { map: true, path: true, pose: true, marker: true }
/** 支持在 3D 世界中渲染的显示类型（displays3d.js 使用同一集合） */
export const KINDS_3D_SET = new Set(['map', 'costmap', 'laserscan', 'path', 'posearray', 'pointcloud', 'pose', 'posecov', 'tf', 'marker'])
export function showIn3D(d) {
  if (!KINDS_3D_SET.has(d.kind)) return false
  return d.show3d ?? (DEFAULT_SHOW3D[d.kind] ?? false)
}

/**
 * 默认显示列表：2D 视图对齐仓库自带的 config/map.rviz（Grid / Map / LaserScan / TF），
 * 代价地图、粒子云、AMCL 位姿等 Nav2 叠加层默认关闭，需要时在 2D 工具栏或 Displays 面板打开。
 */
export function defaultDisplays() {
  let n = 0
  const mk = (kind, name, topic, props = {}, enabled = true) => ({
    id: 'd' + ++n + '_' + kind,
    kind,
    name,
    topic: topic || '',
    enabled,
    show3d: DEFAULT_SHOW3D[kind] ?? false,
    props: { ...defaultProps(kind), ...props },
  })
  return [
    mk('grid', 'Grid', '', { cellSize: 1, color: '#6b7280' }),
    mk('map', 'Map', '/map', { alpha: 0.7, colorScheme: 'rviz' }),
    mk('costmap', 'Global Costmap', '/global_costmap/costmap', { alpha: 0.55 }, false),
    mk('costmap', 'Local Costmap', '/local_costmap/costmap', { alpha: 0.5 }, false),
    mk('path', 'Global Plan', '/plan', { color: '#19ff3c', lineWidth: 2, showPoses: false }),
    mk('path', 'Local Plan', '/local_plan', { color: '#ffa726', lineWidth: 2, showPoses: false }),
    mk('laserscan', 'LaserScan', '/scan', { color: '#ff3c3c', style: 'points', size: 3, alpha: 1, maxRange: 0 }),
    mk('posearray', 'Particle Cloud', '/particlecloud', { color: '#ffffff', size: 2, style: 'points' }, false),
    mk('posecov', 'AMCL Pose', '/amcl_pose', { color: '#00e5ff', size: 0.4, covariance: true }, false),
    mk('pose', 'Goal Pose', '/goal_pose', { color: '#19ff3c', size: 0.5 }),
    mk('posecov', 'Initial Pose', '/initialpose', { color: '#00e5ff', size: 0.5, covariance: true }),
    mk('tf', 'TF', '', { scale: 0.3, showNames: false, showAxes: true }, false),
    mk('robot', 'Robot Model', '', { showFootprint: true, footprintRadius: 0.18, color: '#38bdf8' }),
  ]
}

/** 2D 视图工具栏的叠加层快捷开关：组名 -> 显示类型集合 */
export const OVERLAY_GROUPS = [
  { id: 'costmap', label: '代价地图', kinds: ['costmap'] },
  { id: 'particles', label: '粒子', kinds: ['posearray', 'posecov'] },
  { id: 'tf', label: 'TF', kinds: ['tf'] },
  { id: 'laser', label: '激光', kinds: ['laserscan'] },
]

/** 某叠加层组当前是否有任一显示启用 */
export function overlayGroupEnabled(displays, group) {
  return displays.some((d) => group.kinds.includes(d.kind) && d.enabled)
}
/** 切换某叠加层组：组内没有显示时按默认话题创建（代价地图 / 粒子），否则整体开/关 */
export function toggleOverlayGroup(displays, group) {
  const members = displays.filter((d) => group.kinds.includes(d.kind))
  const on = !overlayGroupEnabled(displays, group)
  if (!members.length) {
    const defaults = {
      costmap: [
        ['costmap', '/global_costmap/costmap', 'Global Costmap'],
        ['costmap', '/local_costmap/costmap', 'Local Costmap'],
      ],
      particles: [
        ['posearray', '/particlecloud', 'Particle Cloud'],
        ['posecov', '/amcl_pose', 'AMCL Pose'],
      ],
      tf: [['tf', '', 'TF']],
      laser: [['laserscan', '/scan', 'LaserScan']],
    }[group.id] || []
    for (const [kind, topic, name] of defaults) {
      const d = createDisplay(kind, topic, { name })
      if (d) {
        d.enabled = on
        displays.push(d)
      }
    }
    return on
  }
  for (const d of members) d.enabled = on
  return on
}

export function defaultProps(kind) {
  const schema = KINDS[kind]?.props || {}
  const out = {}
  for (const [k, s] of Object.entries(schema)) {
    // 显式 default 优先；透明度类默认完全不透明；其余 range 取最小值
    if (s.default !== undefined) out[k] = s.default
    else if (s.type === 'checkbox') out[k] = false
    else if (s.type === 'range') out[k] = /alpha/i.test(k) ? 1 : s.min
    else if (s.type === 'color') out[k] = '#ffffff'
    else if (s.type === 'select') out[k] = s.options[0]
    else out[k] = 0
  }
  return out
}

export const TYPE_TO_KIND = {
  'nav_msgs/msg/OccupancyGrid': 'costmap-or-map',
  'nav_msgs/msg/GridCells': 'gridcells',
  'nav_msgs/msg/Path': 'path',
  'nav_msgs/msg/Odometry': 'odometry',
  'sensor_msgs/msg/LaserScan': 'laserscan',
  'sensor_msgs/msg/PointCloud2': 'pointcloud',
  'sensor_msgs/msg/Image': 'image',
  'sensor_msgs/msg/Range': 'range',
  'geometry_msgs/msg/PoseArray': 'posearray',
  'geometry_msgs/msg/PoseStamped': 'pose',
  'geometry_msgs/msg/PoseWithCovarianceStamped': 'posecov',
  'geometry_msgs/msg/PolygonStamped': 'polygon',
  'tf2_msgs/msg/TFMessage': 'tf',
  'visualization_msgs/msg/MarkerArray': 'marker',
  'visualization_msgs/msg/Marker': 'marker',
}

/** 根据 (topic, type) 推断显示类型；不支持的消息返回 null */
export function suggestKind(topic, type) {
  // 兼容 "nav_msgs/Path" 简写 -> "nav_msgs/msg/Path"
  const t = (type || '').includes('/msg/') || !(type || '').includes('/') ? type || '' : type.replace('/', '/msg/')
  let kind = TYPE_TO_KIND[t]
  if (kind === 'costmap-or-map') kind = /costmap/i.test(topic) ? 'costmap' : 'map'
  return kind || null
}

/** 由 topic+type 创建一条显示配置 */
export function createDisplay(kind, topic, overrides = {}) {
  const k = KINDS[kind]
  if (!k) return null
  const name = overrides.name || (topic ? `${k.label} · ${topic}` : k.label)
  return {
    id: 'd' + Date.now().toString(36) + Math.random().toString(36).slice(2, 6) + '_' + kind,
    kind,
    name,
    topic: topic || (k.topics ? k.topics[0] : ''),
    enabled: true,
    show3d: DEFAULT_SHOW3D[kind] ?? false,
    props: { ...defaultProps(kind), ...overrides.props },
  }
}

/** 某显示需要的 QoS 档位名（见 rosbridge.js QOS） */
export function qosFor(display) {
  return KINDS[display.kind]?.qos || null
}

/** 某显示需要订阅的话题列表（tf 类显示要同时订 /tf 与 /tf_static） */
export function topicsFor(display) {
  const k = KINDS[display.kind]
  if (!k?.type) return []
  if (display.kind === 'tf') return k.topics
  return display.topic ? [display.topic] : []
}

export const KIND_LABELS = Object.fromEntries(Object.entries(KINDS).map(([id, k]) => [id, k.label]))
