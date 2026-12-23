// 全局响应式 store：连接、订阅（引用计数）、消息缓存、TF、Nav2 状态、设置持久化。
import { reactive, shallowReactive, shallowRef, ref, watch } from 'vue'
import { RosbridgeClient, QOS } from '../rosbridge.js'
import { DemoSource } from '../demo/demoSource.js'
import { FrameTree } from '../viz/frames.js'
import { stampToSec } from '../viz/geom.js'
import { defaultDisplays, topicsFor, KINDS, DEFAULT_SHOW3D } from '../viz/registry.js'
import { LocalOccupancyGrid } from '../viz/localmap.js'
import { gridToSimRequest, sanitizePose } from '../viz/simgrid.js'
import urdfText from '../assets/maturo_sim.urdf?raw'

const LS_KEY = 'maturo.viz.settings.v1'

function loadSettings() {
  const defaults = {
    source: 'demo', // 'demo' | 'ros'
    mode: 'simulation', // 'simulation' | 'physical'
    urls: { simulation: 'ws://localhost:9090', physical: 'ws://192.168.1.8:9090' },
    fixedFrame: 'map',
    view: '2d', // '2d' | '3d'
    teleop: { linear: 0.12, angular: 0.25 },
    goalMethod: 'topic', // 'topic' (/goal_pose) | 'action' (NavigateToPose 动作)
    autoConnect: true,
    navGoalTopic: '/goal_pose',
    initialPoseTopic: '/initialpose',
    navAction: '/navigate_to_pose',
    // 仿真世界建模 / 启动参数（对应 ROS 侧 maturo_map/sim_manager.py）
    sim: { wallHeight: 1, minWall: 0.15, paramsFile: '~/maps/nav2_params.yaml', name: 'web_sim', gui: false, start: { x: -2, y: -1.5, yaw: 0 } },
    displays: null,
    displaysV: 3, // 显示列表版本：默认显示策略变化时递增，用于迁移旧设置
  }
  try {
    const saved = JSON.parse(localStorage.getItem(LS_KEY) || 'null')
    if (saved && typeof saved === 'object') {
      const out = {
        ...defaults,
        ...saved,
        urls: { ...defaults.urls, ...(saved.urls || {}) },
        teleop: { ...defaults.teleop, ...(saved.teleop || {}) },
        sim: { ...defaults.sim, ...(saved.sim || {}), start: { ...defaults.sim.start, ...(saved.sim?.start || {}) } },
      }
      // 早期版本把角速度默认设成 0.4 rad/s（超出 README 建图的 0.3 上限），纠正回来
      if (saved.teleop?.angular === 0.4 && saved.teleop?.linear === 0.15) out.teleop = { ...defaults.teleop }
      // 显示列表 v2：Nav2 叠加层（代价地图 / 粒子 / AMCL 位姿）默认关闭、TF 不显示帧名，避免 2D 视图杂乱
      const fromV = saved.displaysV || 1
      if (fromV < 2 && Array.isArray(out.displays)) {
        for (const d of out.displays) {
          if (['Global Costmap', 'Local Costmap', 'Particle Cloud', 'AMCL Pose'].includes(d.name)) d.enabled = false
          if (d.kind === 'tf') d.props = { ...d.props, showNames: false }
        }
      }
      // 显示列表 v3：TF 坐标轴默认关闭（map / odom / base_link 多个坐标轴叠在图上容易误解）
      if (fromV < 3 && Array.isArray(out.displays)) {
        for (const d of out.displays) if (d.kind === 'tf') d.enabled = false
        out.displaysV = 3
      }
      return out
    }
  } catch {
    /* ignore corrupt storage */
  }
  return defaults
}

export const settings = reactive(loadSettings())
if (!Array.isArray(settings.displays)) settings.displays = defaultDisplays()
// 旧版保存的显示可能没有 show3d 字段：按类型默认值补齐
for (const d of settings.displays) if (d && d.show3d === undefined) d.show3d = DEFAULT_SHOW3D[d.kind] ?? false

// URL 参数覆盖：?view=2d|3d  ?source=demo|ros  ?connect=0（不自动连接）
const urlParams = typeof location !== 'undefined' ? new URLSearchParams(location.search) : null
if (urlParams) {
  const v = urlParams.get('view')
  if (v === '2d' || v === '3d') settings.view = v
  const s = urlParams.get('source')
  if (s === 'demo' || s === 'ros') settings.source = s
  const u = urlParams.get('url')
  if (u && /^wss?:\/\//.test(u)) settings.urls[settings.mode] = u
  if (urlParams.get('connect') === '0') settings.autoConnect = false
}

let saveTimer = null
const debugMode = typeof location !== 'undefined' && new URLSearchParams(location.search).get('debug') === '1'
watch(
  settings,
  () => {
    if (debugMode) return // 自检模式下的临时显示不写入 localStorage
    clearTimeout(saveTimer)
    saveTimer = setTimeout(() => {
      try {
        localStorage.setItem(LS_KEY, JSON.stringify(settings))
      } catch {
        /* quota */
      }
    }, 300)
  },
  { deep: true },
)

// ---------- public state ----------

export const state = reactive({
  status: 'disconnected', // disconnected | connecting | connected | reconnecting
  statusDetail: '',
  lastError: '',
  topics: [], // [{name, type}]
  topicsKnown: false, // rosapi 可用且已拉取
  topicsError: '',
  simTime: NaN,
  rtf: NaN,
  odom: { x: 0, y: 0, yaw: 0, v: 0, w: 0, stamp: 0 },
  battery: { percent: null, voltage: null },
  nav: {
    goalStatus: 0,
    distance: NaN,
    eta: NaN,
    navTime: NaN,
    recoveries: 0,
    hasGoal: false,
  },
  msgVersion: 0,
})

// 仿真世界管理（rosbridge 调用 ROS 侧 /sim_manager/* 服务）
export const simState = reactive({
  busy: false,
  error: '',
  lastBuild: null, // 最近一次生成世界的结果
  lastLog: '', // 最近一次启动失败时 ROS 侧日志的末尾
  status: null, // /sim_manager/status 的最新结果
  log: [], // 最近的服务调用记录
})

export const msgs = shallowReactive({}) // topic -> 最新消息（不做深层代理，避免大数组开销）
export const meta = reactive({}) // topic -> {type, hz, count, last}
export const tf = new FrameTree()
export const tfVersion = ref(0)
export const robotDescription = ref('')

const NAV_STATUS_TEXT = ['未知', '已接受', '执行中', '取消中', '已到达', '已取消', '已中止']
export function navStatusText(s) {
  return NAV_STATUS_TEXT[s] ?? String(s)
}

// ---------- connection ----------

let client = null
let connectSeq = 0

const CORE_TOPICS = [
  // store 自身需要的主题（指标 / TF / 时钟 / 导航状态）
  { topic: '/odom', type: 'nav_msgs/msg/Odometry', qos: 'reliable' },
  { topic: '/tf', type: 'tf2_msgs/msg/TFMessage' },
  { topic: '/tf_static', type: 'tf2_msgs/msg/TFMessage', qos: 'latched' },
  { topic: '/clock', type: 'rosgraph_msgs/msg/Clock' },
  { topic: '/battery_state', type: 'sensor_msgs/msg/BatteryState', qos: 'sensor' },
  { topic: '/joint_states', type: 'sensor_msgs/msg/JointState', qos: 'sensor' },
  { topic: '/navigate_to_pose/_action/status', type: 'action_msgs/msg/GoalStatusArray' },
  { topic: '/navigate_to_pose/_action/feedback', type: 'nav2_msgs/action/NavigateToPose_FeedbackMessage' },
]

const displayCounts = new Map() // topic -> 显示层引用计数
const otherCounts = new Map() // topic -> 其它使用方（检视器等）引用计数
const subOpts = new Map() // topic -> {type, qos}

const CORE_TOPIC_SET = new Set(CORE_TOPICS.map((c) => c.topic))
// 核心话题固定计 1，避免显示层再订阅同一话题时重复注册回调
const totalRefs = (topic) => (displayCounts.get(topic) || 0) + (otherCounts.get(topic) || 0) + (CORE_TOPIC_SET.has(topic) ? 1 : 0)

function subscribeIfFirst(topic) {
  if (totalRefs(topic) === 1 && client) {
    const o = subOpts.get(topic) || {}
    client.subscribe(topic, onMessage, { type: o.type, qos: QOS[o.qos] })
  }
}

function unsubscribeIfLast(topic) {
  if (totalRefs(topic) === 0) {
    subOpts.delete(topic)
    if (client) client.unsubscribe(topic, onMessage)
  }
}

export function currentUrl() {
  if (settings.source === 'demo') return 'demo://offline'
  return settings.urls[settings.mode] || settings.urls.simulation
}

export async function connect() {
  disconnect(false)
  const seq = ++connectSeq
  state.status = 'connecting'
  state.statusDetail = currentUrl()
  state.lastError = ''
  client = settings.source === 'demo' ? new DemoSource({ urdf: urdfText }) : new RosbridgeClient(currentUrl())
  // 订阅只注册一次：核心话题固定订阅；其余按引用计数订阅（RosbridgeClient 重连后会自行重订阅）
  for (const c of CORE_TOPICS) client.subscribe(c.topic, onMessage, { type: c.type, qos: QOS[c.qos] })
  const seen = new Set(CORE_TOPIC_SET)
  for (const topic of [...displayCounts.keys(), ...otherCounts.keys()]) {
    if (seen.has(topic)) continue
    seen.add(topic)
    client.subscribe(topic, onMessage, subOpts.get(topic) || {})
  }
  client.onStatus = (s, detail) => {
    if (seq !== connectSeq) return
    if (s === 'error') {
      state.lastError = detail || ''
      return
    }
    state.status = s
    if (s === 'connected') {
      state.statusDetail = settings.source === 'demo' ? '离线演示（内置房间仿真）' : currentUrl()
      onConnected(seq)
    } else if (s === 'reconnecting') {
      state.statusDetail = '重连中… ' + (detail || '')
    } else if (s === 'disconnected') {
      state.statusDetail = ''
    }
  }
  try {
    await client.connect()
  } catch (e) {
    // RosbridgeClient 会继续自动重连；演示源不会失败
    state.statusDetail = String(e.message || e)
  }
  if (seq !== connectSeq) return
  onConnected(seq)
}

function onConnected(seq) {
  if (seq !== connectSeq) return
  if (settings.source === 'ros') {
    refreshTopics(seq)
    loadRobotDescription(seq)
  } else {
    state.topics = []
    state.topicsKnown = false
    state.topicsError = ''
    robotDescription.value = urdfText
    client.getTopics().then((t) => {
      if (seq === connectSeq) {
        state.topics = t
        state.topicsKnown = true
      }
    })
  }
}

export function disconnect(updateStatus = true) {
  connectSeq++
  if (client) {
    client.disconnect()
    client = null
  }
  if (updateStatus) {
    state.status = 'disconnected'
    state.statusDetail = ''
    state.topics = []
    state.topicsKnown = false
  }
}

export async function refreshTopics(seq = connectSeq) {
  if (!client || settings.source !== 'ros') return
  try {
    const t = await client.getTopics()
    if (seq !== connectSeq) return
    state.topics = t.sort((a, b) => a.name.localeCompare(b.name))
    state.topicsKnown = true
    state.topicsError = ''
  } catch (e) {
    if (seq !== connectSeq) return
    state.topicsError = String(e.message || e)
  }
}

async function loadRobotDescription(seq) {
  try {
    const v = await client.getParam('/robot_description')
    if (seq === connectSeq && typeof v === 'string' && v.includes('<robot')) robotDescription.value = v
  } catch {
    /* 无 robot_state_publisher 时使用内置 URDF */
  }
}

// ---------- messages ----------

const lastArrival = new Map()

function onMessage(msg, topic) {
  msgs[topic] = msg
  state.msgVersion++
  const t = performance.now() / 1000
  const m = meta[topic] || (meta[topic] = { type: subOpts.get(topic)?.type || '', hz: 0, count: 0, last: 0 })
  m.count++
  const dt = t - m.last
  if (m.last > 0 && dt > 0) m.hz = m.hz > 0 ? 0.7 * m.hz + 0.3 * (1 / dt) : 1 / dt
  m.last = t

  switch (topic) {
    case '/odom': {
      const p = msg.pose?.pose
      if (!p) break
      const q = p.orientation
      state.odom.x = p.position.x
      state.odom.y = p.position.y
      state.odom.yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
      state.odom.v = msg.twist?.twist?.linear?.x || 0
      state.odom.w = msg.twist?.twist?.angular?.z || 0
      state.odom.stamp = stampToSec(msg.header?.stamp)
      break
    }
    case '/tf':
    case '/tf_static':
      tf.update(msg)
      tfVersion.value++
      break
    case '/clock': {
      const s = stampToSec(msg.clock)
      if (Number.isFinite(state.simTime)) {
        const wall = t - (lastArrival.get('/clock') || t)
        const dSim = s - state.simTime
        if (wall > 0 && dSim > 0 && dSim < 5) {
          const rtf = dSim / wall
          state.rtf = Number.isFinite(state.rtf) ? 0.8 * state.rtf + 0.2 * rtf : rtf
        }
      }
      state.simTime = s
      break
    }
    case '/battery_state':
      state.battery.percent = typeof msg.percentage === 'number' ? msg.percentage : null
      state.battery.voltage = typeof msg.voltage === 'number' ? msg.voltage : null
      break
    case '/navigate_to_pose/_action/status': {
      const list = msg.status_list || []
      const last = list.length ? list[list.length - 1] : null
      if (last) {
        state.nav.goalStatus = last.status
        state.nav.hasGoal = last.status === 1 || last.status === 2 || last.status === 3
      }
      break
    }
    case '/navigate_to_pose/_action/feedback': {
      const fb = msg.feedback
      if (!fb) break
      state.nav.distance = fb.distance_remaining
      state.nav.eta = stampToSec(fb.estimated_time_remaining)
      state.nav.navTime = stampToSec(fb.navigation_time)
      state.nav.recoveries = fb.number_of_recoveries ?? 0
      break
    }
    default:
      break
  }
  lastArrival.set(topic, t)
  // 实时建图：融合"激光扫描"显示所用的话题（切到 /scan_clean 等清洗后的话题也会跟随）
  if (mapState.source === 'local' && liveScanTopics.has(topic)) integrateLocalScan(msg)
}

export function latest(topic) {
  return msgs[topic]
}

// ---------- 地图来源：服务器 /map 或浏览器端激光实时构建 ----------

export const mapState = reactive({ source: 'server', frame: 'map', scans: 0 }) // source: 'server' | 'local'
export const localMapMsg = shallowRef(null)
let localGrid = null
let localFlushAt = 0
let liveScanTopics = new Set(['/scan'])

/** 当前应显示的地图消息（显示层统一从这里取） */
export function currentMap() {
  return mapState.source === 'local' ? localMapMsg.value : msgs['/map']
}

/** 本地地图已观测区域的世界坐标包围盒；无观测返回 null */
export function localMapBounds() {
  return localGrid ? localGrid.bounds() : null
}

/** 从头建图：清空并在浏览器端用激光实时构建地图（机器人走到哪，地图长到哪） */
export function startLocalMap() {
  const frame = tf.chain('odom', settings.fixedFrame) ? settings.fixedFrame : 'odom'
  // 栅格（40 m x 40 m）以当前机器人位置为中心，避免地图原点远离世界原点时超出范围
  const half = 20
  let cx = state.odom.x
  let cy = state.odom.y
  const mo = tf.pose2DIn('odom', frame)
  if (mo) {
    cx += mo.x
    cy += mo.y
  }
  localGrid = new LocalOccupancyGrid({ frame, originX: Math.round(cx - half), originY: Math.round(cy - half) })
  mapState.source = 'local'
  mapState.frame = frame
  mapState.scans = 0
  localMapMsg.value = localGrid.toMessage()
}

/** 清空本地地图，继续实时构建 */
export function clearLocalMap() {
  if (!localGrid) return
  localGrid.reset()
  mapState.scans = 0
  localMapMsg.value = localGrid.toMessage()
}

/** 恢复显示服务器（slam_toolbox / map_server）发布的 /map */
export function useServerMap() {
  mapState.source = 'server'
  localGrid = null
  localMapMsg.value = null
}

function integrateLocalScan(msg) {
  if (!localGrid) return
  const frame = msg.header?.frame_id || 'laser_frame'
  let pose = tf.pose2DIn(frame, mapState.frame)
  if (!pose) {
    // TF 暂不可用：用 /odom 位姿近似传感器位姿（雷达在车体前方 0.17 m）
    const b = state.odom
    if (!Number.isFinite(b.x)) return
    pose = frame === 'laser_frame' ? { x: b.x + 0.17 * Math.cos(b.yaw), y: b.y + 0.17 * Math.sin(b.yaw), yaw: b.yaw } : { x: b.x, y: b.y, yaw: b.yaw }
  }
  const mapDisplay = settings.displays.find((d) => d.kind === 'map')
  const minRange = mapDisplay?.props?.liveMinRange ?? 0.25
  localGrid.integrateScan(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max, pose, { minRange })
  mapState.scans = localGrid.scans
  // 节流刷新显示用的消息（约 2 Hz），避免每帧激光都重建位图
  const t = performance.now()
  if (t - localFlushAt > 500) {
    localFlushAt = t
    localMapMsg.value = localGrid.toMessage(msg.header?.stamp)
  }
}

/** 显示层 / 面板声明需要某话题；引用计数，多次调用只订阅一次 */
export function ensureTopic(topic, opts = {}) {
  if (!topic) return
  otherCounts.set(topic, (otherCounts.get(topic) || 0) + 1)
  if (!subOpts.has(topic)) subOpts.set(topic, { type: opts.type, qos: QOS[opts.qos] })
  subscribeIfFirst(topic)
}

export function releaseTopic(topic) {
  const n = (otherCounts.get(topic) || 0) - 1
  if (n <= 0) otherCounts.delete(topic)
  else otherCounts.set(topic, n)
  unsubscribeIfLast(topic)
}

/** 根据显示列表同步话题订阅：启用的显示订阅其话题，不再需要的释放（不影响检视器等其它使用方） */
export function syncDisplayTopics(displays) {
  // 实时建图融合哪些激光话题：所有 LaserScan 显示的话题（无论是否启用），没有则为 /scan
  const scanTopics = new Set(displays.filter((d) => d.kind === 'laserscan' && d.topic).map((d) => d.topic))
  if (!scanTopics.size) scanTopics.add('/scan')
  liveScanTopics = scanTopics
  const need = new Map() // topic -> {type, qos}
  for (const d of displays) {
    if (!d.enabled) continue
    for (const topic of topicsFor(d)) {
      if (!need.has(topic)) need.set(topic, { type: KINDS[d.kind]?.type, qos: KINDS[d.kind]?.qos })
    }
  }
  for (const topic of [...displayCounts.keys()]) {
    if (!need.has(topic)) {
      displayCounts.delete(topic)
      unsubscribeIfLast(topic)
    }
  }
  for (const [topic, opts] of need) {
    if (!displayCounts.has(topic)) {
      displayCounts.set(topic, 1)
      if (!subOpts.has(topic)) subOpts.set(topic, { type: opts.type, qos: QOS[opts.qos] })
      subscribeIfFirst(topic)
    }
  }
}

export function publish(topic, type, msg) {
  if (!client || !client.connected) return false
  client.publish(topic, type, msg)
  return true
}

export function callService(service, type, args, timeoutMs) {
  if (!client || !client.connected) return Promise.reject(new Error('未连接'))
  return client.callService(service, type, args, timeoutMs)
}

export function sendNavGoal(pose) {
  // pose: {x, y, yaw} in fixed frame
  const q = { x: 0, y: 0, z: Math.sin(pose.yaw / 2), w: Math.cos(pose.yaw / 2) }
  const poseStamped = {
    header: { stamp: { sec: 0, nanosec: 0 }, frame_id: settings.fixedFrame },
    pose: { position: { x: pose.x, y: pose.y, z: 0 }, orientation: q },
  }
  if (settings.goalMethod === 'action' && settings.source === 'ros' && client) {
    return client
      .sendActionGoal(settings.navAction, 'nav2_msgs/action/NavigateToPose', { pose: poseStamped }, { timeoutMs: 0 })
      .catch((e) => {
        state.lastError = '动作下发失败：' + e.message
        return publish(settings.navGoalTopic, 'geometry_msgs/msg/PoseStamped', poseStamped)
      })
  }
  return publish(settings.navGoalTopic, 'geometry_msgs/msg/PoseStamped', poseStamped)
}

export function cancelNavGoal() {
  let ok = false
  if (settings.source === 'ros' && client) {
    ok = client.cancelActionGoal(settings.navAction)
    // 同时走 rclcpp 动作协议的 _cancel 话题（空 uuid = 取消全部目标），兼容不支持动作 op 的 rosbridge
    ok = publish(settings.navAction + '/_cancel', 'action_msgs/msg/GoalID', { uuid: new Array(16).fill(0) }) || ok
  } else {
    ok = publish(settings.navAction + '/_cancel', 'action_msgs/msg/GoalID', { uuid: new Array(16).fill(0) })
  }
  return ok
}

export function publishInitialPose(pose) {
  const q = { x: 0, y: 0, z: Math.sin(pose.yaw / 2), w: Math.cos(pose.yaw / 2) }
  const cov = new Array(36).fill(0)
  cov[0] = 0.25
  cov[7] = 0.25
  cov[35] = 0.0685
  return publish(settings.initialPoseTopic, 'geometry_msgs/msg/PoseWithCovarianceStamped', {
    header: { stamp: { sec: 0, nanosec: 0 }, frame_id: settings.fixedFrame },
    pose: { pose: { position: { x: pose.x, y: pose.y, z: 0 }, orientation: q }, covariance: cov },
  })
}

export function resetDisplays() {
  settings.displays = defaultDisplays()
}

// ---------- 仿真世界管理（ROS 侧需运行 ros2 run maturo_map sim_manager） ----------

const SIM_MANAGER_HINT = '需要先在 ROS 主机运行：ros2 run maturo_map sim_manager'

function simLog(text, ok = true) {
  simState.log.unshift({ t: new Date().toLocaleTimeString(), text, ok })
  if (simState.log.length > 30) simState.log.length = 30
}

/** 调用 sim_manager 服务并解析 JSON 响应（SetParameters 用 reason 承载，Trigger 用 message 承载） */
async function simCall(service, type, args = {}) {
  let values
  try {
    // rosbridge 侧默认只等 5 秒；建模 / 启动可能更慢，放宽到 60 秒
    values = await callService(service, type, args, 65000, 60)
  } catch (e) {
    const text = String(e.message || e)
    if (/does not exist|not available/i.test(text)) throw new Error(`${service} 不存在：ROS 主机上没有运行 sim_manager。${SIM_MANAGER_HINT}`)
    if (/Timeout exceeded/i.test(text)) throw new Error('ROS 侧处理超时：' + text)
    throw new Error(text)
  }
  // 旧版 rosbridge 在失败时也可能把异常文本放进 values
  if (typeof values === 'string') return { ok: false, payload: { error: values } }
  let payload
  let ok
  if (values?.results?.length) {
    ok = !!values.results[0].successful
    payload = safeJson(values.results[0].reason)
  } else {
    payload = safeJson(values?.message)
    ok = !!values?.success && payload?.ok !== false
  }
  return { ok, payload }
}

/** 调用前确认 sim_manager 的服务已存在（rosapi 可用时），否则给出明确的操作提示 */
async function ensureSimManager() {
  try {
    const r = await callService('/rosapi/services', 'rosapi_msgs/srv/GetServices', {}, 5000, 5)
    const list = Array.isArray(r?.services) ? r.services : null
    if (list && !list.includes('/sim_manager/status')) {
      throw new Error(`ROS 主机上没有运行 sim_manager（服务 /sim_manager/status 不存在）。${SIM_MANAGER_HINT}`)
    }
  } catch (e) {
    if (/sim_manager/.test(String(e.message))) throw e
    // rosapi 不可用：跳过预检，交给真正的服务调用报错
  }
}

function safeJson(text) {
  if (typeof text !== 'string') return {}
  try {
    return JSON.parse(text)
  } catch {
    return { raw: text }
  }
}

async function withSim(fn) {
  if (settings.source !== 'ros') {
    simState.error = '仿真世界管理需要在 ROS 模式下使用（离线演示没有 ROS 主机）。'
    return null
  }
  simState.busy = true
  simState.error = ''
  try {
    await ensureSimManager()
    return await fn()
  } catch (e) {
    const msg = String(e.message || e)
    simState.error = /timeout|超时/i.test(msg) ? `服务无响应。${SIM_MANAGER_HINT}` : msg
    simLog(`${simState.error}`, false)
    return null
  } finally {
    simState.busy = false
  }
}

/**
 * 用一张地图生成仿真世界（地图文件 + Gazebo 世界）。
 * @param source {type:'current'} | {type:'file', pgm} | {type:'topic', topic}
 */
export function simBuildWorld(source) {
  return withSim(async () => {
    let map
    if (source.type === 'current') {
      const grid = gridToSimRequest(currentMap())
      if (!grid) {
        simState.error = '当前没有可用于建模的地图（没有已观测的格子）。'
        return null
      }
      map = { grid }
    } else if (source.type === 'file') map = { pgm: source.pgm }
    else map = { topic: source.topic || '/map' }
    const request = { map, name: settings.sim.name, wall_height: Number(settings.sim.wallHeight), min_wall: Number(settings.sim.minWall) }
    const { ok, payload } = await simCall('/sim_manager/build_world', 'rcl_interfaces/srv/SetParameters', {
      parameters: [{ name: 'request', value: { type: 4, string_value: JSON.stringify(request) } }],
    })
    if (!ok) {
      simState.error = payload.error || '生成世界失败'
      simLog(`生成世界失败：${simState.error}`, false)
      return null
    }
    simState.lastBuild = payload
    simLog(`已生成世界：${payload.walls} 段墙，${payload.world}`)
    return payload
  })
}

/** 启动仿真（ros2 launch maturo_map sim.launch.py ...），省略的文件使用最近一次生成的结果 */
export function simStart(overrides = {}) {
  return withSim(async () => {
    const pose = sanitizePose(overrides.start || settings.sim.start)
    const request = {
      world: overrides.world || simState.lastBuild?.world || simState.status?.last_build?.world || '',
      map_yaml: overrides.map_yaml || simState.lastBuild?.map_yaml || simState.status?.last_build?.map_yaml || '',
      params_file: overrides.paramsFile || settings.sim.paramsFile,
      x: pose.x,
      y: pose.y,
      yaw: pose.yaw,
      gui: !!(overrides.gui ?? settings.sim.gui),
    }
    const { ok, payload } = await simCall('/sim_manager/start', 'rcl_interfaces/srv/SetParameters', {
      parameters: [{ name: 'request', value: { type: 4, string_value: JSON.stringify(request) } }],
    })
    if (!ok) {
      simState.error = payload.error || '启动失败'
      simState.lastLog = payload.log_tail || ''
      simLog(`启动仿真失败：${simState.error}`, false)
      await simStatus()
      return null
    }
    simState.lastLog = ''
    simLog(`仿真已启动（pid ${payload.pid}），起点 (${pose.x}, ${pose.y})`)
    await simStatus()
    return payload
  })
}

export function simStop() {
  return withSim(async () => {
    const { ok, payload } = await simCall('/sim_manager/stop', 'std_msgs/srv/Trigger')
    if (!ok) {
      simState.error = payload.error || '停止失败'
      return null
    }
    simLog('仿真已停止')
    await simStatus()
    return payload
  })
}

export async function simStatus() {
  if (settings.source !== 'ros' || state.status !== 'connected') return null
  try {
    const { payload } = await simCall('/sim_manager/status', 'std_msgs/srv/Trigger')
    simState.status = payload
    return payload
  } catch {
    return null // 状态查询失败不打扰用户（sim_manager 可能未运行）
  }
}
