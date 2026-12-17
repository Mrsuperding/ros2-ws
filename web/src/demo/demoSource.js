// 离线演示数据源：实现与 RosbridgeClient 相同的接口，内部跑一个纯 JS 的小仿真。
// 目的：没有 ROS / rosbridge 时也能看到所有显示（地图、代价地图、激光、路径、粒子、TF、机器人）。
import { ROOM, BOXES, buildMap, buildCostmap, cropCostmap, raycast, findPath, isOccupied } from './room.js'
import { yawToQuat } from '../viz/geom.js'

const nowStamp = () => ({ sec: Math.floor(Date.now() / 1000), nanosec: (Date.now() % 1000) * 1e6 })

function b64FromBytes(bytes) {
  let s = ''
  const chunk = 0x8000
  for (let i = 0; i < bytes.length; i += chunk) s += String.fromCharCode.apply(null, bytes.subarray(i, i + chunk))
  return btoa(s)
}

export class DemoSource {
  constructor(options = {}) {
    this.url = 'demo://offline'
    this.connected = false
    this.wantConnected = false
    this.onStatus = null
    this.subscribers = new Map() // topic -> [cb]
    this.urdf = options.urdf || ''
    this.timer = null
    this.reset()
  }

  reset() {
    this.map = buildMap(0.05)
    this.cost = buildCostmap(this.map, 0.18, 0.4)
    this.x = -2.2
    this.y = -1.9
    this.th = 0
    this.cmd = { v: 0, w: 0 }
    this.goal = null
    this.path = null
    this.status = []
    this.goalCount = 0
    this.navStart = 0
    this.particles = []
    this.wheelL = 0
    this.wheelR = 0
    this.simTime = 0
    this.last = 0
    this.acc = {}
    this.latched = {}
    this.battery = 0.82
    this.spread = 0.04
    this.lastCmdAt = 0
    this.reseedParticles(this.x, this.y, this.th, 0.04)
  }

  // ---------- connection ----------

  connect() {
    this.wantConnected = true
    this.connected = true
    this._status('connected')
    this.last = performance.now() / 1000
    this.timer = setInterval(() => this.tick(), 33)
    // 先生成 latched 话题的缓存，订阅时会自动补发
    this._emit('/map', this.mapMsg())
    this._emit('/global_costmap/costmap', this.gridMsg(this.map, this.cost, 'map'))
    this._emit('/demo/markers', this.markerMsg())
    this.publishStatic()
    return Promise.resolve()
  }

  disconnect() {
    this.wantConnected = false
    this.connected = false
    if (this.timer) clearInterval(this.timer)
    this.timer = null
    this._status('disconnected')
  }

  _status(s) {
    if (this.onStatus) this.onStatus(s)
  }

  _emit(topic, msg) {
    if (LATCHED_TOPICS.has(topic)) this.latched[topic] = msg
    const cbs = this.subscribers.get(topic)
    if (cbs) for (const cb of cbs) cb(msg, topic)
  }

  subscribe(topic, cb) {
    if (!this.subscribers.has(topic)) this.subscribers.set(topic, [])
    this.subscribers.get(topic).push(cb)
    // 新订阅者立即拿到 latched 数据（等价于 transient_local）
    if (this.connected && this.latched[topic]) cb(this.latched[topic], topic)
    return () => this.unsubscribe(topic, cb)
  }

  unsubscribe(topic, cb) {
    const cbs = this.subscribers.get(topic)
    if (!cbs) return
    const i = cbs.indexOf(cb)
    if (i >= 0) cbs.splice(i, 1)
    if (cbs.length === 0) this.subscribers.delete(topic)
  }

  publish(topic, type, msg) {
    // 自己发的消息 ROS 也会回送给自己的订阅者，这里保持同样的语义
    if (topic === '/cmd_vel') {
      this.cmd.v = msg.linear?.x || 0
      this.cmd.w = msg.angular?.z || 0
      this.lastCmdAt = performance.now() / 1000
      if (this.cmd.v || this.cmd.w) this.goal = null
      return
    }
    if (topic === '/goal_pose') {
      const p = msg.pose?.position
      const q = msg.pose?.orientation
      if (p) this.setGoal(p.x, p.y, q)
    } else if (topic === '/initialpose') {
      const p = msg.pose?.pose?.position
      const q = msg.pose?.pose?.orientation
      if (p) {
        this.reseedParticles(p.x, p.y, q, 0.25)
        this._emit(topic, msg)
      }
    } else if (topic === '/navigate_to_pose/_cancel') {
      this.cancelGoal()
    } else {
      this._emit(topic, msg)
    }
  }

  cancelActionGoal() {
    this.cancelGoal()
  }

  callService(service, type, args = {}) {
    if (service === '/rosapi/get_topics') return Promise.resolve({ topics: DEMO_TOPICS.map((t) => t.name) })
    if (service === '/rosapi/get_topic_type') {
      const t = DEMO_TOPICS.find((t) => t.name === args.topic)
      return Promise.resolve({ type: t ? t.type : '' })
    }
    if (service === '/rosapi/get_param' || service === '/rosapi/has_param') {
      if (args.name === '/robot_description') return Promise.resolve(service.endsWith('has_param') ? { exists: true } : { value: this.urdf })
      return Promise.resolve(service.endsWith('has_param') ? { exists: false } : { value: null })
    }
    return Promise.reject(new Error('demo: unknown service ' + service))
  }

  getTopics() {
    return Promise.resolve(DEMO_TOPICS.map((t) => ({ ...t })))
  }

  getParam(name) {
    return this.callService('/rosapi/get_param', 'rosapi_msgs/srv/GetParam', { name }).then((r) => r.value)
  }

  // ---------- nav ----------

  setGoal(x, y, q) {
    let yaw = 0
    if (q) yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    this.goal = { x, y, yaw }
    this.goalCount++
    this.goalId = Array.from({ length: 16 }, () => Math.floor(Math.random() * 256))
    this.status = [{ goal_info: { goal_id: { uuid: this.goalId }, stamp: nowStamp() }, goal_id: { uuid: this.goalId }, stamp: nowStamp(), status: 1 }]
    this.navStart = this.simTime
    this.path = findPath(this.cost, this.map, [this.x, this.y], [x, y])
    this._emit('/goal_pose', {
      header: { stamp: nowStamp(), frame_id: 'map' },
      pose: { position: { x, y, z: 0 }, orientation: yawToQuat(yaw) },
    })
    this.publishStatus()
  }

  cancelGoal() {
    if (!this.goal) return
    this.goal = null
    this.path = null
    if (this.status.length) this.status[this.status.length - 1].status = 5
    this.publishStatus()
  }

  publishStatus() {
    this._emit('/navigate_to_pose/_action/status', { status_list: this.status })
  }

  reseedParticles(x, y, q, spread) {
    let yaw = 0
    if (q) yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    this.particles = []
    for (let i = 0; i < 150; i++) {
      this.particles.push({ x: x + gauss() * spread, y: y + gauss() * spread, yaw: yaw + gauss() * spread * 2 })
    }
    this.spread = spread
  }

  // ---------- simulation ----------

  followPath() {
    const g = this.goal
    const distGoal = Math.hypot(g.x - this.x, g.y - this.y)
    if (distGoal < 0.1) {
      this.goal = null
      this.path = null
      if (this.status.length) this.status[this.status.length - 1].status = 4
      this.publishStatus()
      return [0, 0]
    }
    // 前视点
    let tx = g.x
    let ty = g.y
    if (this.path && this.path.length > 2) {
      for (const p of this.path) {
        if (Math.hypot(p[0] - this.x, p[1] - this.y) > 0.35) {
          tx = p[0]
          ty = p[1]
          break
        }
      }
    }
    let err = Math.atan2(ty - this.y, tx - this.x) - this.th
    err = ((err + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI
    const w = Math.max(-0.8, Math.min(0.8, 2.0 * err))
    const v = Math.abs(err) > 0.7 ? 0 : Math.min(0.3, 0.9 * distGoal) * Math.max(0, 1 - Math.abs(err) / 0.7)
    return [v, w]
  }

  tick() {
    const t = performance.now() / 1000
    const dt = Math.min(0.1, Math.max(0, t - this.last))
    this.last = t
    this.simTime += dt

    let v = 0
    let w = 0
    if (this.goal) [v, w] = this.followPath()
    else if (t - this.lastCmdAt < 0.4) [v, w] = [this.cmd.v, this.cmd.w]
    this.th = ((this.th + w * dt + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI
    const nx = this.x + v * Math.cos(this.th) * dt
    const ny = this.y + v * Math.sin(this.th) * dt
    if (!isOccupied(nx, ny)) {
      this.x = nx
      this.y = ny
    }
    this.v = v
    this.w = w
    this.wheelL += ((v - w * 0.14) / 0.05) * dt
    this.wheelR += ((v + w * 0.14) / 0.05) * dt

    // 粒子缓慢扩散，再向真值收敛（模拟 AMCL）
    this.spread = Math.min(0.3, this.spread + dt * 0.01)
    const k = dt * 0.6
    for (const p of this.particles) {
      p.x += (this.x - p.x) * k + gauss() * 0.01
      p.y += (this.y - p.y) * k + gauss() * 0.01
      p.yaw += (this.th - p.yaw) * k + gauss() * 0.02
    }

    const every = (hz) => {
      const key = hz
      this.acc[key] = (this.acc[key] || 0) + dt
      if (this.acc[key] >= 1 / hz) {
        this.acc[key] = 0
        return true
      }
      return false
    }

    const stamp = this.stamp()
    if (every(30)) {
      this._emit('/odom', this.odomMsg(stamp))
      this._emit('/tf', this.tfMsg(stamp))
      // 射线从雷达位置出发（车头前方 0.17 m，与 /tf_static 的 base_link->laser_frame 一致）
      this.lastRanges = raycast(this.x + 0.17 * Math.cos(this.th), this.y + 0.17 * Math.sin(this.th), this.th, 360, 4.0, 0.12, 0.004)
      this._emit('/scan', this.scanMsg(stamp))
      this._emit('/joint_states', {
        header: { stamp, frame_id: 'base_link' },
        name: ['wheel_left_joint', 'wheel_right_joint'],
        position: [this.wheelL, this.wheelR],
        velocity: [(this.v - this.w * 0.14) / 0.05, (this.v + this.w * 0.14) / 0.05],
        effort: [0, 0],
      })
    }
    if (every(20)) this._emit('/clock', { clock: stamp })
    if (every(2)) {
      this._emit('/global_costmap/costmap', this.gridMsg(this.map, this.cost, 'map'))
      this._emit('/local_costmap/costmap', this.gridMsg(cropCostmap(this.cost, this.map, this.x, this.y, 3.0), null, 'map', true))
      if (this.goal) {
        this.path = findPath(this.cost, this.map, [this.x, this.y], [this.goal.x, this.goal.y])
        this._emit('/plan', this.pathMsg(this.path, stamp))
        this._emit('/local_plan', this.pathMsg(this.path ? this.path.slice(0, 12) : null, stamp))
      }
    }
    if (every(5)) {
      this._emit('/demo/camera/image_raw', this.imageMsg())
      this._emit('/demo/points', this.cloudMsg())
      this._emit('/particlecloud', {
        header: { stamp, frame_id: 'map' },
        poses: this.particles.map((p) => ({ position: { x: p.x, y: p.y, z: 0 }, orientation: yawToQuat(p.yaw) })),
      })
      this._emit('/amcl_pose', {
        header: { stamp, frame_id: 'map' },
        pose: {
          pose: { position: { x: this.x + gauss() * 0.01, y: this.y + gauss() * 0.01, z: 0 }, orientation: yawToQuat(this.th) },
          covariance: [0.05, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0],
        },
      })
      if (this.goal) {
        const dist = Math.hypot(this.goal.x - this.x, this.goal.y - this.y)
        this._emit('/navigate_to_pose/_action/feedback', {
          header: { stamp, frame_id: 'map' },
          goal_id: { uuid: this.goalId },
          feedback: {
            current_pose: { header: { stamp, frame_id: 'map' }, pose: { position: { x: this.x, y: this.y, z: 0 }, orientation: yawToQuat(this.th) } },
            distance_remaining: dist,
            navigation_time: this.duration(this.simTime - this.navStart),
            estimated_time_remaining: this.duration(dist / 0.3),
            number_of_recoveries: 0,
          },
        })
        if (this.status.length && this.status[this.status.length - 1].status === 1) {
          this.status[this.status.length - 1].status = 2
          this.publishStatus()
        }
      }
    }
    if (every(1)) {
      this.battery = Math.max(0.05, this.battery - dt * 0.00002)
      this._emit('/battery_state', {
        header: { stamp, frame_id: '' },
        voltage: 11.6 + this.battery * 1.2,
        temperature: 0,
        current: -1.2,
        charge: 2.0 * this.battery,
        capacity: 2.0,
        design_capacity: 2.0,
        percentage: this.battery,
        power_supply_status: 2,
        power_supply_health: 0,
        power_supply_technology: 3,
        present: true,
        cell_voltage: [],
        cell_temperature: [],
        location: '',
        serial_number: '',
      })
    }
  }

  stamp() {
    const sec = Math.floor(this.simTime)
    return { sec, nanosec: Math.round((this.simTime - sec) * 1e9) }
  }

  duration(s) {
    const sec = Math.floor(s)
    return { sec, nanosec: Math.round((s - sec) * 1e9) }
  }

  odomMsg(stamp) {
    return {
      header: { stamp, frame_id: 'odom' },
      child_frame_id: 'base_link',
      pose: { pose: { position: { x: this.x, y: this.y, z: 0 }, orientation: yawToQuat(this.th) }, covariance: new Array(36).fill(0) },
      twist: { twist: { linear: { x: this.v, y: 0, z: 0 }, angular: { x: 0, y: 0, z: this.w } }, covariance: new Array(36).fill(0) },
    }
  }

  tfMsg(stamp) {
    // 与真实系统一致：AMCL 发布 map->odom（这里取接近单位阵的小偏移），tf_bridge 发布 odom->base_link
    return {
      transforms: [
        {
          header: { stamp, frame_id: 'map' },
          child_frame_id: 'odom',
          transform: { translation: { x: 0.03, y: -0.02, z: 0 }, rotation: yawToQuat(0.01) },
        },
        {
          header: { stamp, frame_id: 'odom' },
          child_frame_id: 'base_link',
          transform: { translation: { x: this.x, y: this.y, z: 0 }, rotation: yawToQuat(this.th) },
        },
      ],
    }
  }

  scanMsg(stamp) {
    return {
      header: { stamp, frame_id: 'laser_frame' },
      angle_min: -Math.PI,
      angle_max: Math.PI,
      angle_increment: (2 * Math.PI) / 360,
      time_increment: 0,
      scan_time: 1 / 30,
      range_min: 0.12,
      range_max: 4.0,
      ranges: Array.from(this.lastRanges || raycast(this.x + 0.17 * Math.cos(this.th), this.y + 0.17 * Math.sin(this.th), this.th, 360, 4.0, 0.12, 0.004)),
      intensities: [],
    }
  }

  mapMsg() {
    return this.gridMsg(this.map, null, 'map')
  }

  /** grid: {width,height,resolution,origin,data}；cost: 代价 Uint8Array（0..255）或 null（占据值 -1/0/100） */
  gridMsg(grid, cost, frame, asBase64 = false) {
    let payload
    if (cost) {
      const bytes = cost instanceof Uint8Array ? cost : new Uint8Array(cost)
      // Nav2 代价地图以 int8[] 发布，128..255 在 JSON 里表现为负数；rosbridge 也可能给 base64
      payload = asBase64 ? b64FromBytes(bytes) : Array.from(new Int8Array(bytes.buffer))
    } else {
      payload = Array.from(grid.data)
    }
    return {
      header: { stamp: this.stamp(), frame_id: frame },
      info: {
        map_load_time: { sec: 0, nanosec: 0 },
        resolution: grid.resolution,
        width: grid.width,
        height: grid.height,
        origin: { position: { x: grid.origin.x, y: grid.origin.y, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
      },
      data: payload,
    }
  }

  pathMsg(pts, stamp) {
    const poses = (pts || []).map(([x, y]) => ({ header: { stamp, frame_id: 'map' }, pose: { position: { x, y, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } }))
    return { header: { stamp, frame_id: 'map' }, poses }
  }

  publishStatic() {
    this._tfStatic = {
      transforms: [
        {
          header: { stamp: { sec: 0, nanosec: 0 }, frame_id: 'base_link' },
          child_frame_id: 'laser_frame',
          transform: { translation: { x: 0.17, y: 0, z: 0.12 }, rotation: { x: 0, y: 0, z: 0, w: 1 } },
        },
      ],
    }
    this._emit('/tf_static', this._tfStatic)
  }

  // ---------- 通用可视化演示：Marker / Image / PointCloud2 ----------

  /** 演示用 MarkerArray：覆盖箭头、立方体、球、圆柱、折线、点集 */
  markerMsg() {
    const q = { x: 0, y: 0, z: 0, w: 1 }
    const P = (x, y) => ({ x, y, z: 0 })
    const mk = (id, type, extra) => ({
      header: { stamp: this.stamp(), frame_id: 'map' },
      ns: 'demo',
      id,
      type,
      action: 0,
      pose: { position: P(0, 0), orientation: q },
      color: { r: 1, g: 1, b: 1, a: 0.9 },
      scale: { x: 0.1, y: 0.1, z: 0.1 },
      lifetime: { sec: 0, nanosec: 0 },
      ...extra,
    })
    return {
      markers: [
        mk(0, 0, { points: [P(1.6, 1.5), P(2.3, 1.5)], color: { r: 0.1, g: 0.9, b: 0.2, a: 1 }, scale: { x: 0.06, y: 0.06, z: 0.06 } }),
        mk(1, 2, { pose: { position: P(-2.0, 1.6, 0.15), orientation: q }, scale: { x: 0.3, y: 0.3, z: 0.3 }, color: { r: 0.2, g: 0.4, b: 1, a: 0.8 } }),
        mk(2, 3, { pose: { position: P(-2.0, 1.0, 0.15), orientation: q }, scale: { x: 0.3, y: 0.3, z: 0.3 }, color: { r: 1, g: 0.2, b: 0.2, a: 0.8 } }),
        mk(3, 4, { pose: { position: P(-2.0, 0.4, 0.1), orientation: q }, scale: { x: 0.2, y: 0.2, z: 0.2 }, color: { r: 1, g: 0.8, b: 0.1, a: 0.8 } }),
        mk(4, 5, { points: [P(1.6, -1.9), P(2.5, -1.9), P(2.5, -1.2), P(1.6, -1.2), P(1.6, -1.9)], scale: { x: 0.04, y: 0, z: 0 }, color: { r: 0.9, g: 0.2, b: 0.9, a: 1 } }),
        mk(5, 8, { points: Array.from({ length: 12 }, (_, i) => P(-0.4 + i * 0.07, -2.1 + 0.1 * Math.sin(i))), scale: { x: 0.05, y: 0, z: 0 }, color: { r: 1, g: 1, b: 0.2, a: 1 } }),
      ],
    }
  }

  /** 演示用 rgb8 图像：渐变背景 + 随时间移动的圆 */
  imageMsg() {
    const w = 160
    const h = 120
    const bytes = new Uint8Array(w * h * 3)
    const cx = w / 2 + Math.cos(this.simTime) * 40
    const cy = h / 2 + Math.sin(this.simTime * 1.3) * 25
    for (let y = 0; y < h; y++) {
      for (let x = 0; x < w; x++) {
        const o = (y * w + x) * 3
        const d = Math.hypot(x - cx, y - cy)
        if (d < 14) {
          bytes[o] = 230
          bytes[o + 1] = 60
          bytes[o + 2] = 60
        } else {
          bytes[o] = 40 + (x / w) * 60
          bytes[o + 1] = 60 + (y / h) * 80
          bytes[o + 2] = 120
        }
      }
    }
    return {
      header: { stamp: this.stamp(), frame_id: 'camera_link' },
      height: h,
      width: w,
      encoding: 'rgb8',
      is_bigendian: 0,
      step: w * 3,
      data: b64FromBytes(bytes),
    }
  }

  /** 演示用 PointCloud2：把激光点抬高成带随机高度的"3D 雷达"点云（xyz float32，小端） */
  cloudMsg() {
    const ranges = this.lastRanges || []
    const n = ranges.length
    const step = 12
    const buf = new ArrayBuffer(n * step)
    const view = new DataView(buf)
    for (let i = 0; i < n; i++) {
      const r = ranges[i]
      const a = -Math.PI + (2 * Math.PI * i) / n
      const o = i * step
      view.setFloat32(o, this.x + r * Math.cos(a + this.th), true)
      view.setFloat32(o + 4, this.y + r * Math.sin(a + this.th), true)
      view.setFloat32(o + 8, 0.1 + 0.4 * Math.abs(Math.sin(i * 0.37)), true)
    }
    const bytes = new Uint8Array(buf)
    return {
      header: { stamp: this.stamp(), frame_id: 'map' },
      height: 1,
      width: n,
      fields: [
        { name: 'x', offset: 0, datatype: 7, count: 1 },
        { name: 'y', offset: 4, datatype: 7, count: 1 },
        { name: 'z', offset: 8, datatype: 7, count: 1 },
      ],
      is_bigendian: false,
      point_step: step,
      row_step: n * step,
      data: b64FromBytes(bytes),
      is_dense: true,
    }
  }
}

function gauss() {
  let u = 0
  let v = 0
  while (u === 0) u = Math.random()
  while (v === 0) v = Math.random()
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v)
}

export const LATCHED_TOPICS = new Set(['/map', '/tf_static', '/global_costmap/costmap', '/local_costmap/costmap', '/demo/markers'])

export const DEMO_TOPICS = [
  { name: '/map', type: 'nav_msgs/msg/OccupancyGrid' },
  { name: '/global_costmap/costmap', type: 'nav_msgs/msg/OccupancyGrid' },
  { name: '/local_costmap/costmap', type: 'nav_msgs/msg/OccupancyGrid' },
  { name: '/scan', type: 'sensor_msgs/msg/LaserScan' },
  { name: '/demo/points', type: 'sensor_msgs/msg/PointCloud2' },
  { name: '/demo/camera/image_raw', type: 'sensor_msgs/msg/Image' },
  { name: '/demo/markers', type: 'visualization_msgs/msg/MarkerArray' },
  { name: '/plan', type: 'nav_msgs/msg/Path' },
  { name: '/local_plan', type: 'nav_msgs/msg/Path' },
  { name: '/particlecloud', type: 'geometry_msgs/msg/PoseArray' },
  { name: '/amcl_pose', type: 'geometry_msgs/msg/PoseWithCovarianceStamped' },
  { name: '/goal_pose', type: 'geometry_msgs/msg/PoseStamped' },
  { name: '/initialpose', type: 'geometry_msgs/msg/PoseWithCovarianceStamped' },
  { name: '/tf', type: 'tf2_msgs/msg/TFMessage' },
  { name: '/tf_static', type: 'tf2_msgs/msg/TFMessage' },
  { name: '/odom', type: 'nav_msgs/msg/Odometry' },
  { name: '/joint_states', type: 'sensor_msgs/msg/JointState' },
  { name: '/battery_state', type: 'sensor_msgs/msg/BatteryState' },
  { name: '/clock', type: 'rosgraph_msgs/msg/Clock' },
  { name: '/cmd_vel', type: 'geometry_msgs/msg/Twist' },
  { name: '/navigate_to_pose/_action/status', type: 'action_msgs/msg/GoalStatusArray' },
  { name: '/navigate_to_pose/_action/feedback', type: 'nav2_msgs/action/NavigateToPose_FeedbackMessage' },
]

export { ROOM, BOXES }
