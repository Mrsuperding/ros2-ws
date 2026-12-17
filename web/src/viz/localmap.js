// 浏览器端实时占据栅格：用激光扫描 + 传感器位姿逐帧"长出"地图（对数几率更新 + 栅格射线投射）。
// 用于"从头建图"显示模式：不依赖 slam_toolbox 的累计地图，清空后能真实地看到地图一点点长出来。

const HIT = 0.85 // 命中：障碍证据
const MISS = -0.4 // 穿越：空闲证据
const CLAMP = 4
const OCC_THRESHOLD = 1.2 // 至少两次命中才判定为障碍，过滤单次抖动 / 噪声
const FREE_THRESHOLD = -0.4

export class LocalOccupancyGrid {
  /**
   * @param opts {resolution, size, originX, originY, frame}
   */
  constructor(opts = {}) {
    this.resolution = opts.resolution || 0.05
    this.size = opts.size || 800 // 每边格数：800 x 0.05 = 40 m
    this.originX = opts.originX ?? -this.size * this.resolution / 2
    this.originY = opts.originY ?? -this.size * this.resolution / 2
    this.frame = opts.frame || 'map'
    this.reset()
  }

  reset() {
    const n = this.size * this.size
    this.logOdds = new Float32Array(n)
    this.seen = new Uint8Array(n) // 是否有过观测（用于包围盒 / 统计）
    this.known = 0
    this.scans = 0
    this.minC = this.size
    this.minR = this.size
    this.maxC = -1
    this.maxR = -1
  }

  /** 世界坐标 -> 栅格列 / 行（行 0 为 y 最大处，与 map_server 一致）；越界返回 null */
  toCell(x, y) {
    const c = Math.floor((x - this.originX) / this.resolution)
    const r = this.size - 1 - Math.floor((y - this.originY) / this.resolution)
    if (c < 0 || r < 0 || c >= this.size || r >= this.size) return null
    return { c, r }
  }

  _update(c, r, delta) {
    const i = r * this.size + c
    let v = this.logOdds[i] + delta
    if (v > CLAMP) v = CLAMP
    else if (v < -CLAMP) v = -CLAMP
    this.logOdds[i] = v
    if (!this.seen[i]) {
      this.seen[i] = 1
      this.known++
      if (c < this.minC) this.minC = c
      if (c > this.maxC) this.maxC = c
      if (r < this.minR) this.minR = r
      if (r > this.maxR) this.maxR = r
    }
  }

  /**
   * 融合一帧激光。
   * @param ranges 距离数组
   * @param angleMin / angleIncrement 弧度
   * @param rangeMin / rangeMax 消息携带的量程
   * @param pose 传感器在地图坐标系中的平面位姿 {x, y, yaw}
   * @param opts {minRange} 忽略小于该距离的命中（通常是打到了机器人自身），默认 0.25 m
   */
  integrateScan(ranges, angleMin, angleIncrement, rangeMin, rangeMax, pose, opts = {}) {
    if (!ranges || !pose) return 0
    const start = this.toCell(pose.x, pose.y)
    if (!start) return 0
    const minR = Math.max(rangeMin || 0, opts.minRange ?? 0.25)
    const maxR = rangeMax || Infinity
    let hits = 0
    const n = ranges.length
    for (let i = 0; i < n; i++) {
      const r = ranges[i]
      // 过滤：无效值、打到机器人自身的超近距、以及无量程返回（距离达到最大量程）
      if (!(r >= minR) || !(r < maxR - 1e-6)) continue
      const a = angleMin + i * angleIncrement + pose.yaw
      const ex = pose.x + r * Math.cos(a)
      const ey = pose.y + r * Math.sin(a)
      const end = this.toCell(ex, ey)
      if (!end) continue
      this._ray(start.c, start.r, end.c, end.r)
      hits++
    }
    if (hits) this.scans++
    return hits
  }

  /** 栅格射线（Bresenham）：起点到终点前一格记为穿越，终点记为命中 */
  _ray(c0, r0, c1, r1) {
    let dc = Math.abs(c1 - c0)
    let dr = Math.abs(r1 - r0)
    const sc = c0 < c1 ? 1 : -1
    const sr = r0 < r1 ? 1 : -1
    let err = dc - dr
    let c = c0
    let r = r0
    for (let guard = 0; guard < 4096; guard++) {
      const last = c === c1 && r === r1
      this._update(c, r, last ? HIT : MISS)
      if (last) break
      const e2 = 2 * err
      if (e2 > -dr) {
        err -= dr
        c += sc
      }
      if (e2 < dc) {
        err += dc
        r += sr
      }
    }
  }

  /** 已观测区域的世界坐标包围盒 {minX, minY, maxX, maxY}；无观测返回 null */
  bounds() {
    if (this.known === 0) return null
    return {
      minX: this.originX + this.minC * this.resolution,
      maxX: this.originX + (this.maxC + 1) * this.resolution,
      minY: this.originY + (this.size - 1 - this.maxR) * this.resolution,
      maxY: this.originY + (this.size - this.minR) * this.resolution,
    }
  }

  /** 转成 nav_msgs/OccupancyGrid 形状的消息（data: Int8Array，-1 未知 / 0 空闲 / 100 占据） */
  toMessage(stamp) {
    const n = this.size * this.size
    const data = new Int8Array(n)
    for (let i = 0; i < n; i++) {
      const v = this.logOdds[i]
      if (!this.seen[i]) data[i] = -1
      else if (v > OCC_THRESHOLD) data[i] = 100
      else if (v < FREE_THRESHOLD) data[i] = 0
      else data[i] = -1
    }
    return {
      __local: true, // 标记为浏览器端构建：显示层把未知格画成透明
      header: { stamp: stamp || { sec: 0, nanosec: 0 }, frame_id: this.frame },
      info: {
        map_load_time: { sec: 0, nanosec: 0 },
        resolution: this.resolution,
        width: this.size,
        height: this.size,
        origin: { position: { x: this.originX, y: this.originY, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
      },
      data,
    }
  }
}
