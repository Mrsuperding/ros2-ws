// 演示用房间几何：与 src/maturo_map/maturo_map/sim_world.py 的 6x5 m 房间 + 三件家具一致。
// 纯逻辑：占据栅格生成、2D 射线投射（ray-AABB）、膨胀代价地图、BFS 寻路。

export const ROOM = { hx: 3.0, hy: 2.5 }
// 与 sim_world.py boxes 一致：[cx, cy, sx, sy]
export const BOXES = [
  { cx: -1.2, cy: 0.6, sx: 0.8, sy: 0.8 },
  { cx: 1.4, cy: -0.6, sx: 0.6, sy: 1.2 },
  { cx: 0.2, cy: 1.6, sx: 0.3, sy: 0.3 },
]
// 墙体厚度 0.4（sim_world 网格范围 -3.4..3.4 / -2.9..2.9，|x|>hx 或 |y|>hy 即墙）
export const WALL_T = 0.4
export const EXT = { x: ROOM.hx + WALL_T, y: ROOM.hy + WALL_T }

/** 所有实心矩形 [xmin, xmax, ymin, ymax]（墙 + 家具） */
export function solidRects() {
  const { hx, hy } = ROOM
  const E = EXT
  const rects = [
    [-E.x, -hx, -E.y, E.y],
    [hx, E.x, -E.y, E.y],
    [-E.x, E.x, hy, E.y],
    [-E.x, E.x, -E.y, -hy],
  ]
  for (const b of BOXES) rects.push([b.cx - b.sx / 2, b.cx + b.sx / 2, b.cy - b.sy / 2, b.cy + b.sy / 2])
  return rects
}

export function isOccupied(x, y) {
  for (const [x0, x1, y0, y1] of solidRects()) if (x >= x0 && x <= x1 && y >= y0 && y <= y1) return true
  return false
}

/** 射线与轴对齐矩形求交，返回最近距离 t（无交点返回 Infinity） */
export function rayRects(px, py, dx, dy, rects) {
  let best = Infinity
  for (let i = 0; i < rects.length; i++) {
    const [x0, x1, y0, y1] = rects[i]
    let tmin = -Infinity
    let tmax = Infinity
    // x slab
    if (Math.abs(dx) < 1e-12) {
      if (px < x0 || px > x1) continue
    } else {
      let t1 = (x0 - px) / dx
      let t2 = (x1 - px) / dx
      if (t1 > t2) [t1, t2] = [t2, t1]
      tmin = Math.max(tmin, t1)
      tmax = Math.min(tmax, t2)
    }
    // y slab
    if (Math.abs(dy) < 1e-12) {
      if (py < y0 || py > y1) continue
    } else {
      let t1 = (y0 - py) / dy
      let t2 = (y1 - py) / dy
      if (t1 > t2) [t1, t2] = [t2, t1]
      tmin = Math.max(tmin, t1)
      tmax = Math.min(tmax, t2)
    }
    if (tmax >= tmin && tmax >= 0) {
      const t = tmin >= 0 ? tmin : tmax
      if (t < best) best = t
    }
  }
  return best
}

/** 360 线激光：返回 ranges（Float32Array，angle_min=-pi，increment=2pi/n） */
export function raycast(x, y, theta, nRays = 360, rangeMax = 4.0, rangeMin = 0.12, noise = 0) {
  const rects = solidRects()
  const ranges = new Float32Array(nRays)
  for (let i = 0; i < nRays; i++) {
    const a = -Math.PI + (2 * Math.PI * i) / nRays + theta
    let t = rayRects(x, y, Math.cos(a), Math.sin(a), rects)
    if (!Number.isFinite(t)) t = rangeMax
    if (noise > 0) t += (Math.random() - 0.5) * 2 * noise
    ranges[i] = Math.min(rangeMax, Math.max(rangeMin, t))
  }
  return ranges
}

/**
 * 生成 /map 风格的 OccupancyGrid 数据。
 * 返回 {width, height, resolution, origin:{x,y}, data:Int8Array}；行 0 为 y 最大处（与 map_server 一致）。
 */
export function buildMap(res = 0.05, margin = 0.2) {
  const ex = EXT.x + margin
  const ey = EXT.y + margin
  const width = Math.round((2 * ex) / res)
  const height = Math.round((2 * ey) / res)
  const origin = { x: -ex, y: -ey }
  const data = new Int8Array(width * height)
  for (let r = 0; r < height; r++) {
    const y = origin.y + (height - r - 0.5) * res
    for (let c = 0; c < width; c++) {
      const x = origin.x + (c + 0.5) * res
      const inside = Math.abs(x) <= EXT.x && Math.abs(y) <= EXT.y
      data[r * width + c] = inside ? (isOccupied(x, y) ? 100 : 0) : -1
    }
  }
  return { width, height, resolution: res, origin, data }
}

/**
 * 由占据情况生成 Nav2 风格代价地图（0..255）：
 *   障碍 100（lethal），机器人半径内 99（inscribed），膨胀半径内线性衰减到 1，其余 0。
 * grid: {width,height,resolution,origin}；data 为 Int8Array 占据值（-1 未知）。
 */
export function buildCostmap(grid, robotRadius = 0.18, inflationRadius = 0.4) {
  const { width: w, height: h, resolution: res, origin } = grid
  const src = grid.data
  const out = new Uint8Array(w * h)
  const rCells = Math.ceil(inflationRadius / res)
  for (let r = 0; r < h; r++) {
    for (let c = 0; c < w; c++) {
      const i = r * w + c
      if (src[i] === 255 || src[i] < 0) {
        out[i] = 255
        continue
      }
      if (src[i] >= 65) {
        out[i] = 100
        continue
      }
      // 到最近障碍的格距（切比雪夫距离近似）
      let dmin = Infinity
      for (let dr = -rCells; dr <= rCells; dr++) {
        const rr = r + dr
        if (rr < 0 || rr >= h) continue
        for (let dc = -rCells; dc <= rCells; dc++) {
          const cc = c + dc
          if (cc < 0 || cc >= w) continue
          if (src[rr * w + cc] >= 65) {
            const d = Math.hypot(dr, dc)
            if (d < dmin) dmin = d
          }
        }
      }
      if (!Number.isFinite(dmin)) continue
      const dm = dmin * res
      if (dm <= robotRadius) out[i] = 99
      else if (dm <= inflationRadius) out[i] = Math.max(1, Math.round(99 * (1 - (dm - robotRadius) / (inflationRadius - robotRadius))))
    }
  }
  return out
}

/** 从代价地图切出以 (cx, cy) 为中心、边长 size 的局部窗口（越界记 255 未知） */
export function cropCostmap(cost, grid, cx, cy, size = 3.0) {
  const { width: w, height: h, resolution: res, origin } = grid
  const n = Math.round(size / res)
  const out = new Uint8Array(n * n)
  const ox = cx - size / 2
  const oy = cy - size / 2
  for (let r = 0; r < n; r++) {
    // 输出行 0 是窗口顶部（y 最大）
    const y = oy + (n - r - 0.5) * res
    for (let c = 0; c < n; c++) {
      const x = ox + (c + 0.5) * res
      const sc = Math.floor((x - origin.x) / res)
      const sr = h - 1 - Math.floor((y - origin.y) / res)
      out[r * n + c] = sc < 0 || sc >= w || sr < 0 || sr >= h ? 255 : cost[sr * w + sc]
    }
  }
  return { width: n, height: n, resolution: res, origin: { x: ox, y: oy }, data: out }
}

/** BFS 在可通行格子（cost < 99）上寻路，返回世界坐标折线 [[x,y],...]；不可达返回 null */
export function findPath(cost, grid, start, goal) {
  const { width: w, height: h, resolution: res, origin } = grid
  const toCell = (x, y) => [Math.floor((x - origin.x) / res), h - 1 - Math.floor((y - origin.y) / res)]
  const toWorld = (c, r) => [origin.x + (c + 0.5) * res, origin.y + (h - r - 0.5) * res]
  const passable = (c, r) => c >= 0 && c < w && r >= 0 && r < h && cost[r * w + c] < 99
  let [sc, sr] = toCell(start[0], start[1])
  let [gc, gr] = toCell(goal[0], goal[1])
  if (!passable(gc, gr)) {
    // 目标落在障碍里：找最近可通行格
    let best = null
    let bd = Infinity
    for (let dr = -4; dr <= 4; dr++)
      for (let dc = -4; dc <= 4; dc++) {
        if (passable(gc + dc, gr + dr)) {
          const d = dc * dc + dr * dr
          if (d < bd) {
            bd = d
            best = [gc + dc, gr + dr]
          }
        }
      }
    if (!best) return null
    ;[gc, gr] = best
  }
  if (!passable(sc, sr)) {
    let best = null
    let bd = Infinity
    for (let dr = -4; dr <= 4; dr++)
      for (let dc = -4; dc <= 4; dc++) {
        if (passable(sc + dc, sr + dr)) {
          const d = dc * dc + dr * dr
          if (d < bd) {
            bd = d
            best = [sc + dc, sr + dr]
          }
        }
      }
    if (!best) return null
    ;[sc, sr] = best
  }
  const prev = new Int32Array(w * h).fill(-1)
  const seen = new Uint8Array(w * h)
  const q = [sr * w + sc]
  seen[sr * w + sc] = 1
  const gi = gr * w + gc
  let head = 0
  const dirs = [1, -1, w, -w, w + 1, w - 1, -w + 1, -w - 1]
  while (head < q.length) {
    const cur = q[head++]
    if (cur === gi) break
    const c = cur % w
    const r = (cur - c) / w
    for (const d of dirs) {
      const nxt = cur + d
      const nc = nxt % w
      const nr = (nxt - nc) / w
      if (nc < 0 || nc >= w || nr < 0 || nr >= h) continue
      if (Math.abs(nc - c) > 1 || Math.abs(nr - r) > 1) continue
      if (seen[nxt] || !passable(nc, nr)) continue
      // 对角穿墙检查
      if (d === w + 1 || d === w - 1 || d === -w + 1 || d === -w - 1) {
        if (!passable(c, nr) || !passable(nc, r)) continue
      }
      seen[nxt] = 1
      prev[nxt] = cur
      q.push(nxt)
    }
  }
  if (!seen[gi]) return null
  const pts = []
  let cur = gi
  while (cur !== -1) {
    pts.push(toWorld(cur % w, Math.floor(cur / w)))
    if (cur === sr * w + sc) break
    cur = prev[cur]
  }
  pts.reverse()
  pts[0] = [start[0], start[1]]
  pts.push([goal[0], goal[1]])
  return pts
}
