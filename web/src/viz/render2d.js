// 2D 画布渲染器：按显示列表把各类消息画到 canvas 上（RViz 风格俯视图）。
// 坐标约定：世界 x 向右、y 向上（ROS 地图系），屏幕 y 向下。
import { msgs, tf, state, mapState, currentMap } from '../ros/store.js'
import { decodeGrid, quatToYaw } from './geom.js'
import { buildCostmapPalette, buildMapPalette, gridToPalette, hexToRgba, hexToRgb } from './colormap.js'
import { decodePointCloud2 } from './pointcloud.js'

// ---------- 坐标 ----------

/** 实际使用的固定坐标系：若 odom 无法变换到期望坐标系（例如还没有 map->odom），退回 odom */
export function effectiveFixed(fixed) {
  if (fixed === 'odom') return 'odom'
  return tf.chain('odom', fixed) ? fixed : 'odom'
}

/** 某坐标系在固定坐标系中的平面位姿；TF 不可用时对车体系退回 /odom 位姿 */
export function poseOf(frame, eff) {
  if (!frame) frame = eff
  if (frame === eff) return { x: 0, y: 0, yaw: 0 }
  const p = tf.pose2DIn(frame, eff)
  if (p) return p
  if (['base_link', 'base_footprint', 'laser_frame'].includes(frame)) {
    const b = state.odom
    if (!Number.isFinite(b.x)) return null
    if (frame === 'laser_frame') return { x: b.x + 0.17 * Math.cos(b.yaw), y: b.y + 0.17 * Math.sin(b.yaw), yaw: b.yaw }
    return { x: b.x, y: b.y, yaw: b.yaw }
  }
  return null
}

function makeXf(view, w, h) {
  const X = (x) => (x - view.cx) * view.scale + w / 2
  const Y = (y) => -(y - view.cy) * view.scale + h / 2
  return { X, Y }
}

// ---------- 基础图元 ----------

function drawArrow(ctx, sx, sy, yaw, len, color, lineW = 2) {
  const head = Math.max(4, len * 0.35)
  ctx.save()
  ctx.translate(sx, sy)
  ctx.rotate(-yaw)
  ctx.strokeStyle = color
  ctx.fillStyle = color
  ctx.lineWidth = lineW
  ctx.lineCap = 'round'
  ctx.beginPath()
  ctx.moveTo(0, 0)
  ctx.lineTo(len - head * 0.6, 0)
  ctx.stroke()
  ctx.beginPath()
  ctx.moveTo(len, 0)
  ctx.lineTo(len - head, -head * 0.55)
  ctx.lineTo(len - head, head * 0.55)
  ctx.closePath()
  ctx.fill()
  ctx.restore()
}

function drawEllipse(ctx, sx, sy, yaw, a, b, color) {
  ctx.save()
  ctx.translate(sx, sy)
  ctx.rotate(-yaw)
  ctx.strokeStyle = color
  ctx.lineWidth = 1.5
  ctx.beginPath()
  ctx.ellipse(0, 0, a, b, 0, 0, Math.PI * 2)
  ctx.stroke()
  ctx.restore()
}

/** 位姿协方差 (x,y,yaw) 2x2 -> 椭圆半轴长(米)与朝向 */
export function covarianceEllipse(cov, scale = 3) {
  if (!cov || cov.length < 35) return null
  const a = cov[0]
  const b = cov[1]
  const d = cov[7]
  const tr = a + d
  const det = a * d - b * b
  if (!(tr > 0) || det < 0) return null
  const l1 = tr / 2 + Math.sqrt(Math.max(0, (tr * tr) / 4 - det))
  const l2 = tr / 2 - Math.sqrt(Math.max(0, (tr * tr) / 4 - det))
  const ang = Math.abs(b) < 1e-12 ? (a >= d ? 0 : Math.PI / 2) : Math.atan2(l1 - a, b)
  return { a: Math.sqrt(Math.max(0, l1)) * scale, b: Math.sqrt(Math.max(0, l2)) * scale, yaw: ang }
}

// ---------- 各类图层 ----------

function drawGrid(ctx, view, w, h, props) {
  const { X, Y } = makeXf(view, w, h)
  const cell = props.cellSize || 1
  if (cell * view.scale < 6) return
  const x0 = view.cx - w / 2 / view.scale
  const x1 = view.cx + w / 2 / view.scale
  const y0 = view.cy - h / 2 / view.scale
  const y1 = view.cy + h / 2 / view.scale
  ctx.lineWidth = 1
  ctx.strokeStyle = hexToRgba(props.color || '#6b7280', 0.5)
  ctx.beginPath()
  for (let x = Math.floor(x0 / cell) * cell; x <= x1; x += cell) {
    const sx = Math.round(X(x)) + 0.5
    ctx.moveTo(sx, 0)
    ctx.lineTo(sx, h)
  }
  for (let y = Math.floor(y0 / cell) * cell; y <= y1; y += cell) {
    const sy = Math.round(Y(y)) + 0.5
    ctx.moveTo(0, sy)
    ctx.lineTo(w, sy)
  }
  ctx.stroke()
  // 每 5 格一条主轴线
  ctx.strokeStyle = hexToRgba(props.color || '#6b7280', 0.9)
  ctx.beginPath()
  const major = cell * 5
  for (let x = Math.floor(x0 / major) * major; x <= x1; x += major) {
    const sx = Math.round(X(x)) + 0.5
    ctx.moveTo(sx, 0)
    ctx.lineTo(sx, h)
  }
  for (let y = Math.floor(y0 / major) * major; y <= y1; y += major) {
    const sy = Math.round(Y(y)) + 0.5
    ctx.moveTo(0, sy)
    ctx.lineTo(w, sy)
  }
  ctx.stroke()
}

/** OccupancyGrid -> 离屏 canvas（按消息身份 + 属性缓存） */
function gridCanvas(cache, msg, kind, props) {
  const key = kind + '|' + (props.colorScheme || '') + '|' + props.alpha
  if (cache.msg === msg && cache.key === key && cache.canvas) return cache.canvas
  const info = msg.info
  if (!info || !msg.data) return null
  const W = info.width
  const H = info.height
  const data = decodeGrid(msg.data)
  if (data.length !== W * H) return null
  const img = new ImageData(W, H)
  const pal = kind === 'costmap' ? buildCostmapPalette(props.alpha) : buildMapPalette(props.colorScheme, props.alpha)
  if (msg.__local) pal[255 * 4 + 3] = 0 // 浏览器端实时构建的地图：未知格透明，突出"长出来"的部分
  gridToPalette(data, pal, img.data)
  const cv = document.createElement('canvas')
  cv.width = W
  cv.height = H
  cv.getContext('2d').putImageData(img, 0, 0)
  cache.msg = msg
  cache.key = key
  cache.canvas = cv
  return cv
}

function drawGridLayer(ctx, view, w, h, msg, kind, props, eff, cache) {
  const cv = gridCanvas(cache, msg, kind, props)
  if (!cv) return
  const info = msg.info
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose) return
  const { X, Y } = makeXf(view, w, h)
  const res = info.resolution
  const ox = info.origin.position.x
  const oy = info.origin.position.y
  const pxPerCell = res * view.scale
  ctx.save()
  ctx.translate(X(pose.x), Y(pose.y))
  ctx.rotate(-pose.yaw)
  ctx.scale(view.scale, -view.scale) // 之后按世界坐标（米）绘制，y 向上
  // 位图第 0 行对应地图 y 最大处（顶部）。画布已做 y 翻转，若直接 drawImage 位图会上下镜像，
  // 因此先移动到地图左上角，再局部翻转一次把位图"正"过来。
  const mw = info.width * res
  const mh = info.height * res
  ctx.translate(ox, oy + mh)
  ctx.scale(1, -1)
  ctx.imageSmoothingEnabled = pxPerCell < 2
  ctx.drawImage(cv, 0, 0, mw, mh)
  ctx.restore()
}

function scanPoints(msg, eff) {
  const frame = msg.header?.frame_id || 'laser_frame'
  const pose = poseOf(frame, eff)
  if (!pose) return null
  const pts = []
  const ranges = msg.ranges
  if (!ranges) return { pose, pts }
  const maxR = Number.isFinite(msg.range_max) && msg.range_max > 0 ? msg.range_max : Infinity
  const minR = Number.isFinite(msg.range_min) ? msg.range_min : 0
  const n = ranges.length
  for (let i = 0; i < n; i++) {
    const r = ranges[i]
    if (!Number.isFinite(r) || r < minR || r > maxR) continue
    const a = msg.angle_min + i * msg.angle_increment + pose.yaw
    pts.push(pose.x + r * Math.cos(a), pose.y + r * Math.sin(a))
  }
  return { pose, pts }
}

function drawLaserScan(ctx, view, w, h, msg, props, eff) {
  const { X, Y } = makeXf(view, w, h)
  const sp = scanPoints(msg, eff)
  if (!sp) return
  const color = props.color || '#ff3c3c'
  const style = props.style || 'points'
  const limit = props.maxRange > 0 ? props.maxRange : Infinity
  ctx.fillStyle = hexToRgba(color, props.alpha)
  ctx.strokeStyle = hexToRgba(color, (props.alpha ?? 1) * 0.45)
  const s = props.size || 3
  if (style !== 'points') {
    const ox = X(sp.pose.x)
    const oy = Y(sp.pose.y)
    ctx.lineWidth = 1
    ctx.beginPath()
    for (let i = 0; i < sp.pts.length; i += 2) {
      const dx = sp.pts[i] - sp.pose.x
      const dy = sp.pts[i + 1] - sp.pose.y
      if (Math.hypot(dx, dy) > limit) continue
      ctx.moveTo(ox, oy)
      ctx.lineTo(X(sp.pts[i]), Y(sp.pts[i + 1]))
    }
    ctx.stroke()
  }
  if (style !== 'rays') {
    const half = s / 2
    for (let i = 0; i < sp.pts.length; i += 2) {
      const dx = sp.pts[i] - sp.pose.x
      const dy = sp.pts[i + 1] - sp.pose.y
      if (Math.hypot(dx, dy) > limit) continue
      ctx.fillRect(X(sp.pts[i]) - half, Y(sp.pts[i + 1]) - half, s, s)
    }
  }
}

function drawPath(ctx, view, w, h, msg, props, eff) {
  const poses = msg.poses
  if (!poses || poses.length === 0) return
  const frame = msg.header?.frame_id
  const pose = poseOf(frame, eff)
  if (!pose) return
  const { X, Y } = makeXf(view, w, h)
  const tf2d = (p) => {
    const c = Math.cos(pose.yaw)
    const s = Math.sin(pose.yaw)
    return [pose.x + c * p.x - s * p.y, pose.y + s * p.x + c * p.y]
  }
  ctx.strokeStyle = props.color || '#19ff3c'
  ctx.lineWidth = props.lineWidth || 2
  ctx.lineJoin = 'round'
  ctx.lineCap = 'round'
  ctx.beginPath()
  let first = true
  const step = poses.length > 400 ? Math.ceil(poses.length / 400) : 1
  for (let i = 0; i < poses.length; i += step) {
    const [x, y] = tf2d(poses[i].pose.position)
    if (first) {
      ctx.moveTo(X(x), Y(y))
      first = false
    } else ctx.lineTo(X(x), Y(y))
  }
  ctx.stroke()
  if (props.showPoses) {
    for (let i = 0; i < poses.length; i += Math.max(1, Math.floor(poses.length / 20))) {
      const [x, y] = tf2d(poses[i].pose.position)
      drawArrow(ctx, X(x), Y(y), pose.yaw + quatToYaw(poses[i].pose.orientation), 14, props.color || '#19ff3c', 1.5)
    }
  }
}

function drawPoseArray(ctx, view, w, h, msg, props, eff) {
  const poses = msg.poses
  if (!poses) return
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose) return
  const { X, Y } = makeXf(view, w, h)
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  const color = props.color || '#ffffff'
  const size = props.size || 2
  if (props.style === 'arrows') {
    for (const p of poses) {
      const x = pose.x + c * p.position.x - s * p.position.y
      const y = pose.y + s * p.position.x + c * p.position.y
      drawArrow(ctx, X(x), Y(y), pose.yaw + quatToYaw(p.orientation), 10, color, 1)
    }
  } else {
    ctx.fillStyle = color
    const half = size / 2
    for (const p of poses) {
      const x = pose.x + c * p.position.x - s * p.position.y
      const y = pose.y + s * p.position.x + c * p.position.y
      ctx.fillRect(X(x) - half, Y(y) - half, size, size)
    }
  }
}

function drawPoseStamped(ctx, view, w, h, msg, props, eff, covariance = false) {
  const pp = msg.pose?.pose || msg.pose
  if (!pp?.position) return
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose) return
  const { X, Y } = makeXf(view, w, h)
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  const x = pose.x + c * pp.position.x - s * pp.position.y
  const y = pose.y + s * pp.position.x + c * pp.position.y
  const yaw = pose.yaw + quatToYaw(pp.orientation)
  const color = props.color || '#00e5ff'
  if (covariance && props.covariance && msg.pose?.covariance) {
    const e = covarianceEllipse(msg.pose.covariance)
    if (e) drawEllipse(ctx, X(x), Y(y), pose.yaw + e.yaw, e.a * view.scale, e.b * view.scale, color)
  }
  drawArrow(ctx, X(x), Y(y), yaw, Math.max(10, (props.size || 0.4) * view.scale), color, 2)
}

function drawOdometry(ctx, view, w, h, msg, props, eff, cache) {
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose) return
  const p = msg.pose?.pose?.position
  if (!p) return
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  const x = pose.x + c * p.x - s * p.y
  const y = pose.y + s * p.x + c * p.y
  const hist = (cache.hist = cache.hist || [])
  const last = hist[hist.length - 1]
  if (!last || Math.hypot(last.x - x, last.y - y) > 0.05) {
    hist.push({ x, y, yaw: pose.yaw + quatToYaw(msg.pose.pose.orientation) })
    const keep = Math.max(1, Math.floor(props.keep || 100))
    while (hist.length > keep) hist.shift()
  }
  const { X, Y } = makeXf(view, w, h)
  const color = props.color || '#ff9800'
  ctx.strokeStyle = hexToRgba(color, 0.6)
  ctx.lineWidth = 1
  ctx.beginPath()
  hist.forEach((q, i) => (i ? ctx.lineTo(X(q.x), Y(q.y)) : ctx.moveTo(X(q.x), Y(q.y))))
  ctx.stroke()
  const n = hist.length
  for (let i = 0; i < n; i += Math.max(1, Math.floor(n / 25))) {
    const q = hist[i]
    drawArrow(ctx, X(q.x), Y(q.y), q.yaw, 12, hexToRgba(color, 0.5 + (0.5 * i) / n), 1.5)
  }
}

function drawRange(ctx, view, w, h, msg, props, eff) {
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose || !Number.isFinite(msg.range)) return
  const { X, Y } = makeXf(view, w, h)
  const fov = msg.field_of_view || 0.3
  const maxR = msg.max_range || 1
  const minR = msg.min_range || 0
  ctx.save()
  ctx.translate(X(pose.x), Y(pose.y))
  ctx.rotate(-pose.yaw)
  ctx.fillStyle = hexToRgba(props.color || '#ffeb3b', 0.35)
  ctx.beginPath()
  ctx.arc(0, 0, msg.range * view.scale, -fov / 2, fov / 2)
  ctx.closePath()
  ctx.fill()
  ctx.strokeStyle = hexToRgba(props.color || '#ffeb3b', 0.8)
  ctx.setLineDash([4, 4])
  ctx.beginPath()
  ctx.arc(0, 0, maxR * view.scale, -fov / 2, fov / 2)
  ctx.stroke()
  if (minR > 0) {
    ctx.beginPath()
    ctx.arc(0, 0, minR * view.scale, -fov / 2, fov / 2)
    ctx.stroke()
  }
  ctx.restore()
}

function drawPolygon(ctx, view, w, h, msg, props, eff) {
  const pts = msg.polygon?.points
  if (!pts || pts.length === 0) return
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose) return
  const { X, Y } = makeXf(view, w, h)
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  ctx.strokeStyle = props.color || '#e040fb'
  ctx.lineWidth = props.lineWidth || 2
  ctx.beginPath()
  pts.forEach((p, i) => {
    const x = pose.x + c * p.x - s * p.y
    const y = pose.y + s * p.x + c * p.y
    if (i) ctx.lineTo(X(x), Y(y))
    else ctx.moveTo(X(x), Y(y))
  })
  ctx.closePath()
  ctx.stroke()
}

function drawGridCells(ctx, view, w, h, msg, props, eff) {
  const cells = msg.cells
  if (!cells || cells.length === 0) return
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose) return
  const { X, Y } = makeXf(view, w, h)
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  const cw = (msg.cell_width || 0.05) * view.scale
  const ch = (msg.cell_height || 0.05) * view.scale
  ctx.fillStyle = hexToRgba(props.color || '#ffffff', props.alpha ?? 1)
  for (const p of cells) {
    const x = pose.x + c * p.x - s * p.y
    const y = pose.y + s * p.x + c * p.y
    ctx.fillRect(X(x) - cw / 2, Y(y) - ch / 2, cw, ch)
  }
}

function drawTf(ctx, view, w, h, props, eff) {
  const { X, Y } = makeXf(view, w, h)
  const len = (props.scale || 0.3) * view.scale
  const font = Math.max(10, Math.min(13, view.scale * 0.12))
  ctx.font = `${font}px ui-monospace, Consolas, monospace`
  ctx.textBaseline = 'bottom'
  for (const f of tf.names()) {
    const p = poseOf(f, eff)
    if (!p) continue
    const sx = X(p.x)
    const sy = Y(p.y)
    if (sx < -50 || sy < -50 || sx > w + 50 || sy > h + 50) continue
    if (props.showAxes !== false) {
      drawArrow(ctx, sx, sy, p.yaw, len, '#ff3030', 1.5)
      drawArrow(ctx, sx, sy, p.yaw + Math.PI / 2, len, '#30ff30', 1.5)
    }
    if (props.showNames) {
      ctx.fillStyle = 'rgba(255,255,255,0.85)'
      ctx.fillText(f, sx + 4, sy - 4)
    }
  }
}

function markerColor(m) {
  const c = m.color
  if (c && (c.r + c.g + c.b + c.a) > 0) return `rgba(${Math.round(c.r * 255)},${Math.round(c.g * 255)},${Math.round(c.b * 255)},${c.a})`
  return 'rgba(255,255,255,0.9)'
}

/** 维护 (ns,id) -> marker 表，处理 ADD/MODIFY(0) / DELETE(1) / DELETEALL(2) */
function updateMarkers(table, markers) {
  if (!Array.isArray(markers)) return
  for (const m of markers) {
    const key = (m.ns || '') + '/' + (m.id ?? 0)
    if (m.action === 2) {
      table.clear()
      continue
    }
    if (m.action === 1) {
      table.delete(key)
      continue
    }
    table.set(key, m)
  }
}

function drawMarker(ctx, view, w, h, m, props, eff) {
  const pose = poseOf(m.header?.frame_id, eff)
  if (!pose) return
  const { X, Y } = makeXf(view, w, h)
  const p = m.pose?.position || { x: 0, y: 0 }
  const yaw = pose.yaw + quatToYaw(m.pose?.orientation)
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  const toW = (q) => {
    const lx = p.x + q.x
    const ly = p.y + q.y
    return [pose.x + c * lx - s * ly, pose.y + s * lx + c * ly]
  }
  const color = markerColor(m)
  const sc = m.scale || { x: 1, y: 1, z: 1 }
  const alpha = props.alpha ?? 1
  ctx.globalAlpha = alpha
  const center = toW({ x: 0, y: 0 })
  const cx = X(center[0])
  const cy = Y(center[1])
  switch (m.type) {
    case 0: {
      // ARROW: 由 points[0]->points[1] 定义，缺省沿 x 轴
      const pts = m.points
      if (pts && pts.length >= 2) {
        const a = toW(pts[0])
        const b = toW(pts[1])
        drawArrow(ctx, X(a[0]), Y(a[1]), Math.atan2(b[1] - a[1], b[0] - a[0]), Math.hypot(b[0] - a[0], b[1] - a[1]) * view.scale, color, 2)
      } else {
        drawArrow(ctx, cx, cy, yaw, (sc.x || 0.5) * view.scale, color, 2)
      }
      break
    }
    case 2: // CUBE
      ctx.fillStyle = color
      ctx.save()
      ctx.translate(cx, cy)
      ctx.rotate(-yaw)
      ctx.fillRect((-((sc.x || 0.1) / 2)) * view.scale, (-((sc.y || 0.1) / 2)) * view.scale, (sc.x || 0.1) * view.scale, (sc.y || 0.1) * view.scale)
      ctx.restore()
      break
    case 3: // SPHERE
    case 4: // CYLINDER（scale.x 为直径）
      ctx.fillStyle = color
      ctx.beginPath()
      ctx.arc(cx, cy, ((sc.x || 0.1) / 2) * view.scale, 0, Math.PI * 2)
      ctx.fill()
      break
    case 5: // LINE_STRIP
    case 6: // LINE_LIST
    {
      const pts = m.points || []
      ctx.strokeStyle = color
      ctx.lineWidth = Math.max(1, (sc.x || 0.03) * view.scale)
      ctx.beginPath()
      for (let i = 0; i + 1 < pts.length; i += m.type === 6 ? 2 : 1) {
        const a = toW(pts[i])
        const b = toW(pts[i + 1])
        ctx.moveTo(X(a[0]), Y(a[1]))
        ctx.lineTo(X(b[0]), Y(b[1]))
      }
      ctx.stroke()
      break
    }
    case 7: // SPHERE_LIST
    {
      const pts = m.points || []
      ctx.fillStyle = color
      for (const q of pts) {
        const a = toW(q)
        ctx.beginPath()
        ctx.arc(X(a[0]), Y(a[1]), ((sc.x || 0.05) / 2) * view.scale, 0, Math.PI * 2)
        ctx.fill()
      }
      break
    }
    case 8: // POINTS
    {
      const pts = m.points || []
      ctx.fillStyle = color
      const sz = Math.max(2, (sc.x || 0.03) * view.scale)
      for (const q of pts) {
        const a = toW(q)
        ctx.fillRect(X(a[0]) - sz / 2, Y(a[1]) - sz / 2, sz, sz)
      }
      break
    }
    default:
      break
  }
  ctx.globalAlpha = 1
}

function drawMarkers(ctx, view, w, h, msg, props, eff, cache) {
  const table = (cache.table = cache.table || new Map())
  if (Array.isArray(msg.markers)) updateMarkers(table, msg.markers)
  else if (msg.pose) updateMarkers(table, [msg])
  for (const m of table.values()) drawMarker(ctx, view, w, h, m, props, eff)
}

function drawPointCloud(ctx, view, w, h, msg, props, eff) {
  const pose = poseOf(msg.header?.frame_id, eff)
  if (!pose) return
  const dec = decodePointCloud2(msg)
  if (!dec) return
  const { X, Y } = makeXf(view, w, h)
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  const size = props.size || 2
  const half = size / 2
  const alpha = props.alpha ?? 1
  const base = hexToRgb(props.color || '#38bdf8')
  for (let i = 0; i < dec.n; i++) {
    const lx = dec.pos[i * 3]
    const ly = dec.pos[i * 3 + 1]
    if (!Number.isFinite(lx) || !Number.isFinite(ly)) continue
    const x = pose.x + c * lx - s * ly
    const y = pose.y + s * lx + c * ly
    if (dec.col) {
      const r = Math.round(dec.col[i * 3] * 255)
      const g = Math.round(dec.col[i * 3 + 1] * 255)
      const b = Math.round(dec.col[i * 3 + 2] * 255)
      ctx.fillStyle = `rgba(${r},${g},${b},${alpha})`
    } else ctx.fillStyle = `rgba(${Math.round(base.r * 255)},${Math.round(base.g * 255)},${Math.round(base.b * 255)},${alpha})`
    ctx.fillRect(X(x) - half, Y(y) - half, size, size)
  }
}

function drawRobot(ctx, view, w, h, props, eff) {
  let frame = 'base_footprint'
  if (!tf.has(frame)) frame = 'base_link'
  const p = poseOf(frame, eff)
  if (!p) return
  const { X, Y } = makeXf(view, w, h)
  const sx = X(p.x)
  const sy = Y(p.y)
  const color = props.color || '#38bdf8'
  if (props.showFootprint) {
    ctx.strokeStyle = hexToRgba(color, 0.8)
    ctx.lineWidth = 1.5
    ctx.beginPath()
    ctx.arc(sx, sy, (props.footprintRadius || 0.18) * view.scale, 0, Math.PI * 2)
    ctx.stroke()
  }
  // 车体 0.30 x 0.24（与 URDF 一致）
  ctx.save()
  ctx.translate(sx, sy)
  ctx.rotate(-p.yaw)
  ctx.fillStyle = hexToRgba(color, 0.35)
  ctx.strokeStyle = color
  ctx.lineWidth = 1.5
  const hw = 0.15 * view.scale
  const hh = 0.12 * view.scale
  ctx.beginPath()
  ctx.roundRect ? ctx.roundRect(-hw, -hh, hw * 2, hh * 2, 3) : ctx.rect(-hw, -hh, hw * 2, hh * 2)
  ctx.fill()
  ctx.stroke()
  ctx.restore()
  drawArrow(ctx, sx, sy, p.yaw, Math.max(14, 0.4 * view.scale), color, 2)
}

function drawImagePip(ctx, w, h, msg, props) {
  const width = msg.width
  const height = msg.height
  if (!width || !height || !msg.data) return
  const cv = (drawImagePip.cache = drawImagePip.cache || { canvas: document.createElement('canvas') })
  if (cv.msg !== msg) {
    const bytes = decodeGrid(msg.data)
    const img = new ImageData(width, height)
    const enc = (msg.encoding || '').toLowerCase()
    const chans = enc.includes('rgba') ? 4 : enc.includes('rgb') ? 3 : enc.includes('bgra') ? 4 : enc.includes('bgr') ? 3 : 1
    const bpp = enc.startsWith('16') || enc.includes('32f') ? 2 : 1
    for (let i = 0; i < width * height; i++) {
      const o = i * chans * bpp
      let r
      let g
      let b
      if (chans === 1) {
        r = g = b = bpp === 2 ? bytes[o + 1] : bytes[o]
      } else if (enc.startsWith('bgr')) {
        b = bytes[o]
        g = bytes[o + 1]
        r = bytes[o + 2]
      } else {
        r = bytes[o]
        g = bytes[o + 1]
        b = bytes[o + 2]
      }
      const p = i * 4
      img.data[p] = r
      img.data[p + 1] = g
      img.data[p + 2] = b
      img.data[p + 3] = 255
    }
    cv.canvas.width = width
    cv.canvas.height = height
    cv.canvas.getContext('2d').putImageData(img, 0, 0)
    cv.msg = msg
  }
  const dw = props.width || 240
  const dh = (dw * height) / width
  ctx.save()
  ctx.globalAlpha = 0.95
  ctx.fillStyle = '#000'
  ctx.fillRect(w - dw - 16, 12, dw + 8, dh + 8)
  ctx.drawImage(cv.canvas, w - dw - 12, 16, dw, dh)
  ctx.restore()
}

// ---------- 主入口 ----------

const KIND_DRAW = {
  laserscan: drawLaserScan,
  path: drawPath,
  posearray: drawPoseArray,
  pose: (ctx, view, w, h, msg, props, eff) => drawPoseStamped(ctx, view, w, h, msg, props, eff, false),
  posecov: (ctx, view, w, h, msg, props, eff) => drawPoseStamped(ctx, view, w, h, msg, props, eff, true),
  odometry: drawOdometry,
  range: drawRange,
  polygon: drawPolygon,
  gridcells: drawGridCells,
  marker: drawMarkers,
  image: drawImagePip,
  pointcloud: drawPointCloud,
}

/**
 * 渲染一帧。
 * @param ctx 画布上下文（已按 dpr 缩放，坐标为 CSS 像素）
 * @param view {cx, cy, scale}
 * @param displays 显示列表（已启用且按顺序）
 * @param fixedFrame 期望固定坐标系
 * @param caches 每个显示的缓存对象（按 display.id 存放）
 * @param overlays {preview:{x,y,yaw,kind}|null}
 */
export function render2D(ctx, view, w, h, displays, fixedFrame, caches, overlays = {}) {
  const eff = effectiveFixed(fixedFrame)
  ctx.clearRect(0, 0, w, h)
  ctx.fillStyle = '#303030'
  ctx.fillRect(0, 0, w, h)

  for (const d of displays) {
    if (!d.enabled) continue
    const cache = caches[d.id] || (caches[d.id] = {})
    try {
      switch (d.kind) {
        case 'grid':
          drawGrid(ctx, view, w, h, d.props)
          break
        case 'map': {
          // 地图显示统一从 currentMap() 取：服务器 /map 或浏览器端实时构建的地图
          const msg = currentMap()
          if (msg) drawGridLayer(ctx, view, w, h, msg, 'map', d.props, eff, cache)
          break
        }
        case 'costmap': {
          const msg = msgs[d.topic]
          if (msg) drawGridLayer(ctx, view, w, h, msg, 'costmap', d.props, eff, cache)
          break
        }
        case 'tf':
          drawTf(ctx, view, w, h, d.props, eff)
          break
        case 'robot':
          break // 机器人最后画，避免被其它图层盖住
        case 'image': {
          const msg = msgs[d.topic]
          if (msg) drawImagePip(ctx, w, h, msg, d.props)
          break
        }
        default: {
          const fn = KIND_DRAW[d.kind]
          if (fn) {
            const msg = msgs[d.topic]
            if (msg) fn(ctx, view, w, h, msg, d.props, eff, cache)
          }
        }
      }
    } catch (e) {
      console.warn('[render2d]', d.name, e)
    }
  }

  // 机器人（最上层）
  for (const d of displays) {
    if (d.enabled && d.kind === 'robot') drawRobot(ctx, view, w, h, d.props, eff)
  }

  // 工具预览（设初始位姿 / 导航目标时的拖拽箭头）
  if (overlays.preview) {
    const { X, Y } = makeXf(view, w, h)
    const p = overlays.preview
    drawArrow(ctx, X(p.x), Y(p.y), p.yaw, Math.max(16, 0.5 * view.scale), p.kind === 'goal' ? '#19ff3c' : '#00e5ff', 2)
  }
  return eff
}
