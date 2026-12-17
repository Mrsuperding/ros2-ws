// 3D 显示对象：每种显示类型一个对象，接口统一为
//   { group, update(msg, props), setVisible(v), dispose() }
import * as THREE from 'three'
import { decodeGrid, quatToYaw, pointRosToThree, quatRosToThree } from '../geom.js'
import { buildCostmapPalette, buildMapPalette, gridToPalette, hexToRgb } from '../colormap.js'
import { decodePointCloud2 } from '../pointcloud.js'
import { tf, state } from '../../ros/store.js'
import { KINDS_3D_SET } from '../registry.js'
import { decomposeRects as decomposeRectsPure } from '../gridproc.js'

const LASER_MAX = 2000

/** 坐标系在固定坐标系中的 3D 位姿 -> Three 变换；不可达返回 null */
export function frameTransform(frame, fixed) {
  let p
  if (frame === fixed) p = { x: 0, y: 0, z: 0, q: { x: 0, y: 0, z: 0, w: 1 } }
  else {
    p = tf.poseIn(frame, fixed)
    if (!p && ['base_link', 'base_footprint', 'laser_frame'].includes(frame)) {
      const b = state.odom
      const dz = frame === 'laser_frame' ? 0.12 : 0
      const dx = frame === 'laser_frame' ? 0.17 : 0
      const q = { x: 0, y: 0, z: Math.sin(b.yaw / 2), w: Math.cos(b.yaw / 2) }
      const c = Math.cos(b.yaw)
      const s = Math.sin(b.yaw)
      p = { x: b.x + c * dx, y: b.y + s * dx, z: dz, q }
    }
  }
  if (!p) return null
  const [px, py, pz] = pointRosToThree(p)
  const q = quatRosToThree(p.q)
  return { pos: new THREE.Vector3(px, py, pz), quat: new THREE.Quaternion(q.x, q.y, q.z, q.w) }
}

function applyTransform(group, tr) {
  group.position.copy(tr.pos)
  group.quaternion.copy(tr.quat)
}

function gridCanvas(msg, kind, props, cache) {
  const key = kind + '|' + (props.colorScheme || '') + '|' + props.alpha
  if (cache.msg === msg && cache.key === key && cache.canvas) return cache.canvas
  const info = msg.info
  if (!info || !msg.data) return null
  const W = info.width
  const H = info.height
  const data = decodeGrid(msg.data)
  if (data.length !== W * H) return null
  const img = new ImageData(W, H)
  const pal = kind === 'costmap' ? buildCostmapPalette(props.alpha) : buildMapPalette(props.colorScheme, 1)
  if (msg.__local) pal[255 * 4 + 3] = 0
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

function textureFrom(canvas) {
  const tex = new THREE.CanvasTexture(canvas)
  tex.colorSpace = THREE.SRGBColorSpace
  tex.magFilter = THREE.NearestFilter
  tex.minFilter = THREE.LinearFilter
  tex.generateMipmaps = false
  return tex
}

// ---------- 栅格贴图平面（地图 / 代价地图） ----------

class GridPlane {
  constructor(kind, height) {
    this.kind = kind
    this.height = height
    this.group = new THREE.Group()
    this.cache = {}
    this.mesh = null
    this.texture = null
    // 贴地叠加层：不写深度 + 多边形偏移，保证稳定盖在地面 / 地图之上而不出现 z-fighting 斑点
    this.material = new THREE.MeshBasicMaterial({ transparent: true, depthWrite: false, side: THREE.DoubleSide, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 })
    this.msg = null
    this.frame = null
  }
  update(msg, props, fixed) {
    this.msg = msg
    this.frame = msg.header?.frame_id || fixed
    const cv = gridCanvas(msg, this.kind, props, this.cache)
    if (!cv) return
    if (this.texture) this.texture.dispose()
    this.texture = textureFrom(cv)
    this.material.map = this.texture
    this.material.opacity = this.kind === 'costmap' ? 1 : props.alpha ?? 1
    this.material.needsUpdate = true
    const info = msg.info
    const w = info.width * info.resolution
    const h = info.height * info.resolution
    if (!this.mesh) {
      const geo = new THREE.PlaneGeometry(1, 1)
      geo.rotateX(-Math.PI / 2)
      this.mesh = new THREE.Mesh(geo, this.material)
      this.mesh.receiveShadow = false
      this.mesh.renderOrder = this.kind === 'costmap' ? 3 : 2
      this.group.add(this.mesh)
    }
    this.mesh.scale.set(w, 1, h)
    const cx = info.origin.position.x + w / 2
    const cy = info.origin.position.y + h / 2
    this.mesh.position.set(cx, this.height, -cy)
  }
  setFrame(fixed) {
    const tr = frameTransform(this.frame, fixed)
    if (tr) applyTransform(this.group, tr)
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    this.texture?.dispose()
    this.material.dispose()
    this.mesh?.geometry.dispose()
  }
}

/** 占据栅格 -> 墙体矩形（含形态学平滑），实现见 viz/gridproc.js */
export function decomposeRects(data, W, H, threshold = 65) {
  return decomposeRectsPure(data, W, H, { threshold })
}

class MapPlane extends GridPlane {
  constructor() {
    super('map', 0.012)
    this.walls = new THREE.Group()
    this.group.add(this.walls)
    this.wallKey = ''
    this.wallMat = new THREE.MeshStandardMaterial({ color: 0x8f949a, roughness: 0.85, metalness: 0 })
    this.wallEdgeMat = new THREE.LineBasicMaterial({ color: 0x3a3f45 })
  }
  update(msg, props, fixed) {
    super.update(msg, props, fixed)
    const key = JSON.stringify([props.extrude, props.wallHeight])
    if (this.wallKey === key && this.wallMsg === msg) return
    this.wallKey = key
    this.wallMsg = msg
    for (const m of [...this.walls.children]) {
      this.walls.remove(m)
      m.geometry?.dispose()
    }
    if (!props.extrude) return
    const info = msg.info
    const res = info.resolution
    const data = decodeGrid(msg.data)
    const rects = decomposeRects(data, info.width, info.height)
    const H = info.height
    const wh = props.wallHeight || 1
    let count = 0
    for (const [r0, c0, nrows, ncols] of rects) {
      const sx = ncols * res
      const sy = nrows * res
      if (sx < 0.15 && sy < 0.15) continue
      if (count++ > 3000) break
      const geo = new THREE.BoxGeometry(sx, wh, sy)
      const mesh = new THREE.Mesh(geo, this.wallMat)
      const cx = info.origin.position.x + (c0 + ncols / 2) * res
      const cy = info.origin.position.y + (H - r0 - nrows / 2) * res
      mesh.position.set(cx, wh / 2, -cy)
      mesh.castShadow = true
      mesh.receiveShadow = true
      this.walls.add(mesh)
    }
  }
  setVisible(v) {
    super.setVisible(v)
    this.walls.visible = v
  }
  dispose() {
    super.dispose()
    this.wallMat.dispose()
    this.wallEdgeMat.dispose()
  }
}

// ---------- 激光 ----------

class LaserPoints {
  constructor() {
    this.group = new THREE.Group()
    this.frameGroup = new THREE.Group()
    this.group.add(this.frameGroup)
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(LASER_MAX * 3), 3))
    this.points = new THREE.Points(geo, new THREE.PointsMaterial({ color: 0xff3c3c, size: 0.035, sizeAttenuation: true, depthWrite: false }))
    this.points.frustumCulled = false
    this.points.renderOrder = 5
    this.frameGroup.add(this.points)
    const rgeo = new THREE.BufferGeometry()
    rgeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(LASER_MAX * 6), 3))
    this.rays = new THREE.LineSegments(rgeo, new THREE.LineBasicMaterial({ color: 0xff3c3c, transparent: true, opacity: 0.35 }))
    this.rays.frustumCulled = false
    this.frameGroup.add(this.rays)
    this.frame = null
  }
  update(msg, props, fixed) {
    this.frame = msg.header?.frame_id || 'laser_frame'
    const mat = this.points.material
    const c = hexToRgb(props.color || '#ff3c3c')
    mat.color.setRGB(c.r, c.g, c.b)
    mat.opacity = props.alpha ?? 1
    mat.transparent = mat.opacity < 1
    mat.size = Math.max(0.008, (props.size || 3) * 0.008)
    this.rays.material.color.setRGB(c.r, c.g, c.b)
    this.rays.visible = props.style === 'rays' || props.style === 'both'
    this.points.visible = props.style !== 'rays'
    const ranges = msg.ranges
    const pos = this.points.geometry.attributes.position.array
    const rp = this.rays.geometry.attributes.position.array
    let n = 0
    if (ranges) {
      const maxR = Number.isFinite(msg.range_max) && msg.range_max > 0 ? msg.range_max : Infinity
      const minR = Number.isFinite(msg.range_min) ? msg.range_min : 0
      const limit = props.maxRange > 0 ? props.maxRange : Infinity
      for (let i = 0; i < ranges.length && n < LASER_MAX; i++) {
        const r = ranges[i]
        if (!Number.isFinite(r) || r < minR || r > maxR || r > limit) continue
        const a = msg.angle_min + i * msg.angle_increment
        // 传感器坐标系内（ROS），由 frameGroup 做整体变换
        pos[n * 3] = r * Math.cos(a)
        pos[n * 3 + 1] = 0
        pos[n * 3 + 2] = -r * Math.sin(a)
        if (this.rays.visible) {
          rp[n * 6] = 0
          rp[n * 6 + 1] = 0
          rp[n * 6 + 2] = 0
          rp[n * 6 + 3] = pos[n * 3]
          rp[n * 6 + 4] = 0
          rp[n * 6 + 5] = pos[n * 3 + 2]
        }
        n++
      }
    }
    this.points.geometry.setDrawRange(0, n)
    this.rays.geometry.setDrawRange(0, n * 2)
    this.points.geometry.attributes.position.needsUpdate = true
    this.rays.geometry.attributes.position.needsUpdate = true
  }
  setFrame(fixed) {
    const tr = frameTransform(this.frame, fixed)
    if (tr) applyTransform(this.frameGroup, tr)
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    this.points.geometry.dispose()
    this.points.material.dispose()
    this.rays.geometry.dispose()
    this.rays.material.dispose()
  }
}

// ---------- 路径（贴地带状网格） ----------

class PathRibbon {
  constructor() {
    this.group = new THREE.Group()
    this.frameGroup = new THREE.Group()
    this.group.add(this.frameGroup)
    this.mesh = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color: 0x19ff3c, side: THREE.DoubleSide, transparent: true, opacity: 0.9, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -4, polygonOffsetUnits: -4 }))
    this.mesh.frustumCulled = false
    this.mesh.renderOrder = 4
    this.frameGroup.add(this.mesh)
    this.frame = null
  }
  update(msg, props, fixed) {
    this.frame = msg.header?.frame_id || fixed
    const c = hexToRgb(props.color || '#19ff3c')
    this.mesh.material.color.setRGB(c.r, c.g, c.b)
    const poses = msg.poses || []
    const n = poses.length
    if (n < 2) {
      this.mesh.visible = false
      return
    }
    this.mesh.visible = true
    const w = Math.max(0.02, (props.lineWidth || 2) * 0.015) / 2
    const h = 0.05
    const step = n > 600 ? Math.ceil(n / 600) : 1
    const pts = []
    for (let i = 0; i < n; i += step) {
      const p = poses[i].pose.position
      pts.push([p.x, -p.y])
    }
    const m = pts.length
    const arr = new Float32Array(m * 6)
    for (let i = 0; i < m; i++) {
      const p = pts[i]
      const a = pts[Math.max(0, i - 1)]
      const b = pts[Math.min(m - 1, i + 1)]
      let dx = b[0] - a[0]
      let dy = b[1] - a[1]
      const len = Math.hypot(dx, dy) || 1
      dx /= len
      dy /= len
      const nx = -dy * w
      const ny = dx * w
      arr.set([p[0] + nx, h, p[1] + ny, p[0] - nx, h, p[1] - ny], i * 6)
    }
    const idx = []
    for (let i = 0; i + 1 < m; i++) {
      const a = i * 2
      idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2)
    }
    const geo = this.mesh.geometry
    geo.setAttribute('position', new THREE.BufferAttribute(arr, 3))
    geo.setIndex(idx)
  }
  setFrame(fixed) {
    const tr = frameTransform(this.frame, fixed)
    if (tr) applyTransform(this.frameGroup, tr)
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    this.mesh.geometry.dispose()
    this.mesh.material.dispose()
  }
}

// ---------- 粒子 / 点云 ----------

class ParticlePoints {
  constructor() {
    this.group = new THREE.Group()
    this.frameGroup = new THREE.Group()
    this.group.add(this.frameGroup)
    this.points = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0xffffff, size: 0.02, sizeAttenuation: true, transparent: true, opacity: 0.85, depthWrite: false }))
    this.points.frustumCulled = false
    this.points.renderOrder = 5
    this.frameGroup.add(this.points)
    this.frame = null
  }
  update(msg, props, fixed) {
    this.frame = msg.header?.frame_id || fixed
    const c = hexToRgb(props.color || '#ffffff')
    this.points.material.color.setRGB(c.r, c.g, c.b)
    this.points.material.size = Math.max(0.005, (props.size || 2) * 0.008)
    const poses = msg.poses || []
    const arr = new Float32Array(poses.length * 3)
    for (let i = 0; i < poses.length; i++) {
      const p = poses[i].position
      arr[i * 3] = p.x
      arr[i * 3 + 1] = 0.06
      arr[i * 3 + 2] = -p.y
    }
    this.points.geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3))
  }
  setFrame(fixed) {
    const tr = frameTransform(this.frame, fixed)
    if (tr) applyTransform(this.frameGroup, tr)
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    this.points.geometry.dispose()
    this.points.material.dispose()
  }
}

/** 解析 PointCloud2 -> Float32Array xyz（+ 可选 rgb），见 viz/pointcloud.js */
class PointCloudObj {
  constructor() {
    this.group = new THREE.Group()
    this.frameGroup = new THREE.Group()
    this.group.add(this.frameGroup)
    this.points = new THREE.Points(
      new THREE.BufferGeometry(),
      new THREE.PointsMaterial({ color: 0x38bdf8, size: 0.03, sizeAttenuation: true, transparent: true, opacity: 1, vertexColors: false }),
    )
    this.points.frustumCulled = false
    this.frameGroup.add(this.points)
    this.frame = null
  }
  update(msg, props, fixed) {
    this.frame = msg.header?.frame_id || fixed
    const dec = decodePointCloud2(msg)
    if (!dec) return
    const c = hexToRgb(props.color || '#38bdf8')
    const mat = this.points.material
    mat.color.setRGB(c.r, c.g, c.b)
    mat.opacity = props.alpha ?? 1
    mat.size = Math.max(0.005, (props.size || 3) * 0.01)
    mat.vertexColors = !!dec.col
    const geo = this.points.geometry
    geo.setAttribute('position', new THREE.BufferAttribute(dec.pos, 3))
    if (dec.col) geo.setAttribute('color', new THREE.BufferAttribute(dec.col, 3))
    else geo.deleteAttribute('color')
  }
  setFrame(fixed) {
    const tr = frameTransform(this.frame, fixed)
    if (tr) applyTransform(this.frameGroup, tr)
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    this.points.geometry.dispose()
    this.points.material.dispose()
  }
}

// ---------- 位姿箭头 ----------

class PoseArrow {
  constructor() {
    this.group = new THREE.Group()
    this.arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.5, 0x00e5ff, 0.18, 0.1)
    this.ellipse = new THREE.LineLoop(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x00e5ff }))
    this.ellipse.visible = false
    this.group.add(this.arrow, this.ellipse)
  }
  update(msg, props, fixed) {
    const frame = msg.header?.frame_id || fixed
    const tr = frameTransform(frame, fixed)
    if (!tr) {
      this.group.visible = false
      return
    }
    this.group.visible = true
    const pp = msg.pose?.pose || msg.pose
    const q = quatRosToThree(pp.orientation)
    const [lx, ly, lz] = pointRosToThree(pp.position)
    const local = new THREE.Vector3(lx, ly, lz).applyQuaternion(tr.quat).add(tr.pos)
    this.group.position.copy(local)
    this.group.quaternion.copy(tr.quat).multiply(new THREE.Quaternion(q.x, q.y, q.z, q.w))
    const c = hexToRgb(props.color || '#00e5ff')
    this.arrow.setColor(new THREE.Color(c.r, c.g, c.b))
    const len = Math.max(0.2, props.size || 0.5)
    this.arrow.setLength(len, len * 0.35, len * 0.2)
    const cov = msg.pose?.covariance
    if (props.covariance && cov && cov[0] > 0) {
      const a = cov[0]
      const b = cov[1]
      const d = cov[7]
      const tr2 = a + d
      const det = a * d - b * b
      const l1 = tr2 / 2 + Math.sqrt(Math.max(0, (tr2 * tr2) / 4 - det))
      const l2 = tr2 / 2 - Math.sqrt(Math.max(0, (tr2 * tr2) / 4 - det))
      const ang = Math.abs(b) < 1e-12 ? (a >= d ? 0 : Math.PI / 2) : Math.atan2(l1 - a, b)
      const pts = []
      for (let i = 0; i <= 48; i++) {
        const t = (i / 48) * Math.PI * 2
        pts.push(new THREE.Vector3(Math.cos(t) * Math.sqrt(Math.max(0, l1)) * 3, 0, -Math.sin(t) * Math.sqrt(Math.max(0, l2)) * 3))
      }
      this.ellipse.geometry.setFromPoints(pts)
      this.ellipse.rotation.set(0, -ang, 0)
      this.ellipse.material.color.setRGB(c.r, c.g, c.b)
      this.ellipse.visible = true
    } else this.ellipse.visible = false
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    this.arrow.dispose()
    this.ellipse.geometry.dispose()
    this.ellipse.material.dispose()
  }
}

// ---------- TF 坐标轴 ----------

class TfAxes {
  constructor() {
    this.group = new THREE.Group()
    this.pool = new Map()
  }
  update(props, fixed) {
    const used = new Set()
    const size = props.scale || 0.3
    for (const name of tf.names()) {
      const tr = frameTransform(name, fixed)
      if (!tr) continue
      used.add(name)
      let ax = this.pool.get(name)
      if (!ax) {
        ax = new THREE.AxesHelper(size)
        this.pool.set(name, ax)
        this.group.add(ax)
      }
      ax.scale.setScalar(size)
      ax.position.copy(tr.pos)
      ax.quaternion.copy(tr.quat)
    }
    for (const [name, ax] of this.pool) if (!used.has(name)) ax.visible = false
    for (const name of used) this.pool.get(name).visible = true
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    for (const ax of this.pool.values()) {
      ax.geometry.dispose()
      ax.material.dispose()
    }
    this.pool.clear()
  }
}

/** 释放对象树上不属于共享几何体的资源 */
function disposeObject(root, shared) {
  root.traverse((o) => {
    if (o.geometry && !shared.has(o.geometry)) o.geometry.dispose()
    if (o.material) {
      const mats = Array.isArray(o.material) ? o.material : [o.material]
      for (const m of mats) m.dispose()
    }
  })
}

// ---------- Marker ----------

class MarkerObj {
  constructor() {
    this.group = new THREE.Group()
    this.table = new Map()
    this.frameGroup = new THREE.Group()
    this.group.add(this.frameGroup)
    this.geos = {
      box: new THREE.BoxGeometry(1, 1, 1),
      sphere: new THREE.SphereGeometry(0.5, 16, 12),
      cylinder: new THREE.CylinderGeometry(0.5, 0.5, 1, 20),
    }
    this.shared = new Set(Object.values(this.geos))
  }
  update(msg, props, fixed) {
    const markers = Array.isArray(msg.markers) ? msg.markers : msg.pose ? [msg] : []
    for (const m of markers) {
      const key = (m.ns || '') + '/' + (m.id ?? 0)
      if (m.action === 2) {
        this.clear()
        continue
      }
      if (m.action === 1) {
        this.remove(key)
        continue
      }
      this.upsert(key, m, props, fixed)
    }
    for (const [key, obj] of this.table) if (obj.frame) {
      const tr = frameTransform(obj.frame, fixed)
      if (tr) applyTransform(obj.frameGroup, tr)
    }
  }
  clear() {
    for (const key of [...this.table.keys()]) this.remove(key)
  }
  remove(key) {
    const o = this.table.get(key)
    if (!o) return
    this.frameGroup.remove(o.frameGroup)
    disposeObject(o.frameGroup, this.shared)
    this.table.delete(key)
  }
  upsert(key, m, props, fixed) {
    this.remove(key)
    const frameGroup = new THREE.Group()
    const color = m.color && m.color.r + m.color.g + m.color.b + m.color.a > 0 ? new THREE.Color(m.color.r, m.color.g, m.color.b) : new THREE.Color(1, 1, 1)
    const alpha = (m.color?.a ?? 1) * (props.alpha ?? 1)
    const mat = new THREE.MeshStandardMaterial({ color, transparent: alpha < 1, opacity: alpha, roughness: 0.7 })
    const sc = m.scale || { x: 1, y: 1, z: 1 }
    let obj = null
    const p = m.pose?.position || { x: 0, y: 0, z: 0 }
    const q = quatRosToThree(m.pose?.orientation)
    const setPose = (o) => {
      const [x, y, z] = pointRosToThree(p)
      o.position.set(x, y, z)
      o.quaternion.set(q.x, q.y, q.z, q.w)
    }
    switch (m.type) {
      case 0: {
        const pts = m.points
        if (pts && pts.length >= 2) {
          const a = new THREE.Vector3(...pointRosToThree(pts[0]))
          const b = new THREE.Vector3(...pointRosToThree(pts[1]))
          const dir = b.clone().sub(a)
          const len = dir.length() || 0.001
          obj = new THREE.ArrowHelper(dir.normalize(), a, len, color.getHex(), len * 0.3, len * 0.15)
          obj.line.material.transparent = true
          obj.line.material.opacity = alpha
          obj.cone.material.transparent = true
          obj.cone.material.opacity = alpha
        } else {
          obj = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), sc.x || 0.5, color.getHex(), (sc.x || 0.5) * 0.3, (sc.y || 0.5) * 0.2)
          setPose(obj)
        }
        break
      }
      case 2:
        obj = new THREE.Mesh(this.geos.box, mat)
        obj.scale.set(sc.x || 0.1, sc.z || 0.1, sc.y || 0.1)
        setPose(obj)
        break
      case 3:
        obj = new THREE.Mesh(this.geos.sphere, mat)
        obj.scale.setScalar(sc.x || 0.1)
        setPose(obj)
        break
      case 4:
        obj = new THREE.Mesh(this.geos.cylinder, mat)
        obj.scale.set(sc.x || 0.1, sc.z || 0.1, sc.x || 0.1)
        setPose(obj)
        break
      case 5:
      case 6: {
        const pts = (m.points || []).map((pt) => new THREE.Vector3(...pointRosToThree(pt)))
        const g = new THREE.BufferGeometry().setFromPoints(pts)
        obj = new THREE.Line(g, new THREE.LineBasicMaterial({ color, transparent: alpha < 1, opacity: alpha }))
        break
      }
      case 7:
      case 8: {
        const pts = (m.points || []).map((pt) => new THREE.Vector3(...pointRosToThree(pt)))
        const g = new THREE.BufferGeometry().setFromPoints(pts)
        obj = new THREE.Points(g, new THREE.PointsMaterial({ color, size: Math.max(0.01, sc.x || 0.03), transparent: alpha < 1, opacity: alpha }))
        break
      }
      default:
        break
    }
    if (!obj) return
    obj.castShadow = true
    frameGroup.add(obj)
    this.table.set(key, { frameGroup, obj, frame: m.header?.frame_id || fixed })
  }
  setVisible(v) {
    this.group.visible = v
  }
  dispose() {
    this.clear()
    for (const g of Object.values(this.geos)) g.dispose()
  }
}

// ---------- 工厂 ----------

export function createDisplay3D(kind) {
  switch (kind) {
    case 'map':
      return new MapPlane()
    case 'costmap':
      return new GridPlane('costmap', 0.03)
    case 'laserscan':
      return new LaserPoints()
    case 'path':
      return new PathRibbon()
    case 'posearray':
      return new ParticlePoints()
    case 'pointcloud':
      return new PointCloudObj()
    case 'pose':
    case 'posecov':
      return new PoseArrow()
    case 'tf':
      return new TfAxes()
    case 'marker':
      return new MarkerObj()
    default:
      return null
  }
}

/** 3D 支持的显示类型（其它类型只在 2D 视图显示）；与 registry.js 的 KINDS_3D_SET 同源 */
export const KINDS_3D = KINDS_3D_SET
