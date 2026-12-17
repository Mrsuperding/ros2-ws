// TF 树：把 /tf 与 /tf_static 的消息累积成 frame -> parent 映射，
// 并提供任意 frame 相对固定坐标系的位姿组合。纯逻辑，无依赖。
import { composePose, IDENTITY_POSE, quatToYaw } from './geom.js'

export class FrameTree {
  constructor() {
    this.frames = new Map() // child -> {parent, pose:{x,y,z,q}, stamp}
    this.version = 0 // 每次更新递增，供渲染层判断是否需要重绘
  }

  reset() {
    this.frames.clear()
    this.version++
  }

  /** 吸收一帧 tf2_msgs/TFMessage */
  update(msg) {
    if (!msg || !Array.isArray(msg.transforms)) return
    for (const t of msg.transforms) {
      const parent = t.header?.frame_id
      const child = t.child_frame_id
      if (!parent || !child || parent === child) continue
      const tr = t.transform || {}
      const p = tr.translation || {}
      const q = tr.rotation || { x: 0, y: 0, z: 0, w: 1 }
      this.frames.set(child, {
        parent,
        pose: { x: p.x || 0, y: p.y || 0, z: p.z || 0, q: { x: q.x || 0, y: q.y || 0, z: q.z || 0, w: q.w ?? 1 } },
        stamp: t.header.stamp,
      })
    }
    this.version++
  }

  has(child) {
    return this.frames.has(child)
  }

  /** [root, ..., child] 坐标帧链；不可达或成环时返回 null */
  chain(child, root = 'map') {
    if (child === root) return [child]
    const path = [child]
    let cur = child
    const seen = new Set([child])
    while (this.frames.has(cur)) {
      const f = this.frames.get(cur)
      if (seen.has(f.parent)) return null
      path.push(f.parent)
      if (f.parent === root) return path.reverse()
      seen.add(f.parent)
      cur = f.parent
    }
    return null
  }

  /** child 在 root 中的 3D 位姿；不可达返回 null */
  poseIn(child, root = 'map') {
    const chain = this.chain(child, root)
    if (!chain) return null
    let pose = IDENTITY_POSE()
    for (let i = 1; i < chain.length; i++) {
      pose = composePose(pose, this.frames.get(chain[i]).pose)
    }
    return pose
  }

  /** child 在 root 中的平面位姿 {x, y, yaw, z}；不可达返回 null */
  pose2DIn(child, root = 'map') {
    const p = this.poseIn(child, root)
    if (!p) return null
    return { x: p.x, y: p.y, z: p.z, yaw: quatToYaw(p.q) }
  }

  /** 把 frame_id 下的平面点变换到 root；frame 不可达时返回 null */
  point2DIn(frame, px, py, root = 'map') {
    const p = this.pose2DIn(frame, root)
    if (!p) return null
    const c = Math.cos(p.yaw)
    const s = Math.sin(p.yaw)
    return { x: p.x + c * px - s * py, y: p.y + s * px + c * py }
  }

  list() {
    return [...this.frames.entries()].map(([child, f]) => ({ name: child, parent: f.parent }))
  }

  /** 直接子帧列表 */
  children(parent) {
    const out = []
    for (const [name, f] of this.frames) if (f.parent === parent) out.push(name)
    return out
  }

  /** 所有 frame 名（含 root），去重 */
  names() {
    const s = new Set(this.frames.keys())
    for (const f of this.frames.values()) s.add(f.parent)
    return [...s]
  }
}
