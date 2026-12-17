// 纯函数工具：四元数 / 坐标换算 / base64 / 时间格式化。不依赖 Vue 或 Three。

export const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v))
export const lerp = (a, b, t) => a + (b - a) * t

export function wrapAngle(a) {
  a = (a + Math.PI) % (2 * Math.PI)
  if (a < 0) a += 2 * Math.PI
  return a - Math.PI
}

// ---------- quaternions (x, y, z, w) ----------

export function quatToYaw(q) {
  if (!q) return 0
  const { x, y, z, w } = q
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
}

export function yawToQuat(yaw) {
  const h = yaw / 2
  return { x: 0, y: 0, z: Math.sin(h), w: Math.cos(h) }
}

export function quatMultiply(a, b) {
  return {
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  }
}

export function quatRotate(q, v) {
  // v' = q v q*
  const { x, y, z, w } = q
  const ix = w * v.x + y * v.z - z * v.y
  const iy = w * v.y + z * v.x - x * v.z
  const iz = w * v.z + x * v.y - y * v.x
  const iw = -x * v.x - y * v.y - z * v.z
  return {
    x: ix * w + iw * -x + iy * -z - iz * -y,
    y: iy * w + iw * -y + iz * -x - ix * -z,
    z: iz * w + iw * -z + ix * -y - iy * -x,
  }
}

export function quatNormalize(q) {
  const n = Math.hypot(q.x, q.y, q.z, q.w) || 1
  return { x: q.x / n, y: q.y / n, z: q.z / n, w: q.w / n }
}

/** URDF/ROS fixed-axis roll-pitch-yaw -> quaternion (R = Rz*Ry*Rx). */
export function rpyToQuat(roll, pitch, yaw) {
  return quatMultiply(quatMultiply(yawToQuat(yaw), pitchToQuat(pitch)), rollToQuat(roll))
}
function rollToQuat(r) {
  const h = r / 2
  return { x: Math.sin(h), y: 0, z: 0, w: Math.cos(h) }
}
function pitchToQuat(p) {
  const h = p / 2
  return { x: 0, y: Math.sin(h), z: 0, w: Math.cos(h) }
}

// ---------- pose composition ----------
// pose = {x, y, z, q:{x,y,z,w}}; child pose expressed in `a` frame when `b` is in `a`'s child frame
export function composePose(a, b) {
  const t = quatRotate(a.q, { x: b.x, y: b.y, z: b.z })
  return { x: a.x + t.x, y: a.y + t.y, z: a.z + t.z, q: quatNormalize(quatMultiply(a.q, b.q)) }
}

export const IDENTITY_POSE = () => ({ x: 0, y: 0, z: 0, q: { x: 0, y: 0, z: 0, w: 1 } })

// ---------- ROS <-> Three.js coordinate frames ----------
// ROS: x forward, y left, z up. Three: x right, y up, z toward viewer.
// The mapping (x, y, z)_ros -> (x, z, -y)_three is a rotation of -90 deg about x.
export const ROS2THREE = (() => {
  const s = Math.SQRT1_2
  return { x: -s, y: 0, z: 0, w: s } // qx = sin(-45deg), qw = cos(-45deg)
})()

export function pointRosToThree(p) {
  return [p.x, p.z ?? 0, -p.y]
}

export function quatRosToThree(q) {
  // q_three = C * q_ros * C^-1
  const cinv = { x: -ROS2THREE.x, y: 0, z: 0, w: ROS2THREE.w }
  return quatNormalize(quatMultiply(quatMultiply(ROS2THREE, q), cinv))
}

// ---------- byte arrays ----------
// rosbridge may send int8[]/uint8[] either as base64 strings or as JSON number arrays.

export function decodeBytes(data) {
  if (!data) return new Uint8Array(0)
  if (typeof data === 'string') {
    const bin = atob(data)
    const out = new Uint8Array(bin.length)
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i)
    return out
  }
  if (Array.isArray(data)) return Uint8Array.from(data, (v) => (v < 0 ? v + 256 : v))
  if (ArrayBuffer.isView(data)) return new Uint8Array(data.buffer, data.byteOffset, data.byteLength)
  return new Uint8Array(0)
}

/** OccupancyGrid.data -> Uint8Array (0..255; int8 negatives folded back). */
export function decodeGrid(data) {
  return decodeBytes(data)
}

/** Read a little/big-endian scalar of `datatype` at `offset`. */
export function readScalar(view, offset, datatype, littleEndian) {
  switch (datatype) {
    case 1:
      return view.getInt8(offset)
    case 2:
      return view.getUint8(offset)
    case 3:
      return view.getInt16(offset, littleEndian)
    case 4:
      return view.getUint16(offset, littleEndian)
    case 5:
      return view.getInt32(offset, littleEndian)
    case 6:
      return view.getUint32(offset, littleEndian)
    case 7:
      return view.getFloat32(offset, littleEndian)
    case 8:
      return view.getFloat64(offset, littleEndian)
    default:
      return NaN
  }
}

export function scalarSize(datatype) {
  return [0, 1, 1, 2, 2, 4, 4, 4, 8][datatype] || 0
}

// ---------- time ----------

export function stampToSec(stamp) {
  if (!stamp) return NaN
  return (stamp.sec ?? 0) + (stamp.nanosec ?? 0) * 1e-9
}

export function fmtSimTime(sec) {
  if (!Number.isFinite(sec)) return '--'
  const s = Math.floor(sec)
  const m = Math.floor(s / 60)
  const h = Math.floor(m / 60)
  const pad = (v, n = 2) => String(v).padStart(n, '0')
  return `${pad(h)}:${pad(m % 60)}:${pad(s % 60)}`
}

export function fmtHz(hz) {
  if (!Number.isFinite(hz) || hz <= 0) return '0 Hz'
  return (hz >= 10 ? hz.toFixed(0) : hz.toFixed(1)) + ' Hz'
}
