// sensor_msgs/PointCloud2 解码（纯逻辑，2D / 3D 共用）。
// datatype: 1 INT8 2 UINT8 3 INT16 4 UINT16 5 INT32 6 UINT32 7 FLOAT32 8 FLOAT64
import { decodeBytes, readScalar } from './geom.js'

/**
 * @returns {{pos: Float32Array, col: Float32Array|null, n: number}|null} pos/col 为 xyz/rgb 交错数组
 */
export function decodePointCloud2(msg) {
  const fields = msg.fields || []
  const fx = fields.find((f) => f.name === 'x')
  const fy = fields.find((f) => f.name === 'y')
  const fz = fields.find((f) => f.name === 'z')
  const frgb = fields.find((f) => f.name === 'rgb' || f.name === 'rgba')
  if (!fx || !fy || !fz) return null
  const bytes = decodeBytes(msg.data)
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength)
  const le = !msg.is_bigendian
  const n = (msg.width || 0) * (msg.height || 0)
  const step = msg.point_step || fx.offset + 4
  const pos = new Float32Array(n * 3)
  const col = frgb ? new Float32Array(n * 3) : null
  for (let i = 0; i < n; i++) {
    const o = i * step
    if (o + step > bytes.byteLength) break
    pos[i * 3] = readScalar(view, o + fx.offset, fx.datatype, le)
    pos[i * 3 + 1] = readScalar(view, o + fy.offset, fy.datatype, le)
    pos[i * 3 + 2] = readScalar(view, o + fz.offset, fz.datatype, le)
    if (col) {
      const u = readScalar(view, o + frgb.offset, frgb.datatype, le) >>> 0
      col[i * 3] = ((u >> 16) & 255) / 255
      col[i * 3 + 1] = ((u >> 8) & 255) / 255
      col[i * 3 + 2] = (u & 255) / 255
    }
  }
  return { pos, col, n }
}
