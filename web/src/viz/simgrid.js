// 把前端当前显示的 OccupancyGrid（服务器 /map 或浏览器实时构建的地图）整理成
// sim_manager/build_world 需要的 grid 请求：裁剪到已观测区域（含边距），int8 数据用 base64 编码。
import { decodeGrid } from './geom.js'

/**
 * @param msg nav_msgs/OccupancyGrid 形状的消息（data 可为 int8 数组 / 普通数组 / base64 字符串）
 * @param opts { margin: 米, maxCells: 最大格数（超过则报错，避免上传过大） }
 * @returns {{width, height, resolution, origin:[x,y], data_b64, cells}|null} 没有已知格子时返回 null
 */
export function gridToSimRequest(msg, opts = {}) {
  const margin = opts.margin ?? 0.5
  const maxCells = opts.maxCells ?? 1_500_000
  const info = msg?.info
  if (!info || !msg.data) return null
  const W = info.width
  const H = info.height
  const res = info.resolution
  const bytes = decodeGrid(msg.data) // 0..255，255 表示未知（int8 -1）
  if (bytes.length !== W * H) return null

  // 已观测区域包围盒（像素）
  let c0 = W
  let c1 = -1
  let r0 = H
  let r1 = -1
  for (let r = 0; r < H; r++) {
    const row = r * W
    for (let c = 0; c < W; c++) {
      if (bytes[row + c] !== 255) {
        if (c < c0) c0 = c
        if (c > c1) c1 = c
        if (r < r0) r0 = r
        if (r > r1) r1 = r
      }
    }
  }
  if (c1 < 0) return null
  const m = Math.round(margin / res)
  c0 = Math.max(0, c0 - m)
  r0 = Math.max(0, r0 - m)
  c1 = Math.min(W - 1, c1 + m)
  r1 = Math.min(H - 1, r1 + m)
  const w = c1 - c0 + 1
  const h = r1 - r0 + 1
  if (w * h > maxCells) throw new Error(`地图过大（${w}×${h} 格），请先降低分辨率或裁剪`)

  const out = new Int8Array(w * h)
  for (let r = 0; r < h; r++) {
    const src = (r0 + r) * W + c0
    for (let c = 0; c < w; c++) {
      const v = bytes[src + c]
      out[r * w + c] = v === 255 ? -1 : v >= 65 ? 100 : 0
    }
  }
  // base64 需要无符号字节：int8 的 -1 对应字节 255，ROS 侧用 int8 解码后还原为 -1
  const bytesOut = new Uint8Array(out.buffer)
  let bin = ''
  const chunk = 0x8000
  for (let i = 0; i < bytesOut.length; i += chunk) bin += String.fromCharCode.apply(null, bytesOut.subarray(i, i + chunk))
  return {
    width: w,
    height: h,
    resolution: res,
    origin: [info.origin.position.x + c0 * res, info.origin.position.y + (H - 1 - r1) * res],
    data_b64: btoa(bin),
    cells: w * h,
  }
}

/** 把 start 位姿等数值限制为合理范围，避免把 NaN / 字符串发给 ROS */
export function sanitizePose(p) {
  const num = (v) => (Number.isFinite(Number(v)) ? Number(v) : 0)
  return { x: num(p?.x), y: num(p?.y), yaw: num(p?.yaw) }
}
