// 颜色映射：RViz 风格的地图 / 代价地图配色，以及几何工具函数。
// 所有函数返回 [r, g, b, a]（0..255），供 2D ImageData 与 3D CanvasTexture 共用。

/** nav_msgs/OccupancyGrid(-1..100) 着色 */
export function mapColor(v, scheme = 'rviz', alpha = 0.7) {
  const a = Math.round(alpha * 255)
  switch (scheme) {
    case 'dark':
      if (v < 0) return [34, 36, 42, a]
      if (v === 0) return [216, 216, 216, a]
      if (v >= 65) return [235, 82, 66, a]
      return [130, 130, 130, a]
    case 'costmap':
      return costmapColor(v < 0 ? 255 : v, alpha)
    case 'rviz':
    default:
      // classic RViz "map" scheme: free white, occupied black, unknown gray
      if (v < 0) return [127, 127, 127, a]
      if (v >= 65) return [0, 0, 0, a]
      if (v === 0) return [255, 255, 255, a]
      // probabilistic occupancy: interpolate white -> black
      const g = Math.round(255 * (1 - v / 100))
      return [g, g, g, a]
  }
}

/** nav2 costmap (0..255, 未知为 255 或 -1) 着色，对齐 RViz "costmap" scheme */
export function costmapColor(c, alpha = 0.6) {
  const a = Math.round(alpha * 255)
  if (c < 0 || c === 255) return [127, 127, 127, Math.round(alpha * 0.5 * 255)]
  if (c === 0) return [0, 0, 255, 0] // free: fully transparent
  if (c >= 100) return [255, 0, 0, a] // lethal
  if (c >= 99) return [255, 0, 255, a] // inscribed: magenta
  // 1..98: blue -> red gradient
  const t = c / 98
  return [Math.round(255 * t), 0, Math.round(255 * (1 - t)), a]
}

/** 一次生成 256 项调色板，避免逐格计算 */
export function buildCostmapPalette(alpha = 0.6) {
  const pal = new Uint8ClampedArray(256 * 4)
  for (let c = 0; c < 256; c++) {
    const [r, g, b, a] = costmapColor(c, alpha)
    pal.set([r, g, b, a], c * 4)
  }
  return pal
}

export function buildMapPalette(scheme, alpha = 0.6) {
  const pal = new Uint8ClampedArray(256 * 4)
  for (let i = 0; i < 256; i++) {
    const v = i < 128 ? i : i - 256 // int8 环绕
    const [r, g, b, a] = mapColor(v, scheme, alpha)
    pal.set([r, g, b, a], i * 4)
  }
  return pal
}

export function rgbaStr([r, g, b, a]) {
  return `rgba(${r},${g},${b},${(a / 255).toFixed(3)})`
}

/** 把 int8 占据值映射到调色板索引：-1 -> 255 */
export function gridToPalette(grid, palette, out) {
  const n = grid.length
  for (let i = 0; i < n; i++) {
    const v = grid[i]
    const idx = v < 0 ? 255 : v
    const p = i * 4
    out[p] = palette[idx * 4]
    out[p + 1] = palette[idx * 4 + 1]
    out[p + 2] = palette[idx * 4 + 2]
    out[p + 3] = palette[idx * 4 + 3]
  }
}

// ---------- colors ----------

export const COLORS = {
  x: '#ff0000',
  y: '#00ff00',
  z: '#0000ff',
}

/** '#rrggbb' -> {r,g,b} 0..1 */
export function hexToRgb(hex) {
  const h = hex.replace('#', '')
  const n = parseInt(h.length === 3 ? h.split('').map((c) => c + c).join('') : h, 16)
  return { r: ((n >> 16) & 255) / 255, g: ((n >> 8) & 255) / 255, b: (n & 255) / 255 }
}

export function hexToRgba(hex, alpha = 1) {
  const { r, g, b } = hexToRgb(hex)
  return `rgba(${Math.round(r * 255)},${Math.round(g * 255)},${Math.round(b * 255)},${alpha})`
}

export function rgbToHex({ r, g, b }) {
  const to = (v) => Math.round(Math.max(0, Math.min(1, v)) * 255).toString(16).padStart(2, '0')
  return '#' + to(r) + to(g) + to(b)
}
