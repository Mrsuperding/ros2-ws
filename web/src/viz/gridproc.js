// 栅格预处理与矩形分解：把占据栅格变成干净的墙体矩形（供 3D 挤出墙体使用）。纯逻辑，无依赖。

/**
 * 补桥：空格若左右（或上下）两侧都是墙，则填上。迭代 passes 次可填长度 <= passes 的缺口。
 * 细墙线里的单格 / 双格缺口会让矩形分解碎成很多小方块，补上后墙体更整齐。
 */
export function bridgeGaps(occ, W, H, passes = 2) {
  const idx = (r, c) => r * W + c
  const at = (r, c) => (r >= 0 && r < H && c >= 0 && c < W ? occ[idx(r, c)] : 0)
  for (let p = 0; p < passes; p++) {
    const add = []
    for (let r = 0; r < H; r++) {
      for (let c = 0; c < W; c++) {
        if (occ[idx(r, c)]) continue
        // 两侧 2 格内各有墙 -> 补上（可补 1~2 格缺口；迭代后可补更长缺口）
        const l = at(r, c - 1) || at(r, c - 2)
        const rr = at(r, c + 1) || at(r, c + 2)
        const u = at(r - 1, c) || at(r - 2, c)
        const d = at(r + 1, c) || at(r + 2, c)
        if ((l && rr) || (u && d)) add.push(idx(r, c))
      }
    }
    if (!add.length) break
    for (const i of add) occ[i] = 1
  }
  return occ
}

/** 去掉孤立噪点：8 邻域内墙格数少于 minNeighbors 的视为噪声（基于快照判定，避免连锁删除） */
export function despeckle(occ, W, H, minNeighbors = 1) {
  const idx = (r, c) => r * W + c
  const remove = []
  for (let r = 0; r < H; r++) {
    for (let c = 0; c < W; c++) {
      if (!occ[idx(r, c)]) continue
      let n = 0
      for (let dr = -1; dr <= 1; dr++)
        for (let dc = -1; dc <= 1; dc++) {
          if (!dr && !dc) continue
          const rr = r + dr
          const cc = c + dc
          if (rr >= 0 && rr < H && cc >= 0 && cc < W && occ[idx(rr, cc)]) n++
        }
      if (n < minNeighbors) remove.push(idx(r, c))
    }
  }
  for (const i of remove) occ[i] = 0
  return occ
}

/**
 * 占据栅格 -> 矩形列表 [r0, c0, nrows, ncols]（与 map_to_world.py 相同的贪心分解）。
 * 先补缺口、去孤立噪点，再分解，避免真实 SLAM 地图的毛刺墙体被拆成大量碎块。
 * @param data 占据值（int8 语义：>= threshold 为占据）
 * @param opts { threshold=65, bridge=true, minNeighbors=1, maxRects=3000 }
 */
export function decomposeRects(data, W, H, opts = {}) {
  const { threshold = 65, bridge = true, minNeighbors = 1, maxRects = 3000 } = opts
  const idx = (r, c) => r * W + c
  const occ = new Uint8Array(W * H)
  for (let i = 0; i < data.length && i < occ.length; i++) if (data[i] >= threshold) occ[i] = 1
  despeckle(occ, W, H, minNeighbors)
  if (bridge) bridgeGaps(occ, W, H)
  const rects = []
  for (;;) {
    let r0 = -1
    let c0 = -1
    outer: for (let r = 0; r < H; r++) for (let c = 0; c < W; c++) if (occ[idx(r, c)]) {
      r0 = r
      c0 = c
      break outer
    }
    if (r0 < 0) break
    let c1 = c0
    while (c1 < W && occ[idx(r0, c1)]) c1++
    let r1 = r0 + 1
    down: while (r1 < H) {
      for (let c = c0; c < c1; c++) if (!occ[idx(r1, c)]) break down
      r1++
    }
    rects.push([r0, c0, r1 - r0, c1 - c0])
    for (let r = r0; r < r1; r++) for (let c = c0; c < c1; c++) occ[idx(r, c)] = 0
    if (rects.length >= maxRects) break
  }
  return rects
}
