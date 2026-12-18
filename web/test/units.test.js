import { test } from 'node:test'
import assert from 'node:assert/strict'
import {
  quatToYaw,
  yawToQuat,
  quatRotate,
  quatMultiply,
  composePose,
  rpyToQuat,
  decodeBytes,
  pointRosToThree,
  quatRosToThree,
  stampToSec,
  wrapAngle,
} from '../src/viz/geom.js'
import { FrameTree } from '../src/viz/frames.js'
import { mapColor, costmapColor, buildMapPalette, buildCostmapPalette, gridToPalette } from '../src/viz/colormap.js'
import { buildMap, buildCostmap, raycast, findPath, isOccupied, cropCostmap, ROOM, BOXES } from '../src/demo/room.js'
import { suggestKind, createDisplay, defaultDisplays, topicsFor, KINDS } from '../src/viz/registry.js'
import { decodePointCloud2 } from '../src/viz/pointcloud.js'
import { decomposeRects, bridgeGaps } from '../src/viz/gridproc.js'
import { LocalOccupancyGrid } from '../src/viz/localmap.js'
import { gridToSimRequest, sanitizePose } from '../src/viz/simgrid.js'
import { DEFAULT_SHOW3D, showIn3D } from '../src/viz/registry.js'

test('仿真建模请求：裁剪到已观测区域、origin 换算、int8 base64 编码', () => {
  // 4 x 3 栅格（行 0 为 y 最大处），origin (-1, -1)，分辨率 0.5：
  //   行 0: 未知 未知 未知 未知
  //   行 1: 未知 占据 空闲 未知
  //   行 2: 空闲 空闲 空闲 未知
  const data = Int8Array.from([-1, -1, -1, -1, -1, 100, 0, -1, 0, 0, 0, -1])
  const msg = { info: { width: 4, height: 3, resolution: 0.5, origin: { position: { x: -1, y: -1 } } }, data }
  const req = gridToSimRequest(msg, { margin: 0 })
  assert.deepEqual([req.width, req.height], [3, 2], '裁剪后 3 列 x 2 行')
  // 裁剪区域：列 0..2，行 1..2 -> origin x = -1 + 0*0.5 = -1，y = -1 + (3 - 1 - 2)*0.5 = -1
  assert.deepEqual(req.origin, [-1, -1])
  const raw = Buffer.from(req.data_b64, 'base64')
  const decoded = new Int8Array(raw.buffer, raw.byteOffset, raw.length) // ROS 侧按 int8 解码
  assert.deepEqual([...decoded], [-1, 100, 0, 0, 0, 0], 'int8 语义保持：-1 未知 / 100 占据 / 0 空闲')
  // 带边距：0.5 m = 1 格，裁剪扩展到整张图
  const req2 = gridToSimRequest(msg, { margin: 0.5 })
  assert.deepEqual([req2.width, req2.height], [4, 3])
  assert.deepEqual(req2.origin, [-1, -1])
  // 全未知 -> null；长度不符 -> null
  assert.equal(gridToSimRequest({ info: msg.info, data: new Int8Array(12).fill(-1) }), null)
  assert.equal(gridToSimRequest({ info: msg.info, data: [1, 2, 3] }), null)
  // base64 字符串输入也能解析（rosbridge 可能这样发 int8[]）
  const b64 = Buffer.from(data.buffer).toString('base64')
  assert.equal(gridToSimRequest({ info: msg.info, data: b64 }, { margin: 0 }).width, 3)
  assert.deepEqual(sanitizePose({ x: '1.5', y: NaN, yaw: 'abc' }), { x: 1.5, y: 0, yaw: 0 })
})

test('实时占据栅格：激光沿射线标记空闲、命中处标记障碍，未观测保持未知', () => {
  const g = new LocalOccupancyGrid({ size: 200 }) // 10 m x 10 m，原点居中
  assert.equal(g.bounds(), null)
  const fire = (ranges) => g.integrateScan(ranges, -Math.PI, 0, 0.12, 4.0, { x: 0, y: 0, yaw: Math.PI }) // angle_min=-pi + yaw=pi -> 沿 +x
  fire([2.0]) // 从原点向 +x 发一条射线，命中 2 m 处的墙
  const cellAt = (x, y) => {
    const { c, r } = g.toCell(x, y)
    return g.logOdds[r * g.size + c]
  }
  assert.ok(cellAt(1.0, 0) < 0, '射线穿越处应为空闲')
  assert.ok(cellAt(1.98, 0) < 0, '命中点前一格仍为空闲')
  assert.ok(cellAt(2.02, 0) > 0, '命中处应有障碍证据')
  assert.equal(g.seen[g.toCell(0, 2).r * g.size + g.toCell(0, 2).c], 0, '未扫描区域保持未知')
  // 单次命中不足以判定为障碍（过滤抖动），第二次命中后才判定
  let occ = g.toCell(2.02, 0)
  assert.equal(g.toMessage().data[occ.r * 200 + occ.c], -1)
  fire([2.0])
  assert.equal(g.toMessage().data[occ.r * 200 + occ.c], 100)
  const b = g.bounds()
  assert.ok(Math.abs(b.minX) < 1e-9 && b.maxX >= 2.05 && Math.abs(b.minY) < 1e-9 && b.maxY >= 0.05, JSON.stringify(b))
  // 重复穿越应削弱障碍证据（动态物体离开后被清除）
  for (let k = 0; k < 6; k++) fire([3.0])
  assert.ok(cellAt(2.02, 0) < 1.2, '多次穿越后不再判定为障碍')
  g.reset()
  assert.equal(g.known, 0)
  assert.equal(g.bounds(), null)
})

test('实时占据栅格：过滤打到机器人自身的超近距命中与达到最大量程的无回波', () => {
  const g = new LocalOccupancyGrid({ size: 200 })
  const pose = { x: 0, y: 0, yaw: 0 }
  // 0.15 m 处的"命中"（车身）：应被忽略，不产生任何观测
  g.integrateScan([0.15, 0.15, 0.15], -Math.PI, 2 * Math.PI / 3, 0.12, 4.0, pose)
  assert.equal(g.known, 0)
  // 距离等于 range_max（无回波）：应被忽略
  g.integrateScan([4.0, 4.0, 4.0], -Math.PI, 2 * Math.PI / 3, 0.12, 4.0, pose)
  assert.equal(g.known, 0)
  // 正常命中 1 m 处
  g.integrateScan([1.0, 1.0, 1.0], -Math.PI, 2 * Math.PI / 3, 0.12, 4.0, pose)
  assert.ok(g.known > 0)
  // 可配置最小距离
  const g2 = new LocalOccupancyGrid({ size: 200 })
  g2.integrateScan([0.3, 0.3, 0.3], -Math.PI, 2 * Math.PI / 3, 0.12, 4.0, pose, { minRange: 0.5 })
  assert.equal(g2.known, 0)
})

test('栅格预处理：补桥填补缺口', () => {
  const W = 7
  const H = 5
  const occ = new Uint8Array(W * H)
  // 一行墙线，中间缺一格：x x x _ x x x
  for (let c = 0; c < W; c++) if (c !== 3) occ[2 * W + c] = 1
  bridgeGaps(occ, W, H)
  assert.equal(occ[2 * W + 3], 1, '缺口应被填补')
})

test('矩形分解：带噪声的墙线得到少量整齐矩形', () => {
  const W = 20
  const H = 10
  const data = new Int8Array(W * H)
  for (let c = 0; c < W; c++) data[4 * W + c] = 100 // 墙线
  data[4 * W + 10] = 0 // 单格缺口
  data[4 * W + 15] = 0 // 双格缺口之一
  data[4 * W + 16] = 0
  data[1 * W + 17] = 100 // 孤立噪声点
  const rects = decomposeRects(data, W, H)
  assert.ok(rects.length <= 2, `rects=${JSON.stringify(rects)}`)
  const total = rects.reduce((s, r) => s + r[2] * r[3], 0)
  assert.equal(total, W, '墙线应被完整覆盖为一条')
  assert.ok(!rects.some((r) => r[0] === 1), '孤立噪声点应被去掉')
})

test('3D 默认显示策略：叠加层默认不进 3D 世界', () => {
  for (const d of defaultDisplays()) {
    const expected = DEFAULT_SHOW3D[d.kind] ?? false
    assert.equal(showIn3D(d), expected, d.name)
  }
  assert.equal(showIn3D({ kind: 'laserscan' }), false)
  assert.equal(showIn3D({ kind: 'laserscan', show3d: true }), true)
  assert.equal(showIn3D({ kind: 'map', show3d: undefined }), true)
  assert.equal(showIn3D({ kind: 'image', show3d: true }), false, '2D 专用类型永远不进 3D')
})

test('PointCloud2 解码：xyz float32 小端 base64', () => {
  const buf = new ArrayBuffer(2 * 12)
  const dv = new DataView(buf)
  const pts = [
    [1.5, -2.25, 0.5],
    [3, 4, 5],
  ]
  pts.forEach((p, i) => p.forEach((v, k) => dv.setFloat32(i * 12 + k * 4, v, true)))
  const b64 = Buffer.from(buf).toString('base64')
  const dec = decodePointCloud2({
    header: { frame_id: 'map' },
    width: 2,
    height: 1,
    fields: [
      { name: 'x', offset: 0, datatype: 7, count: 1 },
      { name: 'y', offset: 4, datatype: 7, count: 1 },
      { name: 'z', offset: 8, datatype: 7, count: 1 },
    ],
    is_bigendian: false,
    point_step: 12,
    row_step: 24,
    data: b64,
  })
  assert.equal(dec.n, 2)
  assert.deepEqual([...dec.pos], [1.5, -2.25, 0.5, 3, 4, 5])
  assert.equal(dec.col, null)
  assert.equal(decodePointCloud2({ fields: [] }), null)
})

const near = (a, b, eps = 1e-9) => assert.ok(Math.abs(a - b) < eps, `${a} != ${b}`)

test('四元数 <-> 偏航角往返', () => {
  for (const yaw of [0, 0.3, -2.5, Math.PI - 1e-6, 3.0]) near(quatToYaw(yawToQuat(yaw)), wrapAngle(yaw), 1e-9)
})

test('四元数旋转向量：绕 z 90 度把 x 轴转到 y 轴', () => {
  const v = quatRotate(yawToQuat(Math.PI / 2), { x: 1, y: 0, z: 0 })
  near(v.x, 0, 1e-9)
  near(v.y, 1, 1e-9)
  near(v.z, 0, 1e-9)
})

test('四元数乘法与位姿组合', () => {
  const q = quatMultiply(yawToQuat(Math.PI / 2), yawToQuat(Math.PI / 2))
  near(quatToYaw(q), Math.PI)
  const a = { x: 1, y: 0, z: 0, q: yawToQuat(Math.PI / 2) }
  const b = { x: 1, y: 0, z: 0, q: { x: 0, y: 0, z: 0, w: 1 } }
  const c = composePose(a, b)
  near(c.x, 1)
  near(c.y, 1)
  near(quatToYaw(c.q), Math.PI / 2)
})

test('RPY(固定轴) 转四元数：yaw=90deg', () => {
  near(quatToYaw(rpyToQuat(0, 0, Math.PI / 2)), Math.PI / 2)
  const qx = rpyToQuat(Math.PI / 2, 0, 0)
  // 绕 x 转 90 度：y -> z
  const v = quatRotate(qx, { x: 0, y: 1, z: 0 })
  near(v.z, 1)
  near(v.y, 0)
})

test('base64 / 数组字节解码', () => {
  assert.deepEqual([...decodeBytes('AAH/')], [0, 1, 255])
  assert.deepEqual([...decodeBytes([0, -1, 100])], [0, 255, 100])
})

test('ROS -> Three 坐标换算', () => {
  assert.deepEqual(pointRosToThree({ x: 1, y: 2, z: 3 }), [1, 3, -2])
  // ROS 中绕 z 轴的偏航 = Three 中绕 y 轴的旋转：x 轴应转到 -z（即 ROS 的 +y）
  const q = quatRosToThree(yawToQuat(Math.PI / 2))
  const v = quatRotate(q, { x: 1, y: 0, z: 0 })
  near(v.x, 0, 1e-9)
  near(v.y, 0, 1e-9)
  near(v.z, -1, 1e-9)
})

test('时间戳与角度归一化', () => {
  near(stampToSec({ sec: 12, nanosec: 5e8 }), 12.5)
  near(wrapAngle(Math.PI + 0.5), -Math.PI + 0.5)
})

test('TF 树：链式组合与回退', () => {
  const tf = new FrameTree()
  const T = (parent, child, x, y, yaw) => ({
    header: { frame_id: parent, stamp: { sec: 0, nanosec: 0 } },
    child_frame_id: child,
    transform: { translation: { x, y, z: 0 }, rotation: yawToQuat(yaw) },
  })
  tf.update({ transforms: [T('map', 'odom', 1, 0, 0)] })
  tf.update({ transforms: [T('odom', 'base_link', 0, 1, Math.PI / 2)] })
  tf.update({ transforms: [T('base_link', 'laser_frame', 0.17, 0, 0)] })
  assert.deepEqual(tf.chain('laser_frame', 'map'), ['map', 'odom', 'base_link', 'laser_frame'])
  const p = tf.pose2DIn('laser_frame', 'map')
  near(p.x, 1, 1e-9)
  near(p.y, 1.17, 1e-9)
  near(p.yaw, Math.PI / 2, 1e-9)
  assert.equal(tf.poseIn('nope', 'map'), null)
  // 固定坐标系切到 odom：map 下不可达但 odom 可达
  const p2 = tf.pose2DIn('laser_frame', 'odom')
  near(p2.x, 0)
  near(p2.y, 1.17)
  // 成环
  tf.update({ transforms: [T('base_link', 'odom', 0, 0, 0)] })
  assert.equal(tf.chain('laser_frame', 'map'), null)
})

test('配色：RViz 地图 / 代价地图', () => {
  assert.deepEqual(mapColor(-1, 'rviz', 1), [127, 127, 127, 255])
  assert.deepEqual(mapColor(100, 'rviz', 1), [0, 0, 0, 255])
  assert.deepEqual(mapColor(0, 'rviz', 1), [255, 255, 255, 255])
  assert.deepEqual(costmapColor(0, 0.5), [0, 0, 255, 0])
  assert.deepEqual(costmapColor(100, 0.5), [255, 0, 0, 128])
  assert.deepEqual(costmapColor(99, 0.5), [255, 0, 255, 128])
  assert.deepEqual(costmapColor(255, 0.5).slice(0, 3), [127, 127, 127])
  const pal = buildMapPalette('rviz', 1)
  assert.deepEqual([...pal.slice(255 * 4, 256 * 4)], [127, 127, 127, 255])
  assert.deepEqual([...pal.slice(100 * 4, 101 * 4)], [0, 0, 0, 255])
  const cp = buildCostmapPalette(1)
  const out = new Uint8ClampedArray(4)
  gridToPalette(Uint8Array.from([100]), cp, out)
  assert.deepEqual([...out], [255, 0, 0, 255])
})

test('演示房间：占据、射线、代价地图、寻路', () => {
  assert.equal(isOccupied(0, 0), false)
  assert.equal(isOccupied(-3.2, 0), true)
  assert.equal(isOccupied(BOXES[0].cx, BOXES[0].cy), true)
  const m = buildMap(0.05)
  assert.ok(m.width > 100 && m.height > 100)
  // 水平射线从原点向右打中第二个箱子 x=1.1
  const ranges = raycast(0, 0, 0)
  const i0 = ranges.length / 2 // angle=0 对应索引 n/2
  near(ranges[i0], 1.1, 0.02)
  const cost = buildCostmap(m, 0.18, 0.4)
  // 箱子中心必为致命障碍
  const c0 = Math.floor((BOXES[0].cx - m.origin.x) / m.resolution)
  const r0 = m.height - 1 - Math.floor((BOXES[0].cy - m.origin.y) / m.resolution)
  assert.equal(cost[r0 * m.width + c0], 100)
  // 原点附近是自由区
  const cc = Math.floor((0 - m.origin.x) / m.resolution)
  const rr = m.height - 1 - Math.floor((0 - m.origin.y) / m.resolution)
  assert.equal(cost[rr * m.width + cc], 0)
  const path = findPath(cost, m, [-2.2, -1.9], [2.2, 1.9])
  assert.ok(path && path.length > 5)
  near(path[0][0], -2.2)
  near(path[path.length - 1][1], 1.9)
  const local = cropCostmap(cost, m, 0, 0, 3.0)
  assert.equal(local.width, 60)
  assert.equal(local.data.length, 3600)
})

test('显示注册表：类型推断与默认显示', () => {
  assert.equal(suggestKind('/map', 'nav_msgs/msg/OccupancyGrid'), 'map')
  assert.equal(suggestKind('/global_costmap/costmap', 'nav_msgs/msg/OccupancyGrid'), 'costmap')
  assert.equal(suggestKind('/scan', 'sensor_msgs/msg/LaserScan'), 'laserscan')
  assert.equal(suggestKind('/x', 'nav_msgs/Path'), 'path')
  assert.equal(suggestKind('/x', 'std_msgs/msg/String'), null)
  const d = createDisplay('laserscan', '/scan')
  assert.equal(topicsFor(d)[0], '/scan')
  assert.ok(KINDS[d.kind].qos === 'sensor')
  const all = defaultDisplays()
  assert.ok(all.length >= 10)
  for (const x of all) assert.ok(KINDS[x.kind], x.kind)
})
