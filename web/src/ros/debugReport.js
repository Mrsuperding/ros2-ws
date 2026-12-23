// ?debug=1 自检：运行若干秒后把报告写入 <script id="debug-report" type="application/json">，
// 供无头浏览器 --dump-dom 读取，实现无需人眼看的自动化冒烟测试。
import {
  state,
  settings,
  msgs,
  meta,
  tf,
  robotDescription,
  sendNavGoal,
  publish,
  ensureTopic,
  mapState,
  currentMap,
  localMapBounds,
  startLocalMap,
  useServerMap,
  simBuildWorld,
  simStart,
  simStop,
  simStatus,
  simState,
  callService,
} from './store.js'
import { render2D } from '../viz/render2d.js'
import { createDisplay } from '../viz/registry.js'

export function isDebug() {
  return typeof location !== 'undefined' && new URLSearchParams(location.search).get('debug') === '1'
}

const DEMO_EXTRA = [
  ['marker', '/demo/markers', '#ffffff'],
  ['image', '/demo/camera/image_raw', '#ffffff'],
  ['pointcloud', '/demo/points', '#38bdf8'],
]

function classify(r, g, b) {
  if (Math.abs(r - 48) < 5 && Math.abs(g - 48) < 5 && Math.abs(b - 48) < 5) return 'background'
  if (r > 215 && g > 215 && b > 215) return 'white'
  if (r < 45 && g < 45 && b < 45) return 'black'
  if (r > 180 && g < 120 && b < 120) return 'red'
  if (r < 110 && g > 150 && b > 180) return 'cyan'
  if (b > 180 && r < 120) return 'blue'
  if (r > 180 && b > 180 && g < 120) return 'magenta'
  if (r < 120 && g > 160 && b < 130) return 'green'
  if (Math.abs(r - g) < 12 && Math.abs(g - b) < 12 && r > 80 && r < 200) return 'gray'
  return 'other'
}

function offlineRenderStats(displays) {
  const W = 800
  const H = 800
  const cv = document.createElement('canvas')
  cv.width = W
  cv.height = H
  const ctx = cv.getContext('2d')
  render2D(ctx, { cx: 0, cy: 0, scale: 100 }, W, H, displays, settings.fixedFrame, {})
  const data = ctx.getImageData(0, 0, W, H).data
  const counts = {}
  for (let i = 0; i < data.length; i += 16) {
    const k = classify(data[i], data[i + 1], data[i + 2])
    counts[k] = (counts[k] || 0) + 1
  }
  return counts
}

/** 每个通用演示显示（Marker / Image / PointCloud2）单独启用时相对"全部禁用"的像素统计差值 */
function extraDiff() {
  const isExtra = (d) => DEMO_EXTRA.some((e) => e[1] === d.topic)
  const base = settings.displays.map((d) => (isExtra(d) ? { ...d, enabled: false } : d))
  if (!settings.displays.some(isExtra)) return null
  const baseStats = offlineRenderStats(base)
  const out = {}
  for (const [, topic] of DEMO_EXTRA) {
    const d = settings.displays.find((x) => x.topic === topic)
    if (!d) continue
    const one = offlineRenderStats(base.map((x) => (x.topic === topic ? { ...x, enabled: true } : x)))
    const diff = {}
    for (const k of new Set([...Object.keys(one), ...Object.keys(baseStats)])) {
      const v = (one[k] || 0) - (baseStats[k] || 0)
      if (v) diff[k] = v
    }
    // solo：只启用这一个显示（其余全部关闭），用于判断渲染器是否有任何输出
    const solo = offlineRenderStats(settings.displays.map((x) => ({ ...x, enabled: x.topic === topic })))
    out[topic] = { diff, solo, props: d.props, msgKeys: Object.keys(msgs[topic] || {}), markers: Array.isArray(msgs[topic]?.markers) ? msgs[topic].markers.length : undefined }
  }
  return out
}

/**
 * 地图方向探针：离屏只渲染地图，在已知的"障碍 / 空闲"世界坐标处取色，验证位图没有上下/左右镜像。
 * 使用离线演示房间的家具位置：BOXES = (-1.2,0.6) (1.4,-0.6) (0.2,1.6)。
 */
function mapOrientationProbe() {
  if (settings.source !== 'demo') return null // 探针按离线演示房间的家具位置取样，其它数据源跳过
  const mapDisplay = settings.displays.find((d) => d.kind === 'map' && msgs[d.topic])
  if (!mapDisplay) return null
  const W = 800
  const H = 800
  const scale = 100
  const cv = document.createElement('canvas')
  cv.width = W
  cv.height = H
  const ctx = cv.getContext('2d')
  render2D(ctx, { cx: 0, cy: 0, scale }, W, H, [{ ...mapDisplay, enabled: true }], settings.fixedFrame, {})
  const at = (x, y) => {
    const px = Math.round(W / 2 + x * scale)
    const py = Math.round(H / 2 - y * scale)
    const d = ctx.getImageData(px, py, 1, 1).data
    return [d[0], d[1], d[2], d[3]]
  }
  const isWall = (p) => p[0] < 60 && p[1] < 60 && p[2] < 60
  const isFree = (p) => p[0] > 150 && p[1] > 150
  const probes = [
    { name: 'box@(-1.2,0.6)', expect: 'wall', p: at(-1.2, 0.6) },
    { name: 'box@(1.4,-0.6)', expect: 'wall', p: at(1.4, -0.6) },
    { name: 'box@(0.2,1.6)', expect: 'wall', p: at(0.2, 1.6) },
    { name: 'free@(1.2,0.6)', expect: 'free', p: at(1.2, 0.6) },
    { name: 'free@(-1.4,-0.6)', expect: 'free', p: at(-1.4, -0.6) },
    { name: 'free@(0.2,-1.6)', expect: 'free', p: at(0.2, -1.6) },
  ]
  for (const q of probes) q.ok = q.expect === 'wall' ? isWall(q.p) : isFree(q.p)
  return { ok: probes.every((q) => q.ok), probes }
}

function build() {
  const rep = {
    status: state.status,
    statusDetail: state.statusDetail,
    lastError: state.lastError,
    source: settings.source,
    mode: settings.mode,
    view: settings.view,
    topicsKnown: state.topicsKnown,
    topicsError: state.topicsError,
    topicCount: state.topics.length,
    frames: tf.names(),
    chainLaserToMap: tf.chain('laser_frame', 'map'),
    odom: { x: +state.odom.x.toFixed(3), y: +state.odom.y.toFixed(3), yaw: +state.odom.yaw.toFixed(3), v: +state.odom.v.toFixed(3) },
    nav: { ...state.nav },
    simTime: +state.simTime.toFixed(2),
    rtf: +state.rtf.toFixed(2),
    robotDescriptionChars: robotDescription.value.length,
    displays: settings.displays.map((d) => ({ name: d.name, kind: d.kind, topic: d.topic, enabled: d.enabled })),
    topics: Object.keys(meta)
      .sort()
      .map((t) => ({ topic: t, hz: +meta[t].hz.toFixed(1), count: meta[t].count })),
    canvases: [...document.querySelectorAll('canvas')].map((c) => ({ w: c.width, h: c.height, cls: c.className })),
    render2d: null,
    webgl: null,
  }
  try {
    rep.render2d = offlineRenderStats(settings.displays)
    rep.extraDiff = extraDiff()
    rep.mapOrientation = mapOrientationProbe()
  } catch (e) {
    rep.render2d = 'error: ' + (e.message || e)
  }
  try {
    rep.webgl = window.__viz3dInfo ? window.__viz3dInfo() : null
  } catch {
    rep.webgl = null
  }
  return rep
}

export function scheduleDebugReport(delayMs = 5000) {
  // 自检模式加入 Marker / Image / PointCloud2 演示显示，验证通用可视化渲染
  for (const [kind, topic, color] of DEMO_EXTRA) {
    const d = createDisplay(kind, topic, { name: `自检 · ${topic}`, props: { color } })
    if (d) settings.displays.push(d)
  }
  const emit = (rep, id) => {
    const el = document.createElement('script')
    el.id = id
    el.type = 'application/json'
    el.textContent = JSON.stringify(rep)
    document.body.appendChild(el)
    console.log('DEBUG-REPORT ' + JSON.stringify(rep))
  }
  setTimeout(() => {
    let rep
    try {
      rep = build()
    } catch (e) {
      rep = { fatal: String(e.message || e) }
    }
    emit(rep, 'debug-report')
    document.title = 'DEBUG-READY'
    // 第五阶段（仅 ROS 模式，由第四阶段完成后触发）：仿真世界建模 -> 启动 -> 状态 -> 停止
    async function runSimPhase() {
      const rep5 = { skipped: settings.source !== 'ros' }
      if (rep5.skipped) return emit(rep5, 'debug-report-5')
      // 无头浏览器的虚拟时间在页面没有定时器时会直接跳到预算末尾；保活定时器让等待真实网络响应时时间小步推进
      const keepAlive = setInterval(() => {}, 50)
      try {
        // 服务不存在时必须把 rosbridge 的错误原因显示出来（而不是无信息的兜底文案）
        try {
          await callService('/sim_manager/does_not_exist', 'std_msgs/srv/Trigger', {}, 30000, 10)
          rep5.missingServiceError = 'NO ERROR RAISED'
        } catch (e) {
          rep5.missingServiceError = String(e.message || e)
        }
        rep5.missingServiceOk = /does not exist|不存在/.test(rep5.missingServiceError || '')
        const cm = currentMap()
        rep5.mapInfo = cm ? { w: cm.info?.width, h: cm.info?.height, len: cm.data?.length, source: mapState.source } : null
        const built = await simBuildWorld({ type: 'current' })
        rep5.built = built ? { walls: built.walls, bounds: built.bounds, world: built.world } : null
        rep5.buildError = simState.error
        const started = await simStart()
        rep5.started = !!started
        rep5.startError = simState.error
        const st = await simStatus()
        rep5.runningAfterStart = !!st?.running
        const stopped = await simStop()
        const st2 = await simStatus()
        rep5.runningAfterStop = !!st2?.running
        rep5.stopped = !!stopped
        rep5.ok = !!built && !!started && rep5.runningAfterStart && !!stopped && !rep5.runningAfterStop && rep5.missingServiceOk
      } catch (e) {
        rep5.fatal = String(e.message || e)
      }
      clearInterval(keepAlive)
      emit(rep5, 'debug-report-5')
    }
    // 第二阶段：下发一个导航目标，验证 路径规划 / 执行反馈 / 状态 链路（轮询直到机器人开始移动）
    try {
      const ok = sendNavGoal({ x: 2.0, y: 1.6, yaw: 0.5 })
      const x0 = state.odom.x
      const t0 = performance.now()
      const poll = () => {
        const moved = Math.abs(state.odom.x - x0) > 0.05 || Math.abs(state.odom.y + 1.9) > 0.05
        if ((moved && (meta['/plan']?.count || 0) > 0) || performance.now() - t0 > 8000) {
          const rep2 = build()
          rep2.goalPublished = ok
          emit(rep2, 'debug-report-2')
          // 第三阶段：模拟遥控"前进"按钮的指针事件，验证 UI -> /cmd_vel -> 机器人运动
          setTimeout(() => {
            const btn = document.querySelector('.pad .up')
            const rep3 = { found: !!btn, disabled: btn?.disabled ?? null, status: state.status }
            if (btn && !btn.disabled) {
              const x0 = state.odom.x
              const y0 = state.odom.y
              btn.dispatchEvent(new PointerEvent('pointerdown', { bubbles: true, cancelable: true, button: 0 }))
              setTimeout(() => {
                btn.dispatchEvent(new PointerEvent('pointerup', { bubbles: true, cancelable: true, button: 0 }))
                // 回声同步：服务端按序处理，收到 /__ping 回显即说明之前的 /cmd_vel 与随后的 /odom 已到达
                ensureTopic('/__ping', { type: 'std_msgs/msg/String' })
                const before = meta['/__ping']?.count || 0
                publish('/__ping', 'std_msgs/msg/String', { data: 'teleop' })
                const wait = (n) => {
                  if ((meta['/__ping']?.count || 0) > before || n > 200) {
                    rep3.from = [+x0.toFixed(3), +y0.toFixed(3)]
                    rep3.to = [+state.odom.x.toFixed(3), +state.odom.y.toFixed(3)]
                    rep3.moved = +Math.hypot(state.odom.x - x0, state.odom.y - y0).toFixed(3)
                    rep3.odomCount = meta['/odom']?.count || 0
                    emit(rep3, 'debug-report-3')
                  } else setTimeout(() => wait(n + 1), 25)
                }
                wait(0)
              }, 1500)
            } else emit(rep3, 'debug-report-3')
            // 第四阶段：从头建图 —— 清空后用激光实时构建，验证墙体能从激光"长出来"
            setTimeout(() => {
              const rep4 = { before: mapState.source }
              try {
                publish('/navigate_to_pose/_cancel', 'action_msgs/msg/GoalID', { uuid: new Array(16).fill(0) })
                publish('/cmd_vel', 'geometry_msgs/msg/Twist', { linear: { x: 0, y: 0, z: 0 }, angular: { x: 0, y: 0, z: 0 } })
                startLocalMap()
                if (settings.source !== 'demo') {
                  // ROS 模式下激光按真实时间到达，无头浏览器的虚拟时间等不到足够的帧；此处只验证模式切换
                  rep4.skipped = true
                  rep4.sourceAfterStart = mapState.source
                  useServerMap()
                  rep4.sourceAfterRestore = mapState.source
                  rep4.ok = rep4.sourceAfterStart === 'local' && rep4.sourceAfterRestore === 'server'
                  emit(rep4, 'debug-report-4')
                  setTimeout(runSimPhase, 600)
                  return
                }
                const t0 = performance.now()
                const poll4 = (n) => {
                  const b = localMapBounds()
                  if ((mapState.scans >= 5 && b) || n > 300) {
                    rep4.source = mapState.source
                    rep4.scans = mapState.scans
                    rep4.bounds = b
                    // 探针：房间左墙在 x=-3.0（map 系约 -2.97）。在墙体附近的小窗口内找障碍格，墙前找空闲格，远处角落应为未知
                    const m = currentMap()
                    const res = m.info.resolution
                    const count = (x0, x1, y0, y1, val) => {
                      let n = 0
                      for (let x = x0; x <= x1; x += res)
                        for (let y = y0; y <= y1; y += res) {
                          const c = Math.floor((x - m.info.origin.position.x) / res)
                          const r = m.info.height - 1 - Math.floor((y - m.info.origin.position.y) / res)
                          if (m.data[r * m.info.width + c] === val) n++
                        }
                      return n
                    }
                    const p = state.odom
                    rep4.robot = [+p.x.toFixed(2), +p.y.toFixed(2)]
                    rep4.wall = count(-3.1, -2.9, p.y - 0.12, p.y + 0.12, 100)
                    rep4.free = count(-2.75, -2.5, p.y - 0.12, p.y + 0.12, 0)
                    rep4.unknown = count(2.75, 2.85, 2.25, 2.35, -1)
                    rep4.ok = rep4.scans >= 5 && rep4.wall >= 1 && rep4.free >= 1 && rep4.unknown >= 1
                    useServerMap()
                    emit(rep4, 'debug-report-4')
                    // 第四阶段完成后再跑第五阶段，保证拿到的是服务器地图而不是刚清空的实时地图
                    setTimeout(runSimPhase, 600)
                  } else setTimeout(() => poll4(n + 1), 50)
                }
                poll4(0)
              } catch (e) {
                rep4.fatal = String(e.message || e)
                emit(rep4, 'debug-report-4')
                setTimeout(runSimPhase, 600)
              }
            }, 800)
          }, 1500)
        } else setTimeout(poll, 200)
      }
      poll()
    } catch (e) {
      emit({ fatal: String(e.message || e) }, 'debug-report-2')
    }
  }, delayMs)
}