<script setup>
// RViz 风格 2D 俯视视口：平移缩放、适配地图、跟随机器人、设位姿工具（点击定位、拖拽定向）。
import { ref, reactive, computed, watch, onMounted, onBeforeUnmount } from 'vue'
import { render2D, effectiveFixed, poseOf } from '../viz/render2d.js'
import {
  settings,
  state,
  msgs,
  tfVersion,
  publishInitialPose,
  sendNavGoal,
  mapState,
  currentMap,
  localMapBounds,
  startLocalMap,
  clearLocalMap,
  useServerMap,
} from '../ros/store.js'
import { OVERLAY_GROUPS, overlayGroupEnabled, toggleOverlayGroup } from '../viz/registry.js'

const props = defineProps({
  tool: { type: String, default: 'pan' }, // pan | goal | initial
  displays: { type: Array, default: () => [] },
  fixedFrame: { type: String, default: 'map' },
})
const emit = defineEmits(['status', 'pose-published'])

const wrap = ref(null)
const canvas = ref(null)

const view = reactive({ cx: 0, cy: 0, scale: 90 })
const follow = ref(false)
const mouse = reactive({ x: 0, y: 0, inside: false })
const preview = reactive({ active: false, x: 0, y: 0, yaw: 0, kind: 'goal' })

let ctx = null
let dpr = 1
let W = 0
let H = 0
let raf = 0
let dirty = true
let lastVersion = -1
let lastTf = -1
let autoFitPending = true
const caches = {}
let drag = null // {kind, x, y, yaw, sx, sy, moved}
let pan = null // {sx, sy, cx, cy}
let spaceHeld = false

function resize() {
  const el = wrap.value
  if (!el) return
  dpr = Math.min(2, window.devicePixelRatio || 1)
  W = el.clientWidth
  H = el.clientHeight
  const cv = canvas.value
  cv.width = Math.max(1, Math.round(W * dpr))
  cv.height = Math.max(1, Math.round(H * dpr))
  ctx = cv.getContext('2d')
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0)
  dirty = true
}

function screenToWorld(sx, sy) {
  return { x: (sx - W / 2) / view.scale + view.cx, y: -(sy - H / 2) / view.scale + view.cy }
}

function fitToContent() {
  // 实时建图模式：按已观测区域取景（没有观测时对准机器人）
  if (mapState.source === 'local') {
    const b = localMapBounds()
    if (!b) {
      const p = robotPose()
      view.cx = p.x
      view.cy = p.y
      view.scale = Math.max(view.scale, 60)
      follow.value = false
      dirty = true
      return
    }
    view.cx = (b.minX + b.maxX) / 2
    view.cy = (b.minY + b.maxY) / 2
    const w = Math.max(1, b.maxX - b.minX + 2)
    const h = Math.max(1, b.maxY - b.minY + 2)
    view.scale = Math.max(10, Math.min((W - 40) / w, (H - 40) / h))
    follow.value = false
    dirty = true
    return
  }
  let m = currentMap()
  if (!m) {
    for (const d of props.displays) {
      if ((d.kind === 'map' || d.kind === 'costmap') && msgs[d.topic]) {
        m = msgs[d.topic]
        break
      }
    }
  }
  if (!m?.info) {
    view.cx = 0
    view.cy = 0
    view.scale = Math.max(40, Math.min(W, H) / 8)
    dirty = true
    return
  }
  const info = m.info
  const w = info.width * info.resolution
  const h = info.height * info.resolution
  const pose = poseOf(m.header?.frame_id, effectiveFixed(props.fixedFrame)) || { x: 0, y: 0 }
  const cx = info.origin.position.x + w / 2 + pose.x
  const cy = info.origin.position.y + h / 2 + pose.y
  view.cx = cx
  view.cy = cy
  view.scale = Math.max(10, Math.min((W - 40) / w, (H - 40) / h))
  follow.value = false
  dirty = true
}

function zoomAt(sx, sy, factor) {
  const before = screenToWorld(sx, sy)
  view.scale = Math.min(2000, Math.max(2, view.scale * factor))
  const after = screenToWorld(sx, sy)
  view.cx += before.x - after.x
  view.cy += before.y - after.y
  dirty = true
}

function robotPose() {
  const eff = effectiveFixed(props.fixedFrame)
  let frame = 'base_footprint'
  if (!poseOf(frame, eff)) frame = 'base_link'
  return poseOf(frame, eff) || { x: state.odom.x, y: state.odom.y, yaw: state.odom.yaw }
}

function loop() {
  raf = requestAnimationFrame(loop)
  if (follow.value) {
    const p = robotPose()
    view.cx += (p.x - view.cx) * 0.15
    view.cy += (p.y - view.cy) * 0.15
    dirty = true
  }
  if (autoFitPending && currentMap()) {
    autoFitPending = false
    fitToContent()
  }
  if (!ctx) return
  if (!dirty && state.msgVersion === lastVersion && tfVersion.value === lastTf) return
  dirty = false
  lastVersion = state.msgVersion
  lastTf = tfVersion.value
  const eff = render2D(ctx, view, W, H, props.displays, props.fixedFrame, caches, { preview: preview.active ? preview : null })
  drawHud(eff, startOverlays.value || {})
}

/** 仿真起点标记：起点工具激活时或刚设置过起点时显示 */
const startOverlays = computed(() => {
  if (props.tool === 'start') return { startPose: settings.sim.start }
  return null
})

function niceLength(px) {
  // 比例尺：选一个约 80~160px 的"整数"长度
  const target = 120 / view.scale
  const pow = Math.pow(10, Math.floor(Math.log10(target)))
  for (const m of [1, 2, 5, 10]) if (m * pow >= target) return m * pow
  return 10 * pow
}

function drawHud(eff, overlays = {}) {
  if (!ctx) return
  ctx.save()
  ctx.font = '11px ui-monospace, Consolas, monospace'
  ctx.textBaseline = 'top'
  // 固定坐标系
  ctx.fillStyle = 'rgba(0,0,0,0.45)'
  ctx.fillRect(8, 8, 118, 18)
  ctx.fillStyle = '#e8eaed'
  ctx.fillText(`Fixed Frame: ${eff}${eff !== props.fixedFrame ? ' (回退)' : ''}`, 14, 12)
  if (mapState.source === 'local') {
    const text = `地图: 激光实时构建 · 已融合 ${mapState.scans} 帧激光`
    const tw = ctx.measureText(text).width
    ctx.fillStyle = 'rgba(0,0,0,0.45)'
    ctx.fillRect(8, 30, tw + 12, 18)
    ctx.fillStyle = '#fbbf24'
    ctx.fillText(text, 14, 34)
  }
  // 比例尺
  const len = niceLength()
  const px = len * view.scale
  ctx.fillStyle = 'rgba(0,0,0,0.45)'
  ctx.fillRect(8, H - 28, px + 16, 20)
  ctx.strokeStyle = '#fff'
  ctx.lineWidth = 2
  ctx.beginPath()
  ctx.moveTo(16, H - 18)
  ctx.lineTo(16 + px, H - 18)
  ctx.stroke()
  ctx.fillStyle = '#fff'
  ctx.fillText(`${len < 1 ? len * 100 + ' cm' : len + ' m'}`, 16, H - 28)
  // 鼠标坐标
  if (mouse.inside) {
    const w = screenToWorld(mouse.x, mouse.y)
    const text = `${w.x.toFixed(2)}, ${w.y.toFixed(2)} m  |  ${view.scale.toFixed(0)} px/m`
    const tw = ctx.measureText(text).width
    ctx.fillStyle = 'rgba(0,0,0,0.45)'
    ctx.fillRect(W - tw - 20, H - 28, tw + 12, 20)
    ctx.fillStyle = '#e8eaed'
    ctx.fillText(text, W - tw - 14, H - 28)
  }
  // 工具提示
  if (props.tool !== 'pan') {
    const text = {
      goal: '点击设置导航目标，拖拽指定朝向（Esc 取消）',
      initial: '点击设置初始位姿，拖拽指定朝向（Esc 取消）',
      start: '点击设置仿真起点，拖拽指定朝向（Esc 取消）',
    }[props.tool]
    const tw = ctx.measureText(text).width
    ctx.fillStyle = 'rgba(0,0,0,0.55)'
    ctx.fillRect((W - tw) / 2 - 12, 8, tw + 24, 20)
    ctx.fillStyle = props.tool === 'start' ? '#ff9800' : '#fbbf24'
    ctx.fillText(text, (W - tw) / 2, 12)
  }
  // 仿真起点标记（橙色）
  if (overlays.startPose) {
    const { X, Y } = makeXf(view, w, h)
    const p = overlays.startPose
    const len = Math.max(16, 0.4 * view.scale)
    ctx.save()
    ctx.strokeStyle = '#ff9800'
    ctx.fillStyle = '#ff9800'
    ctx.lineWidth = 2
    ctx.beginPath()
    ctx.arc(X(p.x), Y(p.y), 5, 0, Math.PI * 2)
    ctx.fill()
    ctx.beginPath()
    ctx.moveTo(X(p.x), Y(p.y))
    ctx.lineTo(X(p.x) + len * Math.cos(-p.yaw), Y(p.y) + len * Math.sin(-p.yaw))
    ctx.stroke()
    ctx.restore()
  }
  ctx.restore()
}

// ---------- 指针交互 ----------

function onPointerDown(ev) {
  const el = canvas.value
  el.setPointerCapture(ev.pointerId)
  const r = el.getBoundingClientRect()
  const sx = ev.clientX - r.left
  const sy = ev.clientY - r.top
  if (ev.button === 1 || props.tool === 'pan' || spaceHeld) {
    pan = { sx, sy, cx: view.cx, cy: view.cy }
    return
  }
  if (ev.button !== 0) return
  const w = screenToWorld(sx, sy)
  drag = { kind: props.tool, x: w.x, y: w.y, yaw: 0, sx, sy, moved: false }
  Object.assign(preview, { active: true, x: w.x, y: w.y, yaw: 0, kind: props.tool })
  dirty = true
}

function onPointerMove(ev) {
  const r = canvas.value.getBoundingClientRect()
  const sx = ev.clientX - r.left
  const sy = ev.clientY - r.top
  mouse.x = sx
  mouse.y = sy
  mouse.inside = true
  if (pan) {
    view.cx = pan.cx - (sx - pan.sx) / view.scale
    view.cy = pan.cy + (sy - pan.sy) / view.scale
    follow.value = false
    dirty = true
  } else if (drag) {
    if (Math.hypot(sx - drag.sx, sy - drag.sy) > 8) drag.moved = true
    if (drag.moved) {
      const w = screenToWorld(sx, sy)
      drag.yaw = Math.atan2(w.y - drag.y, w.x - drag.x)
      preview.yaw = drag.yaw
    }
    dirty = true
  } else dirty = true
}

function onPointerUp() {
  if (pan) {
    pan = null
    return
  }
  if (!drag) return
  const d = drag
  drag = null
  preview.active = false
  dirty = true
  let ok = false
  if (d.kind === 'goal') ok = sendNavGoal({ x: d.x, y: d.y, yaw: d.yaw })
  else if (d.kind === 'initial') ok = publishInitialPose({ x: d.x, y: d.y, yaw: d.yaw })
  else if (d.kind === 'start') {
    settings.sim.start = { x: +d.x.toFixed(3), y: +d.y.toFixed(3), yaw: +d.yaw.toFixed(4) }
    ok = true
  }
  emit('pose-published', { kind: d.kind, ok })
}

function onPointerLeave() {
  mouse.inside = false
  dirty = true
}

function onWheel(ev) {
  ev.preventDefault()
  const r = canvas.value.getBoundingClientRect()
  zoomAt(ev.clientX - r.left, ev.clientY - r.top, ev.deltaY < 0 ? 1.15 : 1 / 1.15)
}

function onDblClick() {
  fitToContent()
}

function onKeyDown(ev) {
  if (ev.code === 'Space' && !isTyping(ev.target)) {
    spaceHeld = true
    canvas.value?.classList.add('grab')
  }
  if (ev.code === 'Escape') {
    drag = null
    preview.active = false
    dirty = true
  }
}
function onKeyUp(ev) {
  if (ev.code === 'Space') {
    spaceHeld = false
    canvas.value?.classList.remove('grab')
  }
}
function isTyping(t) {
  return t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable)
}

function zoomIn() {
  zoomAt(W / 2, H / 2, 1.3)
}
function zoomOut() {
  zoomAt(W / 2, H / 2, 1 / 1.3)
}
function toggleFollow() {
  follow.value = !follow.value
}

defineExpose({ fitToContent, zoom: (f) => zoomAt(W / 2, H / 2, f), toggleFollow })

let ro = null
onMounted(() => {
  resize()
  ro = new ResizeObserver(() => resize())
  ro.observe(wrap.value)
  const cv = canvas.value
  cv.addEventListener('wheel', onWheel, { passive: false })
  cv.addEventListener('dblclick', onDblClick)
  window.addEventListener('keydown', onKeyDown)
  window.addEventListener('keyup', onKeyUp)
  loop()
})

onBeforeUnmount(() => {
  cancelAnimationFrame(raf)
  ro?.disconnect()
  const cv = canvas.value
  cv?.removeEventListener('wheel', onWheel)
  cv?.removeEventListener('dblclick', onDblClick)
  window.removeEventListener('keydown', onKeyDown)
  window.removeEventListener('keyup', onKeyUp)
})

watch(
  () => props.displays.map((d) => d.id + d.enabled + d.topic + JSON.stringify(d.props)).join('|'),
  () => (dirty = true),
)
watch(follow, (f) => emit('status', { follow: f }))
watch(
  () => state.status,
  () => {
    autoFitPending = true
  },
)
</script>

<template>
  <div ref="wrap" class="vp2d">
    <canvas
      ref="canvas"
      class="cv"
      :class="{ grab: tool === 'pan', cross: tool !== 'pan' }"
      @pointerdown.prevent="onPointerDown"
      @pointermove="onPointerMove"
      @pointerup="onPointerUp"
      @pointercancel="onPointerUp"
      @pointerleave="onPointerLeave"
    />
    <div class="vp-tools">
      <button class="btn sm" title="放大" @click="zoomIn()">＋</button>
      <button class="btn sm" title="缩小" @click="zoomOut()">－</button>
      <button class="btn sm" title="适配地图（双击画布同样有效）" @click="fitToContent()">适配</button>
      <button class="btn sm" :class="{ active: follow }" title="视角跟随机器人" @click="toggleFollow()">跟随</button>
      <template v-if="mapState.source === 'local'">
        <button class="btn sm" title="清空当前实时构建的地图，继续从零开始" @click="clearLocalMap(); fitToContent()">清空</button>
        <button class="btn sm" title="切回显示 slam_toolbox / map_server 发布的 /map" @click="useServerMap(); fitToContent()">显示服务器地图</button>
      </template>
      <button v-else class="btn sm" title="清空显示，改用激光在浏览器里实时构建地图：机器人走到哪，地图长到哪（slam_toolbox 自身的地图不受影响）" @click="startLocalMap(); fitToContent()">从头建图</button>
    </div>
    <div class="vp-overlays">
      <span class="lbl">叠加层</span>
      <button
        v-for="g in OVERLAY_GROUPS"
        :key="g.id"
        class="btn sm"
        :class="{ active: overlayGroupEnabled(settings.displays, g) }"
        :title="`显示 / 隐藏 ${g.label}（可在左侧 Displays 面板细调）`"
        @click="toggleOverlayGroup(settings.displays, g)"
      >{{ g.label }}</button>
    </div>
  </div>
</template>

<style scoped>
.vp2d {
  position: relative;
  width: 100%;
  height: 100%;
  overflow: hidden;
  background: #303030;
}
.cv {
  display: block;
  width: 100%;
  height: 100%;
}
.cv.grab {
  cursor: grab;
}
.cv.cross {
  cursor: crosshair;
}
.vp-tools {
  position: absolute;
  right: 10px;
  top: 10px;
  display: flex;
  gap: 4px;
}
.vp-overlays {
  position: absolute;
  left: 50%;
  bottom: 12px;
  transform: translateX(-50%);
  display: flex;
  align-items: center;
  gap: 4px;
  padding: 4px 6px;
  border-radius: 8px;
  background: rgba(0, 0, 0, 0.45);
}
.vp-overlays .lbl {
  font-size: 11px;
  color: rgba(255, 255, 255, 0.7);
  margin-right: 2px;
}
</style>
