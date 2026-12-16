<script setup>
// OccupancyGrid + robot pose + scan ring rendering on canvas.
// Static map layer is cached in an offscreen canvas and rebuilt only when
// /map changes; per-frame work is a cheap drawImage + dynamic overlays.
import { ref, watch, onMounted, onBeforeUnmount } from 'vue'

const props = defineProps({
  map: Object,   // {width, height, resolution, origin, data}
  odom: Object,  // {x, y, yaw}
  scan: Object,  // {min, count}
})

const wrap = ref(null)
const canvas = ref(null)

// cached static map layer (rebuilt only on map change)
let mapLayer = null
let mapLayerKey = ''

function buildMapLayer() {
  const m = props.map
  if (!m || !m.data) {
    mapLayer = null
    return
  }
  const key = m.width + 'x' + m.height + ':' + m.resolution
  if (mapLayer && mapLayerKey === key) return  // same map, keep cache
  mapLayerKey = key
  const off = document.createElement('canvas')
  off.width = m.width
  off.height = m.height
  const octx = off.getContext('2d')
  const img = octx.createImageData(m.width, m.height)
  const data = m.data
  for (let i = 0; i < data.length; i++) {
    const v = data[i]
    let r = 22, g = 24, b = 30
    if (v < 0) { r = 34; g = 36; b = 42 }          // unknown: dark gray
    else if (v === 0) { r = 216; g = 216; b = 216 } // free: light
    else if (v >= 65) { r = 235; g = 82; b = 66 }    // occupied: red
    else { r = 130; g = 130; b = 130 }               // partial
    const p = i * 4
    img.data[p] = r
    img.data[p + 1] = g
    img.data[p + 2] = b
    img.data[p + 3] = 255
  }
  octx.putImageData(img, 0, 0)
  mapLayer = off
}

function draw() {
  const cv = canvas.value
  if (!cv || !wrap.value) return
  // responsive size (fixed aspect, only resize when actually changed)
  const w = wrap.value.clientWidth
  const h = Math.max(360, Math.round(w * 0.75))
  if (cv.width !== w || cv.height !== h) {
    cv.width = w
    cv.height = h
  }
  const ctx = cv.getContext('2d')
  ctx.fillStyle = '#0c0e12'
  ctx.fillRect(0, 0, cv.width, cv.height)

  if (!mapLayer) {
    ctx.fillStyle = '#667'
    ctx.font = '13px system-ui'
    ctx.fillText('等待 /map 话题（Nav2 map_server 未启动或 QoS 不匹配）', 20, 30)
    return
  }

  const { width: mw, height: mh, resolution: res, origin } = props.map
  const scale = Math.min(cv.width / mw, cv.height / mh)
  const ox = (cv.width - mw * scale) / 2
  const oy = (cv.height - mh * scale) / 2

  // blit cached map layer (flip Y: image row 0 is map top = max y)
  ctx.save()
  ctx.imageSmoothingEnabled = false
  ctx.translate(ox, oy + mh * scale)
  ctx.scale(scale, -scale)
  ctx.drawImage(mapLayer, 0, 0)
  ctx.restore()

  // world -> canvas transforms
  const wx = (v) => ox + ((v - origin.x) / res) * scale
  const wy = (v) => oy + (mh - (v - origin.y) / res) * scale

  // grid frame
  ctx.strokeStyle = 'rgba(255,255,255,0.08)'
  ctx.strokeRect(ox, oy, mw * scale, mh * scale)

  // scan min ring (safety distance)
  if (props.scan.min > 0) {
    ctx.strokeStyle = 'rgba(251, 191, 36, 0.45)'
    ctx.setLineDash([4, 4])
    ctx.beginPath()
    ctx.arc(wx(props.odom.x), wy(props.odom.y), (props.scan.min / res) * scale, 0, Math.PI * 2)
    ctx.stroke()
    ctx.setLineDash([])
  }

  // robot pose arrow
  const px = wx(props.odom.x)
  const py = wy(props.odom.y)
  ctx.save()
  ctx.translate(px, py)
  ctx.rotate(-props.odom.yaw)
  ctx.shadowColor = '#38bdf8'
  ctx.shadowBlur = 8
  ctx.fillStyle = '#38bdf8'
  ctx.beginPath()
  ctx.moveTo(12, 0)
  ctx.lineTo(-7, 7)
  ctx.lineTo(-7, -7)
  ctx.closePath()
  ctx.fill()
  ctx.restore()

  // pose label
  ctx.fillStyle = '#9aa3b2'
  ctx.font = '11px system-ui'
  ctx.fillText(
    `(${props.odom.x.toFixed(2)}, ${props.odom.y.toFixed(2)})`,
    px + 14, py - 10,
  )
}

let raf = 0
let dirty = true
function scheduleDraw() {
  dirty = true
  if (!raf) raf = requestAnimationFrame(loop)
}
function loop() {
  raf = 0
  if (dirty) {
    dirty = false
    draw()
  }
  // keep animating while pose/scan keep updating
  if (props.map) raf = requestAnimationFrame(loop)
}

onMounted(() => {
  buildMapLayer()
  scheduleDraw()
  window.addEventListener('resize', scheduleDraw)
})
onBeforeUnmount(() => {
  if (raf) cancelAnimationFrame(raf)
  raf = 0
  window.removeEventListener('resize', scheduleDraw)
})
// rebuild cached map layer only when a new map arrives
watch(() => props.map, () => {
  buildMapLayer()
  scheduleDraw()
})
// dynamic overlays: just mark dirty, no per-pixel work
watch(
  () => [props.odom.x, props.odom.y, props.odom.yaw, props.scan.min],
  scheduleDraw,
)
</script>

<template>
  <div ref="wrap" class="map-wrap">
    <canvas ref="canvas" class="map-canvas" />
  </div>
</template>

<style scoped>
.map-wrap {
  width: 100%;
  border-radius: 8px;
  overflow: hidden;
  background: #0c0e12;
}
.map-canvas {
  display: block;
  width: 100%;
  height: auto;
}
</style>
