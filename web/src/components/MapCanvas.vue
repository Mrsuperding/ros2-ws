<script setup>
// OccupancyGrid + laser + robot pose rendering on canvas.
// Map data: nav_msgs/OccupancyGrid (values -1 unknown, 0 free, 100 occupied)
import { ref, watch, onMounted } from 'vue'

const props = defineProps({
  map: Object,   // {width, height, resolution, origin, data}
  odom: Object,  // {x, y, yaw}
  scan: Object,  // {min, count}
})

const canvas = ref(null)

function draw() {
  const cv = canvas.value
  if (!cv) return
  const ctx = cv.getContext('2d')
  ctx.fillStyle = '#101216'
  ctx.fillRect(0, 0, cv.width, cv.height)

  if (!props.map || !props.map.data) {
    ctx.fillStyle = '#555'
    ctx.font = '14px sans-serif'
    ctx.fillText('等待 /map ...', 20, 30)
    return
  }

  const { width: mw, height: mh, resolution: res, origin, data } = props.map
  // scale map into canvas, keep aspect
  const scale = Math.min(cv.width / mw, cv.height / mh)
  const ox = (cv.width - mw * scale) / 2
  const oy = (cv.height - mh * scale) / 2

  // draw occupancy grid via ImageData
  const img = ctx.createImageData(mw, mh)
  for (let i = 0; i < data.length; i++) {
    const v = data[i]
    let r = 16, g = 18, b = 22
    if (v < 0) { r = 40; g = 42; b = 48 }          // unknown
    else if (v === 0) { r = 208; g = 208; b = 208 } // free
    else if (v >= 65) { r = 230; g = 76; b = 60 }   // occupied
    else { r = 120; g = 120; b = 120 }              // partial
    img.data[i * 4] = r
    img.data[i * 4 + 1] = g
    img.data[i * 4 + 2] = b
    img.data[i * 4 + 3] = 255
  }
  // offscreen canvas for the grid, then drawImage with flip (pgm row 0 = top)
  const off = document.createElement('canvas')
  off.width = mw
  off.height = mh
  off.getContext('2d').putImageData(img, 0, 0)
  ctx.save()
  ctx.translate(ox, oy + mh * scale)
  ctx.scale(scale, -scale)
  ctx.drawImage(off, 0, 0)
  ctx.restore()

  // world -> canvas: x = ox + (wx - origin.x)/res * scale
  //                 y = oy + (mh - (wy - origin.y)/res) * scale
  const wx = (v) => ox + ((v - origin.x) / res) * scale
  const wy = (v) => oy + (mh - (v - origin.y) / res) * scale

  // robot pose arrow
  const px = wx(props.odom.x)
  const py = wy(props.odom.y)
  ctx.save()
  ctx.translate(px, py)
  ctx.rotate(-props.odom.yaw)  // canvas y is flipped
  ctx.fillStyle = '#4fc3f7'
  ctx.beginPath()
  ctx.moveTo(10, 0)
  ctx.lineTo(-6, 6)
  ctx.lineTo(-6, -6)
  ctx.closePath()
  ctx.fill()
  ctx.restore()

  // scan min ring (safety distance indicator)
  if (props.scan.min > 0) {
    ctx.strokeStyle = 'rgba(255, 200, 60, 0.5)'
    ctx.beginPath()
    ctx.arc(px, py, props.scan.min / res * scale, 0, Math.PI * 2)
    ctx.stroke()
  }
}

onMounted(draw)
watch(() => [props.map, props.odom.x, props.odom.y, props.odom.yaw, props.scan.min], draw, {
  deep: false,
})
</script>

<template>
  <canvas ref="canvas" width="640" height="480" class="map-canvas" />
</template>

<style scoped>
.map-canvas {
  width: 100%;
  height: auto;
  background: #101216;
  border-radius: 6px;
}
</style>
