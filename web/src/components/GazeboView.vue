<script setup>
// 3D Gazebo-style world view (Three.js).
// Walls are extruded from the /map OccupancyGrid (same data Gazebo's
// room.world was generated from), so the 3D scene matches the 2D map and
// the real sim world. Robot + laser rays are driven by /odom and /scan.
import { ref, watch, onMounted, onBeforeUnmount } from 'vue'
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'

const props = defineProps({
  map: Object,    // {width, height, resolution, origin, data}
  odom: Object,   // {x, y, yaw}
  scanMsg: Object // raw LaserScan message {angle_min, angle_increment, ranges, range_min, range_max}
})

const wrap = ref(null)
let renderer = null
let scene = null
let camera = null
let controls = null
let raf = 0
let disposed = false

// scene objects
let wallGroup = null
let robotGroup = null
let laserLine = null
let ground = null

// ---------- build world from map ----------
function buildWorld() {
  const m = props.map
  if (!m || !m.data) return

  // clear previous walls
  if (wallGroup) {
    scene.remove(wallGroup)
    wallGroup.traverse((o) => {
      if (o.geometry) o.geometry.dispose()
      if (o.material) o.material.dispose()
    })
  }
  wallGroup = new THREE.Group()

  const res = m.resolution
  const ox = m.origin.x
  const oy = m.origin.y
  const W = m.width
  const H = m.height
  const WALL_H = 1.0

  // greedy rectangle decomposition of occupied cells (same algorithm as
  // map_to_world.py, so 3D walls match the Gazebo world exactly)
  const occ = new Uint8Array(W * H)
  for (let i = 0; i < m.data.length; i++) {
    if (m.data[i] >= 65) occ[i] = 1
  }
  const rects = []
  const idx = (r, c) => r * W + c
  let remaining = true
  while (remaining) {
    remaining = false
    // find topmost-leftmost occupied cell
    let r0 = -1, c0 = -1
    outer:
    for (let r = 0; r < H; r++) {
      for (let c = 0; c < W; c++) {
        if (occ[idx(r, c)]) { r0 = r; c0 = c; break outer }
      }
    }
    if (r0 < 0) break
    // extend right
    let c1 = c0
    while (c1 < W && occ[idx(r0, c1)]) c1++
    // extend down
    let r1 = r0 + 1
    down:
    while (r1 < H) {
      for (let c = c0; c < c1; c++) {
        if (!occ[idx(r1, c)]) break down
      }
      r1++
    }
    rects.push([r0, c0, r1 - r0, c1 - c0])
    for (let r = r0; r < r1; r++) {
      for (let c = c0; c < c1; c++) occ[idx(r, c)] = 0
    }
    remaining = true
  }

  // wall material: light gray like Gazebo default
  const wallMat = new THREE.MeshLambertMaterial({ color: 0x9aa0a6 })
  const edgeMat = new THREE.LineBasicMaterial({ color: 0x5f6368 })
  for (const [r0, c0, nrows, ncols] of rects) {
    // skip tiny fragments (same threshold as map_to_world: 0.15m)
    if (ncols * res < 0.15 && nrows * res < 0.15) continue
    const sx = ncols * res
    const sy = nrows * res
    const cx = ox + (c0 + ncols / 2) * res
    const cy = oy + (H - r0 - nrows / 2) * res
    const geo = new THREE.BoxGeometry(sx, WALL_H, sy)
    const mesh = new THREE.Mesh(geo, wallMat)
    mesh.position.set(cx, WALL_H / 2, -cy)  // three: x east, z south (map y -> -z)
    wallGroup.add(mesh)
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat)
    edges.position.copy(mesh.position)
    wallGroup.add(edges)
  }
  scene.add(wallGroup)

  // ground plane sized to map
  if (ground) {
    scene.remove(ground)
    ground.geometry.dispose()
  }
  const gw = W * res
  const gh = H * res
  ground = new THREE.Mesh(
    new THREE.PlaneGeometry(gw, gh),
    new THREE.MeshLambertMaterial({ color: 0xd8d8d8 }),
  )
  ground.rotation.x = -Math.PI / 2
  ground.position.set(ox + gw / 2, 0, -(oy + gh / 2))
  scene.add(ground)

  // frame camera on map center
  const cx = ox + gw / 2
  const cz = -(oy + gh / 2)
  camera.position.set(cx, 8, cz + 8)
  controls.target.set(cx, 0, cz)
  controls.update()
}

// ---------- robot ----------
function buildRobot() {
  robotGroup = new THREE.Group()
  // chassis 0.30 x 0.24 x 0.10 (matches URDF)
  const chassis = new THREE.Mesh(
    new THREE.BoxGeometry(0.30, 0.10, 0.24),
    new THREE.MeshLambertMaterial({ color: 0x4a5568 }),
  )
  chassis.position.y = 0.12
  robotGroup.add(chassis)
  // wheels: cylinders r=0.05 at y=±0.14
  const wheelGeo = new THREE.CylinderGeometry(0.05, 0.05, 0.04, 16)
  wheelGeo.rotateX(Math.PI / 2)
  const wheelMat = new THREE.MeshLambertMaterial({ color: 0x1a1a1a })
  for (const side of [1, -1]) {
    const w = new THREE.Mesh(wheelGeo, wheelMat)
    w.position.set(0, 0.12, side * 0.14)
    robotGroup.add(w)
  }
  // laser: small red box at front (matches URDF laser housing)
  const laser = new THREE.Mesh(
    new THREE.BoxGeometry(0.05, 0.02, 0.05),
    new THREE.MeshLambertMaterial({ color: 0xe53e3e }),
  )
  laser.position.set(0.17, 0.22, 0)
  robotGroup.add(laser)
  scene.add(robotGroup)
}

// ---------- laser rays ----------
const MAX_POINTS = 400
function buildLaser() {
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(MAX_POINTS * 6), 3))
  laserLine = new THREE.LineSegments(
    geo,
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 }),
  )
  laserLine.frustumCulled = false
  scene.add(laserLine)
}

function updateLaser() {
  if (!laserLine || !robotGroup) return
  const s = props.scanMsg
  const pos = laserLine.geometry.attributes.position.array
  let n = 0
  if (s && s.ranges) {
    const step = Math.max(1, Math.floor(s.ranges.length / (MAX_POINTS - 1)))
    const yaw = props.odom.yaw
    const rx = props.odom.x
    const ry = props.odom.y
    for (let i = 0; i < s.ranges.length && n < MAX_POINTS; i += step) {
      const r = s.ranges[i]
      if (!Number.isFinite(r) || r < s.range_min || r > s.range_max) continue
      const a = s.angle_min + i * s.angle_increment + yaw
      const ex = rx + r * Math.cos(a)
      const ey = ry + r * Math.sin(a)
      const p = n * 6
      pos[p] = rx; pos[p + 1] = 0.22; pos[p + 2] = -ry
      pos[p + 3] = ex; pos[p + 4] = 0.22; pos[p + 5] = -ey
      n++
    }
  }
  laserLine.geometry.setDrawRange(0, n * 2)
  laserLine.geometry.attributes.position.needsUpdate = true
}

// ---------- render loop ----------
function animate() {
  if (disposed) return
  raf = requestAnimationFrame(animate)
  // update robot pose (map frame: x east, y north -> three x, -z)
  // map yaw is CCW around +z; three y-rotation is CCW around +y which
  // maps three x -> three z, i.e. map x -> map -y. So map yaw equals
  // +rotation.y (NOT -yaw: z is already flipped via -z, double negation
  // mirrored the heading).
  if (robotGroup) {
    robotGroup.position.set(props.odom.x, 0, -props.odom.y)
    robotGroup.rotation.y = props.odom.yaw
  }
  updateLaser()
  controls.update()
  renderer.render(scene, camera)
}

onMounted(() => {
  const el = wrap.value
  renderer = new THREE.WebGLRenderer({ antialias: true })
  renderer.setSize(el.clientWidth, Math.max(360, el.clientWidth * 0.75))
  renderer.setPixelRatio(window.devicePixelRatio)
  el.appendChild(renderer.domElement)

  scene = new THREE.Scene()
  scene.background = new THREE.Color(0x0f1115)
  scene.fog = new THREE.Fog(0x0f1115, 20, 60)

  camera = new THREE.PerspectiveCamera(50, el.clientWidth / (el.clientWidth * 0.75), 0.1, 200)
  camera.position.set(0, 10, 10)

  controls = new OrbitControls(camera, renderer.domElement)
  controls.enableDamping = true
  controls.maxPolarAngle = Math.PI / 2 - 0.05

  // lights
  scene.add(new THREE.AmbientLight(0xffffff, 0.55))
  const sun = new THREE.DirectionalLight(0xffffff, 0.9)
  sun.position.set(5, 12, 5)
  scene.add(sun)

  buildRobot()
  buildLaser()
  if (props.map) buildWorld()

  animate()
  window.addEventListener('resize', onResize)
})

function onResize() {
  const el = wrap.value
  if (!el || !renderer) return
  const w = el.clientWidth
  const h = Math.max(360, w * 0.75)
  renderer.setSize(w, h)
  camera.aspect = w / h
  camera.updateProjectionMatrix()
}

onBeforeUnmount(() => {
  disposed = true
  if (raf) cancelAnimationFrame(raf)
  window.removeEventListener('resize', onResize)
  controls && controls.dispose()
  renderer && renderer.dispose()
})

watch(() => props.map, buildWorld)
</script>

<template>
  <div ref="wrap" class="gz-wrap" />
</template>

<style scoped>
.gz-wrap {
  width: 100%;
  border-radius: 8px;
  overflow: hidden;
  background: #0f1115;
}
.gz-wrap :deep(canvas) {
  display: block;
}
</style>
