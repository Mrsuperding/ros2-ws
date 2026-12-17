<script setup>
// Gazebo 风格 3D 视口：天空、光照阴影、地面网格、URDF 机器人、激光/路径/代价地图/粒子/TF/Marker，相机预设。
import { ref, watch, onMounted, onBeforeUnmount } from 'vue'
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import { createDisplay3D, KINDS_3D, frameTransform } from '../viz/three/displays3d.js'
import { buildRobot } from '../viz/three/robot3d.js'
import { parseUrdf } from '../viz/urdf.js'
import { msgs, state, tfVersion, robotDescription, currentMap } from '../ros/store.js'
import { effectiveFixed, poseOf } from '../viz/render2d.js'
import { hexToRgb } from '../viz/colormap.js'
import { showIn3D, OVERLAY_KINDS } from '../viz/registry.js'

const props = defineProps({
  displays: { type: Array, default: () => [] },
  fixedFrame: { type: String, default: 'map' },
})
const emit = defineEmits(['status'])

const wrap = ref(null)
const cameraMode = ref('orbit') // orbit | top
const follow = ref(false)
const overlays = ref(false) // RViz 叠加层（激光点 / 粒子 / 代价地图 / TF / 点云）是否进入 3D 世界

let renderer = null
let scene = null
let camera = null
let controls = null
let raf = 0
let disposed = false
let sun = null
const objects = new Map() // displayId -> {kind, obj, lastMsg}
let robot = null
let footprint = null
let gridHelper = null
let ground = null
let W = 1
let H = 1
let lastTf = -1
let wheelL = 0
let wheelR = 0
let lastT = 0
let userMovedCamera = false
let framedMap = null

function makeSky() {
  const cv = document.createElement('canvas')
  cv.width = 4
  cv.height = 256
  const g = cv.getContext('2d')
  const grad = g.createLinearGradient(0, 0, 0, 256)
  grad.addColorStop(0, '#4f8fd6')
  grad.addColorStop(0.55, '#9cc4ea')
  grad.addColorStop(0.62, '#d6e4ef')
  grad.addColorStop(1, '#e9eef2')
  g.fillStyle = grad
  g.fillRect(0, 0, 4, 256)
  const tex = new THREE.CanvasTexture(cv)
  tex.colorSpace = THREE.SRGBColorSpace
  return tex
}

function initScene() {
  renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false })
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1))
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFShadowMap
  renderer.outputColorSpace = THREE.SRGBColorSpace
  wrap.value.appendChild(renderer.domElement)

  scene = new THREE.Scene()
  scene.background = makeSky()
  // 轻微雾效：远处地面融入地平线颜色
  scene.fog = new THREE.Fog(0xd6e4ef, 30, 90)

  // 近裁剪面取 0.3 m：过小会严重降低远处深度精度，导致贴地叠加层（地图 / 代价地图 / 路径）与地面 z-fighting
  camera = new THREE.PerspectiveCamera(50, 1, 0.3, 300)
  camera.position.set(9, 5, 11)

  controls = new OrbitControls(camera, renderer.domElement)
  controls.enableDamping = true
  controls.dampingFactor = 0.1
  controls.maxPolarAngle = Math.PI / 2 - 0.05
  controls.screenSpacePanning = false
  controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN }
  controls.addEventListener('start', () => (userMovedCamera = true))

  scene.add(new THREE.HemisphereLight(0xdfefff, 0x8c8c80, 0.9))
  sun = new THREE.DirectionalLight(0xffffff, 2.0)
  sun.position.set(8, 16, 6)
  sun.castShadow = true
  sun.shadow.mapSize.set(2048, 2048)
  sun.shadow.camera.near = 1
  sun.shadow.camera.far = 60
  sun.shadow.camera.left = -16
  sun.shadow.camera.right = 16
  sun.shadow.camera.top = 16
  sun.shadow.camera.bottom = -16
  sun.shadow.bias = -0.0004
  sun.shadow.normalBias = 0.03
  scene.add(sun)
  scene.add(sun.target)

  ground = new THREE.Mesh(
    new THREE.PlaneGeometry(60, 60),
    new THREE.MeshStandardMaterial({ color: 0x9ea19c, roughness: 0.95, metalness: 0 }),
  )
  ground.rotation.x = -Math.PI / 2
  ground.receiveShadow = true
  scene.add(ground)

  applyCameraMode()
  buildRobotIfPossible()
  syncObjects()
  resize()
}

function resize() {
  const el = wrap.value
  if (!el || !renderer) return
  W = el.clientWidth
  H = el.clientHeight
  renderer.setSize(W, H, false)
  camera.aspect = W / H
  camera.updateProjectionMatrix()
}

// ---------- 相机模式 ----------

function applyCameraMode() {
  if (cameraMode.value === 'top') {
    camera.up.set(0, 0, -1) // 屏幕上方 = ROS +y（北）
    controls.minPolarAngle = 0.0001
    controls.maxPolarAngle = 0.0001
    controls.enableRotate = false
    if (camera.position.y < 5) camera.position.set(controls.target.x, 14, controls.target.z + 0.001)
  } else {
    camera.up.set(0, 1, 0)
    controls.minPolarAngle = 0
    controls.maxPolarAngle = Math.PI / 2 - 0.05
    controls.enableRotate = true
  }
  controls.update()
}

function setCameraMode(m) {
  cameraMode.value = m
  applyCameraMode()
}

function robotWorldPose() {
  const fixed = effectiveFixed(props.fixedFrame)
  let frame = robot?.rootName || 'base_footprint'
  if (!poseOf(frame, fixed)) frame = 'base_link'
  return frameTransform(frame, fixed)
}

// ---------- 机器人 ----------

function buildRobotIfPossible() {
  const text = robotDescription.value
  if (!text) return
  let model
  try {
    model = parseUrdf(text)
  } catch (e) {
    console.warn('[urdf]', e)
    return
  }
  if (robot) {
    scene.remove(robot.group)
    robot.dispose()
  }
  robot = buildRobot(model)
  scene.add(robot.group)
  // 足迹圈
  footprint = new THREE.Mesh(new THREE.RingGeometry(0.17, 0.18, 48), new THREE.MeshBasicMaterial({ color: 0x38bdf8, side: THREE.DoubleSide, transparent: true, opacity: 0.9 }))
  footprint.rotation.x = -Math.PI / 2
  footprint.position.y = 0.005
  scene.add(footprint)
}

function updateRobot(dt) {
  if (!robot) {
    buildRobotIfPossible()
    if (!robot) return
  }
  const tr = robotWorldPose()
  if (tr) {
    // 说明：实车 TF 没有 base_footprint，其 base_link（来自 /odom）位于地面高度（雷达外参 laser_z 相对它量取），
    // 因此把模型根（base_footprint，轮子离地 2 cm）直接挂到该位姿上，轮子正好贴地。
    robot.group.position.copy(tr.pos)
    robot.group.quaternion.copy(tr.quat)
    robot.group.visible = true
    if (footprint) {
      footprint.position.set(tr.pos.x, 0.005, tr.pos.z)
      footprint.visible = true
    }
  } else robot.group.visible = false

  // 关节：优先 /joint_states，否则按里程计速度积分轮子转角
  const js = msgs['/joint_states']
  let usedJs = false
  if (js?.name && js.position) {
    for (let i = 0; i < js.name.length; i++) if (robot.setJoint(js.name[i], js.position[i] || 0)) usedJs = true
  }
  if (!usedJs) {
    const v = state.odom.v
    const w = state.odom.w
    wheelL += ((v - w * 0.14) / 0.05) * dt
    wheelR += ((v + w * 0.14) / 0.05) * dt
    // 轮轴为 ROS +y：前进时轮顶向前，按右手定则为正转角
    robot.setJoint('wheel_left_joint', wheelL)
    robot.setJoint('wheel_right_joint', wheelR)
  }
}

// ---------- 显示对象同步 ----------

function syncObjects() {
  const want = new Set()
  for (const d of props.displays) {
    if (!KINDS_3D.has(d.kind)) continue
    want.add(d.id)
    let entry = objects.get(d.id)
    if (!entry || entry.kind !== d.kind) {
      if (entry) {
        scene.remove(entry.obj.group)
        entry.obj.dispose()
      }
      const obj = createDisplay3D(d.kind)
      if (!obj) continue
      scene.add(obj.group)
      entry = { kind: d.kind, obj, lastMsg: null, visible: false }
      objects.set(d.id, entry)
    }
    const vis = !!d.enabled && showIn3D(d) && (d.kind === 'tf' || !!(d.kind === 'map' ? currentMap() : msgs[d.topic]))
    if (entry.visible !== vis) {
      entry.obj.setVisible(vis)
      entry.visible = vis
    }
  }
  for (const [id, entry] of objects) {
    if (!want.has(id)) {
      scene.remove(entry.obj.group)
      entry.obj.dispose()
      objects.delete(id)
    }
  }
  // 地面网格
  const grid = props.displays.find((d) => d.kind === 'grid' && d.enabled)
  if (gridHelper) {
    scene.remove(gridHelper)
    gridHelper.geometry.dispose()
    gridHelper.material.dispose()
    gridHelper = null
  }
  if (grid) {
    const size = 40
    const divisions = Math.max(1, Math.round(size / (grid.props.cellSize || 1)))
    const c = hexToRgb(grid.props.color || '#6b7280')
    const col = new THREE.Color(c.r, c.g, c.b)
    gridHelper = new THREE.GridHelper(size, divisions, col, col)
    // 先于地面绘制并写入深度：地面以 <= 深度测试，远处的网格线最多被地面盖住，而不会闪烁
    gridHelper.position.y = 0.004
    gridHelper.material.transparent = false
    gridHelper.material.depthWrite = true
    gridHelper.renderOrder = -1
    scene.add(gridHelper)
  }
  const rd = props.displays.find((d) => d.kind === 'robot')
  if (footprint) {
    const r = rd?.props?.footprintRadius || 0.18
    footprint.scale.setScalar(r / 0.18)
    footprint.visible = !!(rd?.enabled && rd.props.showFootprint !== false)
  }
}

function updateObjects() {
  const fixed = effectiveFixed(props.fixedFrame)
  const tfChanged = tfVersion.value !== lastTf
  lastTf = tfVersion.value
  // 首次收到地图且用户尚未移动相机时，把视角对准地图中心
  const mapMsg = currentMap()
  if (mapMsg && framedMap !== mapMsg && !userMovedCamera) {
    const info = mapMsg.info
    const tr = frameTransform(mapMsg.header?.frame_id || fixed, fixed)
    if (tr) {
      framedMap = mapMsg // TF 可用后才标记完成，否则下一帧重试
      const cx = info.origin.position.x + (info.width * info.resolution) / 2
      const cy = info.origin.position.y + (info.height * info.resolution) / 2
      const size = Math.max(info.width, info.height) * info.resolution
      const p = new THREE.Vector3(cx, 0, -cy).applyQuaternion(tr.quat).add(tr.pos)
      const dist = size * 1.25 + 3
      controls.target.copy(p)
      camera.position.set(p.x + dist * 0.62, dist * 0.42, p.z + dist * 0.75)
      controls.update()
      // 阴影相机贴合地图范围：范围越小，阴影贴图分辨率越高，墙体边缘越干净
      const half = Math.min(20, Math.max(6, size * 0.65))
      const sc = sun.shadow.camera
      sc.left = -half
      sc.right = half
      sc.top = half
      sc.bottom = -half
      sc.near = 1
      sc.far = half * 4 + 20
      sc.updateProjectionMatrix()
      sun.target.position.set(p.x, 0, p.z)
      sun.position.set(p.x + half * 0.6, half * 1.6, p.z + half * 0.5)
    }
  }
  for (const d of props.displays) {
    if (!d.enabled || !showIn3D(d)) continue
    const entry = objects.get(d.id)
    if (!entry) continue
    if (d.kind === 'tf') {
      if (tfChanged) entry.obj.update(d.props, fixed)
      continue
    }
    const msg = d.kind === 'map' ? currentMap() : msgs[d.topic]
    if (!msg) continue
    if (entry.lastMsg !== msg) {
      entry.lastMsg = msg
      try {
        entry.obj.update(msg, d.props, fixed)
      } catch (e) {
        console.warn('[3d]', d.name, e)
      }
      if (entry.obj.setFrame) entry.obj.setFrame(fixed)
    } else if (tfChanged && entry.obj.setFrame) entry.obj.setFrame(fixed)
  }
}

// ---------- 渲染循环 ----------

function animate() {
  if (disposed) return
  raf = requestAnimationFrame(animate)
  const t = performance.now() / 1000
  const dt = Math.min(0.1, t - lastT)
  lastT = t
  if (follow.value) {
    const tr = robotWorldPose()
    if (tr) {
      const dx = tr.pos.x - controls.target.x
      const dz = tr.pos.z - controls.target.z
      const k = 0.12
      controls.target.x += dx * k
      controls.target.z += dz * k
      camera.position.x += dx * k
      camera.position.z += dz * k
    }
  }
  updateRobot(dt)
  updateObjects()
  controls.update()
  renderer.render(scene, camera)
}

let ro = null
onMounted(() => {
  initScene()
  ro = new ResizeObserver(() => resize())
  ro.observe(wrap.value)
  lastT = performance.now() / 1000
  animate()
  // ?debug=1 时暴露渲染统计（供自检报告读取）
  if (new URLSearchParams(location.search).get('debug') === '1') {
    window.__viz3dInfo = () => ({
      calls: renderer.info.render.calls,
      triangles: renderer.info.render.triangles,
      objects: objects.size,
      robot: !!robot,
      robotJoints: robot ? robot.joints.size : 0,
      camera: camera.position.toArray().map((v) => +v.toFixed(2)),
      target: controls.target.toArray().map((v) => +v.toFixed(2)),
      // 机器人模型世界包围盒 [minX,minY,minZ,maxX,maxY,maxZ]：用于验证 URDF 几何的坐标换算
      robotBox: robot ? new THREE.Box3().setFromObject(robot.group).min.toArray().concat(new THREE.Box3().setFromObject(robot.group).max.toArray()).map((v) => +v.toFixed(3)) : null,
    })
  }
})

onBeforeUnmount(() => {
  disposed = true
  cancelAnimationFrame(raf)
  ro?.disconnect()
  for (const entry of objects.values()) entry.obj.dispose()
  objects.clear()
  robot?.dispose()
  controls?.dispose()
  ground?.geometry.dispose()
  ground?.material.dispose()
  scene?.background?.dispose()
  renderer?.dispose()
  renderer?.domElement?.remove()
})

watch(
  () => props.displays.map((d) => d.id + d.enabled + d.show3d + d.topic + d.kind + JSON.stringify(d.props)).join('|'),
  () => {
    if (scene) syncObjects()
  },
)
watch(robotDescription, () => scene && buildRobotIfPossible())
watch(follow, (f) => emit('status', { follow: f }))

/** 一键开关 RViz 叠加层（激光点 / 粒子 / 代价地图 / TF / 点云 / 位姿）在 3D 世界中的显示 */
function toggleOverlays() {
  overlays.value = !overlays.value
  for (const d of props.displays) if (OVERLAY_KINDS.has(d.kind)) d.show3d = overlays.value
}

defineExpose({ resetView: () => setCameraMode(cameraMode.value) })
</script>

<template>
  <div ref="wrap" class="vp3d">
    <div class="vp-tools col">
      <button class="btn sm" :class="{ active: cameraMode === 'orbit' }" title="自由视角：左键旋转 / 右键平移 / 滚轮缩放" @click="setCameraMode('orbit')">自由</button>
      <button class="btn sm" :class="{ active: cameraMode === 'top' }" title="俯视（Gazebo 顶视图）" @click="setCameraMode('top')">俯视</button>
      <button class="btn sm" :class="{ active: follow }" title="相机跟随机器人" @click="follow = !follow">跟随</button>
      <button class="btn sm" :class="{ active: overlays }" title="在 3D 世界中显示 RViz 叠加层：激光点、粒子云、代价地图、TF、点云（默认关闭，保持 Gazebo 风格）" @click="toggleOverlays">RViz 叠加层</button>
    </div>
    <div class="hint">左键旋转 · 右键平移 · 滚轮缩放</div>
  </div>
</template>

<style scoped>
.vp3d {
  position: relative;
  width: 100%;
  height: 100%;
  overflow: hidden;
  background: #9cc4ea;
}
.vp3d :deep(canvas) {
  display: block;
}
.vp-tools {
  position: absolute;
  right: 10px;
  top: 10px;
  display: flex;
  gap: 4px;
}
.vp-tools.col {
  flex-direction: column;
}
.hint {
  position: absolute;
  left: 10px;
  bottom: 8px;
  font-size: 11px;
  color: rgba(20, 30, 40, 0.75);
  background: rgba(255, 255, 255, 0.55);
  padding: 2px 8px;
  border-radius: 4px;
  pointer-events: none;
}
</style>
