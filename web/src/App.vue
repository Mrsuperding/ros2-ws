<script setup>
import { ref, computed, watch, onMounted, onUnmounted } from 'vue'
import { settings, state, tf, tfVersion, connect, disconnect, syncDisplayTopics } from './ros/store.js'
import DisplaysPanel from './components/DisplaysPanel.vue'
import TopicBrowser from './components/TopicBrowser.vue'
import MessageInspector from './components/MessageInspector.vue'
import NavPanel from './components/NavPanel.vue'
import MetricsPanel from './components/MetricsPanel.vue'
import TeleopPanel from './components/TeleopPanel.vue'
import SimPanel from './components/SimPanel.vue'
import ConnectionDialog from './components/ConnectionDialog.vue'
import Viewport2D from './components/Viewport2D.vue'
import Viewport3D from './components/Viewport3D.vue'

const tool = ref('pan') // pan | goal | initial
const tab = ref('topics')
const connDlg = ref(null)
const inspector = ref(null)
const toast = ref('')
let toastTimer = null

const connClass = computed(() =>
  state.status === 'connected' ? 'ok' : state.status === 'connecting' || state.status === 'reconnecting' ? 'warn' : 'bad',
)
const connText = computed(() => {
  const base = { connected: '已连接', connecting: '连接中', reconnecting: '重连中', disconnected: '未连接' }[state.status] || state.status
  const src = settings.source === 'demo' ? '演示' : settings.mode === 'simulation' ? '仿真' : '实车'
  return `${src} · ${base}`
})

const fixedFrames = computed(() => {
  tfVersion.value // TF 树本身不是响应式对象，依赖版本号触发更新
  const s = new Set(['map', 'odom', ...tf.names()])
  return [...s]
})

function showToast(msg, kind = 'info') {
  toast.value = msg
  toast.kind = kind
  clearTimeout(toastTimer)
  toastTimer = setTimeout(() => (toast.value = ''), 2200)
}

function onPosePublished({ kind, ok }) {
  if (kind === 'start') return showToast(`仿真起点已设置 (${settings.sim.start.x.toFixed(2)}, ${settings.sim.start.y.toFixed(2)})`, 'ok')
  if (!ok) return showToast('未连接，无法发布', 'bad')
  showToast(kind === 'goal' ? '已发布导航目标' : '已发布初始位姿', 'ok')
}

function inspect(t) {
  tab.value = 'inspect'
  inspector.value?.pin(t)
}

function onModeChange(m) {
  settings.mode = m
  if (settings.source === 'ros' && state.status !== 'disconnected') connect()
}

function onKey(ev) {
  if (ev.code === 'Escape') tool.value = 'pan'
}

// 显示列表变化 -> 同步话题订阅
watch(
  () => settings.displays.map((d) => d.id + d.enabled + d.topic + d.kind).join('|'),
  () => syncDisplayTopics(settings.displays),
)

onMounted(() => {
  window.addEventListener('keydown', onKey)
  syncDisplayTopics(settings.displays)
  if (settings.autoConnect) connect() // 默认进入离线演示；可在连接设置中切换到 rosbridge
})
onUnmounted(() => {
  window.removeEventListener('keydown', onKey)
  disconnect()
})
</script>

<template>
  <div class="app">
    <header class="topbar">
      <div class="brand">
        <span class="logo">M</span>
        <div>
          <h1>Maturo 可视化台</h1>
          <span class="sub">Web RViz · Gazebo</span>
        </div>
      </div>

      <button class="conn" :class="connClass" title="连接设置" @click="connDlg.toggle()">
        <span class="dot" />{{ connText }}
      </button>

      <div class="seg" title="物理世界 / 仿真世界：切换 rosbridge 地址（实车 / 仿真）">
        <button :class="{ active: settings.mode === 'physical' }" @click="onModeChange('physical')">物理世界</button>
        <button :class="{ active: settings.mode === 'simulation' }" @click="onModeChange('simulation')">仿真世界</button>
      </div>

      <span class="grow" />

      <label class="frame">Fixed Frame
        <select v-model="settings.fixedFrame">
          <option v-for="f in fixedFrames" :key="f" :value="f">{{ f }}</option>
        </select>
      </label>

      <div class="seg">
        <button :class="{ active: settings.view === '2d' }" @click="settings.view = '2d'">2D 地图</button>
        <button :class="{ active: settings.view === '3d' }" @click="settings.view = '3d'">3D 世界</button>
      </div>
    </header>

    <main class="layout">
      <aside class="left">
        <DisplaysPanel :topics="state.topics" />
      </aside>

      <section class="center panel">
        <Viewport2D v-if="settings.view === '2d'" :tool="tool" :displays="settings.displays" :fixed-frame="settings.fixedFrame" @pose-published="onPosePublished" />
        <Viewport3D v-else :displays="settings.displays" :fixed-frame="settings.fixedFrame" />
      </section>

      <aside class="right panel">
        <nav class="tabs">
          <button v-for="t in [['topics', '话题'], ['nav', '导航'], ['sim', '仿真'], ['metrics', '指标'], ['teleop', '遥控'], ['inspect', '检视']]" :key="t[0]" :class="{ active: tab === t[0] }" @click="tab = t[0]">{{ t[1] }}</button>
        </nav>
        <div class="tab-body">
          <TopicBrowser v-show="tab === 'topics'" @inspect="inspect" />
          <NavPanel v-show="tab === 'nav'" v-model:tool="tool" />
          <SimPanel v-show="tab === 'sim'" v-model:tool="tool" />
          <div v-show="tab === 'metrics'" class="scroll"><MetricsPanel /></div>
          <div v-show="tab === 'teleop'" class="scroll"><TeleopPanel /></div>
          <MessageInspector v-show="tab === 'inspect'" ref="inspector" />
        </div>
      </aside>
    </main>

    <ConnectionDialog ref="connDlg" />
    <transition name="fade">
      <div v-if="toast" class="toast" :class="toast.kind">{{ toast }}</div>
    </transition>
  </div>
</template>

<style scoped>
.app {
  height: 100%;
  display: flex;
  flex-direction: column;
  background: var(--bg);
  color: var(--text);
}

.topbar {
  display: flex;
  align-items: center;
  gap: 14px;
  padding: 8px 14px;
  border-bottom: 1px solid var(--border);
  background: var(--panel);
}
.brand {
  display: flex;
  align-items: center;
  gap: 10px;
}
.logo {
  width: 32px;
  height: 32px;
  display: grid;
  place-items: center;
  background: linear-gradient(135deg, #2b6cb0, #1a365d);
  border-radius: 8px;
  font-weight: 700;
  font-size: 17px;
  color: #fff;
}
.brand h1 {
  font-size: 15px;
  font-weight: 600;
  line-height: 1.1;
}
.sub {
  font-size: 10.5px;
  color: var(--text-mute);
  letter-spacing: 0.5px;
}
.conn {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
  padding: 5px 12px;
  border-radius: 999px;
  background: var(--panel-2);
  border: 1px solid var(--border-2);
  color: var(--text);
}
.conn .dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  background: #888;
}
.conn.ok .dot {
  background: var(--ok);
  box-shadow: 0 0 6px var(--ok);
}
.conn.bad .dot {
  background: var(--bad);
}
.conn.warn .dot {
  background: var(--warn);
}
.seg {
  display: inline-flex;
  background: var(--panel-2);
  border: 1px solid var(--border-2);
  border-radius: 8px;
  padding: 3px;
  gap: 2px;
}
.seg button {
  padding: 4px 12px;
  background: transparent;
  color: var(--text-dim);
  border: none;
  border-radius: 6px;
  font-size: 12.5px;
}
.seg button.active {
  background: var(--accent);
  color: #fff;
}
.grow {
  flex: 1;
}
.frame {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
  color: var(--text-dim);
}

.layout {
  flex: 1;
  min-height: 0;
  display: grid;
  grid-template-columns: 270px minmax(0, 1fr) 360px;
  gap: 10px;
  padding: 10px;
}
.left {
  min-height: 0;
}
.center {
  min-height: 0;
  overflow: hidden;
  padding: 0;
}
.right {
  display: flex;
  flex-direction: column;
  min-height: 0;
  padding: 0;
  overflow: hidden;
}
.tabs {
  display: flex;
  border-bottom: 1px solid var(--border);
}
.tabs button {
  flex: 1;
  padding: 9px 0;
  background: transparent;
  border: none;
  border-bottom: 2px solid transparent;
  color: var(--text-dim);
  font-size: 12.5px;
}
.tabs button.active {
  color: var(--accent-2);
  border-bottom-color: var(--accent);
}
.tab-body {
  flex: 1;
  min-height: 0;
  position: relative;
}
.tab-body > * {
  position: absolute;
  inset: 0;
}
.scroll {
  overflow: auto;
}
.scroll :deep(.panel) {
  border: none;
}

.toast {
  position: fixed;
  left: 50%;
  bottom: 28px;
  transform: translateX(-50%);
  padding: 8px 16px;
  border-radius: 8px;
  background: var(--panel-3);
  border: 1px solid var(--border-2);
  font-size: 13px;
  z-index: 60;
  box-shadow: 0 8px 30px rgba(0, 0, 0, 0.4);
}
.toast.ok {
  border-color: var(--ok);
  color: var(--ok);
}
.toast.bad {
  border-color: var(--bad);
  color: var(--bad);
}
.fade-enter-active,
.fade-leave-active {
  transition: opacity 0.2s;
}
.fade-enter-from,
.fade-leave-to {
  opacity: 0;
}

@media (max-width: 1100px) {
  .layout {
    grid-template-columns: 220px minmax(0, 1fr) 300px;
  }
}
</style>
