<script setup>
// 仿真世界面板：配置 rosbridge 链接、用当前地图建模（生成 Gazebo 世界）、设置起点并启动 / 停止仿真。
import { ref, computed, onMounted, onBeforeUnmount, watch } from 'vue'
import {
  settings,
  state,
  simState,
  connect,
  disconnect,
  simBuildWorld,
  simStart,
  simStop,
  simStatus,
  currentMap,
  mapState,
} from '../ros/store.js'

const props = defineProps({ tool: { type: String, default: 'pan' } })
const emit = defineEmits(['update:tool'])

const sourceType = ref('current') // current | file | topic
const pgmPath = ref('')
const topicName = ref('/map')

const connected = computed(() => state.status === 'connected')
const isRos = computed(() => settings.source === 'ros')
const running = computed(() => !!simState.status?.running)
const hasMap = computed(() => !!currentMap())

const start = computed({
  get: () => settings.sim.start,
  set: (v) => (settings.sim.start = v),
})

let timer = null
async function refresh() {
  await simStatus()
}
onMounted(() => {
  timer = setInterval(refresh, 3000)
  refresh()
})
onBeforeUnmount(() => clearInterval(timer))
watch(
  () => state.status,
  () => refresh(),
)

async function connectSim() {
  settings.mode = 'simulation'
  settings.source = 'ros'
  disconnect()
  await connect()
}

function toggleStartTool() {
  emit('update:tool', props.tool === 'start' ? 'pan' : 'start')
}

async function build() {
  const src =
    sourceType.value === 'current' ? { type: 'current' } : sourceType.value === 'file' ? { type: 'file', pgm: pgmPath.value.trim() } : { type: 'topic', topic: topicName.value.trim() }
  await simBuildWorld(src)
}

const fmtTime = (s) => (s ? `${Math.floor(s / 60)} 分 ${Math.floor(s % 60)} 秒` : '--')

/** 启动失败时 ROS 侧日志的末尾：优先本次失败的返回，其次状态查询里上次退出的日志 */
const logTail = computed(() => {
  if (simState.lastLog) return simState.lastLog
  const st = simState.status
  if (st && !st.running && st.exit_code != null && st.log_tail) return `上次仿真进程已退出（退出码 ${st.exit_code}）：\n${st.log_tail}`
  return ''
})
</script>

<template>
  <div class="panel sim">
    <div class="panel-head">
      <h2>仿真世界</h2>
      <span class="badge" :class="running ? 'ok' : simState.error ? 'bad' : 'info'">{{ running ? '仿真运行中' : '未运行' }}</span>
    </div>
    <div class="body">
      <p class="hint">前提：ROS 主机上运行 <code class="mono">ros2 run maturo_map sim_manager</code>，并通过 rosbridge 连接。文件路径均为 ROS 主机上的路径。</p>

      <!-- 1. 链接 -->
      <section class="sec">
        <h3>1 · 仿真世界链接</h3>
        <label class="row"><span>仿真 rosbridge</span><input v-model="settings.urls.simulation" class="mono" placeholder="ws://localhost:9090" /></label>
        <label class="row"><span>实车 rosbridge</span><input v-model="settings.urls.physical" class="mono" placeholder="ws://192.168.1.8:9090" /></label>
        <div class="row">
          <span />
          <button class="btn" :disabled="state.status === 'connecting'" @click="connectSim">连接仿真世界</button>
          <span class="dim small">{{ isRos ? (settings.mode === 'simulation' ? '当前：仿真世界' : '当前：物理世界') : '当前：离线演示' }} · {{ state.status }}</span>
        </div>
      </section>

      <!-- 2. 建模 -->
      <section class="sec">
        <h3>2 · 仿真世界建模（地图 → Gazebo 世界）</h3>
        <div class="radios">
          <label><input v-model="sourceType" type="radio" value="current" /> 当前显示的地图<template v-if="mapState.source === 'local'">（实时构建）</template></label>
          <label><input v-model="sourceType" type="radio" value="file" /> ROS 主机上的地图文件</label>
          <label><input v-model="sourceType" type="radio" value="topic" /> 从话题读取</label>
        </div>
        <label v-if="sourceType === 'file'" class="row"><span>pgm 路径</span><input v-model="pgmPath" class="mono" placeholder="~/maps/room.pgm" /></label>
        <label v-if="sourceType === 'topic'" class="row"><span>话题</span><input v-model="topicName" class="mono" placeholder="/map" /></label>
        <div v-if="sourceType === 'current' && !hasMap" class="warn">当前没有地图：请先连接 ROS 并收到 /map，或用"从头建图"扫出一张。</div>
        <div class="grid2">
          <label>墙高 (m)<input v-model.number="settings.sim.wallHeight" type="number" min="0.1" max="3" step="0.1" /></label>
          <label>最小墙段 (m)<input v-model.number="settings.sim.minWall" type="number" min="0.05" max="1" step="0.05" /></label>
          <label>输出名<input v-model="settings.sim.name" class="mono" /></label>
        </div>
        <div class="row">
          <span />
          <button class="btn" :class="{ active: false }" :disabled="!connected || simState.busy || (sourceType === 'current' && !hasMap)" @click="build">生成仿真世界</button>
        </div>
        <div v-if="simState.lastBuild" class="result">
          已生成 <b>{{ simState.lastBuild.walls }}</b> 段墙 · 范围 x [{{ simState.lastBuild.bounds[0].toFixed(1) }}, {{ simState.lastBuild.bounds[1].toFixed(1) }}] y [{{ simState.lastBuild.bounds[2].toFixed(1) }}, {{ simState.lastBuild.bounds[3].toFixed(1) }}] m
          <div class="mono small path">{{ simState.lastBuild.world }}</div>
          <div class="mono small path">{{ simState.lastBuild.map_yaml }}</div>
        </div>
      </section>

      <!-- 3. 启动 -->
      <section class="sec">
        <h3>3 · 起点与启动</h3>
        <div class="grid3">
          <label>x (m)<input v-model.number="start.x" type="number" step="0.1" /></label>
          <label>y (m)<input v-model.number="start.y" type="number" step="0.1" /></label>
          <label>朝向 (°)<input :value="((start.yaw * 180) / Math.PI).toFixed(0)" type="number" step="15" @input="start = { ...start, yaw: ($event.target.value * Math.PI) / 180 }" /></label>
        </div>
        <div class="row">
          <button class="btn sm" :class="{ active: tool === 'start' }" title="在 2D 地图上点击设置仿真起点，拖拽指定朝向" @click="toggleStartTool">⌖ 在地图上点选起点</button>
          <span class="dim small">起点须在地图的自由区域内</span>
        </div>
        <label class="row"><span>Nav2 参数文件</span><input v-model="settings.sim.paramsFile" class="mono" placeholder="~/maps/nav2_params.yaml" /></label>
        <label class="row check"><span /><input v-model="settings.sim.gui" type="checkbox" /> 同时打开 gzclient 图形界面（仅在 ROS 主机有显示器时）</label>
        <div class="row">
          <span />
          <button class="btn" :disabled="!connected || simState.busy || running" @click="simStart()">启动仿真</button>
          <button class="btn danger" :disabled="!connected || simState.busy || !running" @click="simStop()">停止仿真</button>
        </div>
        <div v-if="simState.status?.running" class="result">
          <div>pid {{ simState.status.pid }} · 已运行 {{ fmtTime(simState.status.elapsed_s) }} · 起点 ({{ simState.status.x }}, {{ simState.status.y }})</div>
          <div class="mono small path">日志：{{ simState.status.log }}</div>
        </div>
      </section>

      <div v-if="simState.error" class="warn">⚠ {{ simState.error }}</div>
      <pre v-if="logTail" class="logtail">{{ logTail }}</pre>
      <div v-if="state.lastError" class="small warn">rosbridge：{{ state.lastError }}</div>
      <details v-if="simState.log.length" class="adv">
        <summary>调用记录</summary>
        <div v-for="(l, i) in simState.log" :key="i" class="small" :class="l.ok ? 'dim' : 'bad'">{{ l.t }} {{ l.text }}</div>
      </details>
    </div>
  </div>
</template>

<style scoped>
.sim {
  display: flex;
  flex-direction: column;
  height: 100%;
  min-height: 0;
}
.body {
  padding: 0 12px 12px;
  overflow: auto;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.hint {
  font-size: 11px;
  color: var(--text-mute);
  line-height: 1.5;
}
.sec {
  border: 1px solid #1f2229;
  border-radius: 6px;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.sec h3 {
  font-size: 12px;
  font-weight: 600;
  color: var(--accent-2);
  margin: 0;
}
.row {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
}
.row > span:first-child {
  min-width: 92px;
  color: var(--text-dim);
}
.row input[type='text'],
.row input:not([type]) {
  flex: 1;
  min-width: 0;
  font-size: 12px;
}
.radios {
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 12px;
}
.radios label {
  display: flex;
  align-items: center;
  gap: 6px;
}
.grid2 {
  display: grid;
  grid-template-columns: 1fr 1fr 1.4fr;
  gap: 6px;
  font-size: 11px;
  color: var(--text-dim);
}
.grid3 {
  display: grid;
  grid-template-columns: 1fr 1fr 1fr;
  gap: 6px;
  font-size: 11px;
  color: var(--text-dim);
}
.grid2 label,
.grid3 label {
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.grid2 input,
.grid3 input {
  width: 100%;
  font-size: 12px;
}
.check {
  font-size: 11.5px;
  color: var(--text-dim);
}
.result {
  background: var(--panel-2);
  border: 1px solid #262a32;
  border-radius: 6px;
  padding: 6px 8px;
  font-size: 12px;
}
.path {
  color: var(--text-mute);
  word-break: break-all;
}
.warn {
  font-size: 12px;
  color: var(--warn);
  background: #3a331b33;
  border: 1px solid #5a4a1a;
  border-radius: 6px;
  padding: 6px 8px;
}
.logtail {
  margin: 0;
  max-height: 180px;
  overflow: auto;
  font-size: 11px;
  line-height: 1.45;
  white-space: pre-wrap;
  word-break: break-all;
  color: #e8b4b4;
  background: #0b0d11;
  border: 1px solid #5a2d2d;
  border-radius: 6px;
  padding: 8px;
}
.bad {
  color: var(--bad);
}
.small {
  font-size: 11px;
}
.adv summary {
  cursor: pointer;
  color: var(--text-dim);
  font-size: 12px;
}
</style>
