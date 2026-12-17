<script setup>
// 连接设置：离线演示 / rosbridge，仿真 / 实车两套地址，连接状态与错误。
import { ref, computed } from 'vue'
import { settings, state, connect, disconnect } from '../ros/store.js'

const open = ref(false)
const busy = ref(false)

const statusClass = computed(() =>
  state.status === 'connected' ? 'ok' : state.status === 'connecting' || state.status === 'reconnecting' ? 'warn' : 'bad',
)
const statusText = computed(() => ({ connected: '已连接', connecting: '连接中', reconnecting: '重连中', disconnected: '未连接' })[state.status] || state.status)

async function doConnect() {
  busy.value = true
  try {
    await connect()
  } finally {
    busy.value = false
  }
}

function setSource(s) {
  settings.source = s
  if (state.status !== 'disconnected') doConnect()
}

defineExpose({ open: () => (open.value = true), toggle: () => (open.value = !open.value) })
</script>

<template>
  <div v-if="open" class="mask" @click.self="open = false">
    <div class="dialog panel">
      <div class="panel-head">
        <h2>连接设置</h2>
        <span class="badge" :class="statusClass">{{ statusText }}</span>
        <span class="grow" />
        <button class="btn sm" @click="open = false">关闭</button>
      </div>
      <div class="body">
        <div class="seg">
          <button :class="{ active: settings.source === 'demo' }" @click="setSource('demo')">离线演示</button>
          <button :class="{ active: settings.source === 'ros' }" @click="setSource('ros')">ROS rosbridge</button>
        </div>
        <p class="muted small">
          离线演示：内置 6×5 m 房间仿真，无需 ROS 即可体验全部显示与工具。
          rosbridge：在 ROS 端运行 <code class="mono">ros2 launch rosbridge_server rosbridge_websocket_launch.xml</code>，浏览器通过 WebSocket 连接。
        </p>
        <template v-if="settings.source === 'ros'">
          <div class="seg">
            <button :class="{ active: settings.mode === 'simulation' }" @click="settings.mode = 'simulation'">仿真世界</button>
            <button :class="{ active: settings.mode === 'physical' }" @click="settings.mode = 'physical'">物理世界</button>
          </div>
          <label class="row">
            <span>rosbridge 地址</span>
            <input v-model="settings.urls[settings.mode]" class="mono" placeholder="ws://host:9090" />
          </label>
          <p class="muted small">
            仿真：通常为 <code class="mono">ws://localhost:9090</code>（WSL 可用 <code class="mono">ws://&lt;wsl-ip&gt;:9090</code>）；实车：上位机地址。
            公司网络禁止直连 9090 时，先运行 <code class="mono">python tunnel.py</code> 建立 SSH 隧道，再连 <code class="mono">ws://localhost:9090</code>（密码通过环境变量 <code class="mono">ROSBRIDGE_PASSWORD</code> 提供）。
          </p>
        </template>
        <p v-if="state.statusDetail" class="small dim mono">{{ state.statusDetail }}</p>
        <p v-if="state.lastError" class="small bad">最近错误：{{ state.lastError }}</p>
        <div class="actions">
          <button class="btn" :class="{ active: state.status === 'connected' }" :disabled="busy || state.status === 'connected'" @click="doConnect()">连接</button>
          <button class="btn danger" :disabled="state.status === 'disconnected'" @click="disconnect()">断开</button>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.mask {
  position: fixed;
  inset: 0;
  background: rgba(0, 0, 0, 0.55);
  display: grid;
  place-items: center;
  z-index: 50;
}
.dialog {
  width: 520px;
  max-width: calc(100vw - 32px);
  box-shadow: 0 20px 60px rgba(0, 0, 0, 0.5);
}
.grow {
  flex: 1;
}
.body {
  padding: 0 14px 14px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.seg {
  display: inline-flex;
  background: var(--panel-3);
  border: 1px solid var(--border-2);
  border-radius: 8px;
  padding: 3px;
  gap: 2px;
  align-self: flex-start;
}
.seg button {
  padding: 6px 14px;
  background: transparent;
  color: var(--text-dim);
  border: none;
  border-radius: 6px;
}
.seg button.active {
  background: var(--accent);
  color: #fff;
}
.row {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
}
.row span {
  min-width: 90px;
  color: var(--text-dim);
}
.row input {
  flex: 1;
}
.small {
  font-size: 11.5px;
  line-height: 1.6;
}
.bad {
  color: var(--bad);
}
.actions {
  display: flex;
  gap: 8px;
}
</style>
