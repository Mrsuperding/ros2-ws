<script setup>
// 遥控面板：速度滑杆 + 按住即走的方向键 + 键盘 WASD 提示 + 急停。
import { computed } from 'vue'
import { settings, state } from '../ros/store.js'
import { useTeleop } from '../ros/teleop.js'

const { keys, active, startHold, endHold, stop } = useTeleop()

const L = computed(() => settings.teleop.linear)
const A = computed(() => settings.teleop.angular)
const connected = computed(() => state.status === 'connected')
const keyHint = computed(() => {
  const parts = []
  if (keys.has('fwd')) parts.push('▲')
  if (keys.has('back')) parts.push('▼')
  if (keys.has('left')) parts.push('◀')
  if (keys.has('right')) parts.push('▶')
  return parts.join(' ')
})
</script>

<template>
  <div class="panel">
    <div class="panel-head">
      <h2>遥控</h2>
      <span class="badge" :class="connected ? (active ? 'ok' : 'info') : 'warn'">{{ !connected ? '未连接' : active ? '运动中 ' + keyHint : '就绪' }}</span>
    </div>
      <div class="body">
      <div class="presets">
        <span class="dim">预设</span>
        <button class="btn sm" title="建图：慢速、小角速度，扫描匹配最稳" @click="settings.teleop.linear = 0.12; settings.teleop.angular = 0.25">建图 0.12 / 0.25</button>
        <button class="btn sm" title="导航/空旷场地：稍快" @click="settings.teleop.linear = 0.2; settings.teleop.angular = 0.5">灵活 0.20 / 0.50</button>
      </div>
      <label class="speed">线速度 <input v-model.number="settings.teleop.linear" type="range" min="0.05" max="0.5" step="0.05" /><span class="mono">{{ L.toFixed(2) }} m/s</span></label>
      <label class="speed">角速度 <input v-model.number="settings.teleop.angular" type="range" min="0.1" max="0.8" step="0.05" /><span class="mono">{{ A.toFixed(2) }} rad/s</span></label>
      <div class="pad">
        <button class="dir up" :disabled="!connected" @pointerdown.prevent="startHold(L, 0)" @pointerup.prevent="endHold()" @pointerleave="endHold()" @pointercancel="endHold()">▲</button>
        <div class="row">
          <button class="dir" :disabled="!connected" @pointerdown.prevent="startHold(0, A)" @pointerup.prevent="endHold()" @pointerleave="endHold()" @pointercancel="endHold()">◀</button>
          <button class="stop" title="急停（空格）" @click="stop()">■</button>
          <button class="dir" :disabled="!connected" @pointerdown.prevent="startHold(0, -A)" @pointerup.prevent="endHold()" @pointerleave="endHold()" @pointercancel="endHold()">▶</button>
        </div>
        <button class="dir down" :disabled="!connected" @pointerdown.prevent="startHold(-L, 0)" @pointerup.prevent="endHold()" @pointerleave="endHold()" @pointercancel="endHold()">▼</button>
      </div>
      <p v-if="settings.source === 'demo'" class="hint demo">当前为离线演示：这里驱动的是内置仿真小车。要控制真实小车，请点击右上角连接状态，切换到 ROS rosbridge。</p>
      <p class="hint">建图时建议线速度 ≤ 0.15 m/s、角速度 ≤ 0.3 rad/s，转弯先停稳再转，否则扫描匹配不稳、地图会花。键盘：W/S 前后，A/D 转向（或方向键），空格急停；按住持续下发 /cmd_vel，松开即停。</p>
    </div>
  </div>
</template>

<style scoped>
.body {
  padding: 0 12px 12px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.speed {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  color: var(--text-dim);
}
.presets {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 11px;
  flex-wrap: wrap;
}
.speed input {
  flex: 1;
}
.speed span {
  min-width: 64px;
  text-align: right;
  color: var(--text);
}
.pad {
  display: flex;
  flex-direction: column;
  gap: 6px;
  align-items: center;
}
.row {
  display: flex;
  gap: 6px;
}
.pad button {
  min-width: 58px;
  padding: 10px 0;
  background: var(--panel-3);
  color: var(--text);
  border: 1px solid var(--border-2);
  border-radius: 8px;
  font-size: 15px;
  transition: background 0.15s;
  touch-action: none;
  user-select: none;
}
.pad button:hover {
  background: #2c313a;
}
.pad button:active {
  background: var(--accent);
  color: #fff;
}
.pad .stop {
  background: #3a1d1d;
  border-color: #5a2d2d;
  color: var(--bad);
  min-width: 50px;
  padding: 10px 10px;
}
.pad .stop:hover {
  background: #4a2323;
}
.hint {
  font-size: 11px;
  color: var(--text-mute);
  line-height: 1.5;
}
.hint.demo {
  color: var(--warn);
}
</style>
