<script setup>
// 导航面板：设初始位姿 / 导航目标工具、取消导航、Nav2 动作状态与反馈、下发方式设置。
import { computed } from 'vue'
import { state, settings, cancelNavGoal, navStatusText } from '../ros/store.js'
import { fmtSimTime } from '../viz/geom.js'

const props = defineProps({ tool: { type: String, default: 'pan' } })
const emit = defineEmits(['update:tool'])

function toggle(t) {
  emit('update:tool', props.tool === t ? 'pan' : t)
}

const statusClass = computed(() => {
  const s = state.nav.goalStatus
  if (!state.nav.hasGoal && s !== 4 && s !== 5 && s !== 6) return 'warn'
  if (s === 4) return 'ok'
  if (s === 5 || s === 6) return 'bad'
  return 'info'
})
const statusText = computed(() => (state.nav.hasGoal || [4, 5, 6].includes(state.nav.goalStatus) ? navStatusText(state.nav.goalStatus) : '无目标'))

const connected = computed(() => state.status === 'connected')
</script>

<template>
  <div class="panel">
    <div class="panel-head">
      <h2>导航工具</h2>
      <span class="badge" :class="statusClass">{{ statusText }}</span>
    </div>
    <div class="body">
      <div class="tools">
        <button class="btn" :class="{ active: tool === 'initial' }" :disabled="!connected" title="点击地图设置 AMCL 初始位姿（/initialpose）" @click="toggle('initial')">⌖ 初始位姿</button>
        <button class="btn" :class="{ active: tool === 'goal' }" :disabled="!connected" title="点击地图设置导航目标（Nav2 Goal）" @click="toggle('goal')">➤ 导航目标</button>
        <button class="btn danger" :disabled="!connected || !state.nav.hasGoal" title="取消当前导航目标" @click="cancelNavGoal()">■ 取消</button>
      </div>
      <div class="kv">
        <div><span class="k">剩余距离</span><span class="v mono">{{ Number.isFinite(state.nav.distance) ? state.nav.distance.toFixed(2) + ' m' : '--' }}</span></div>
        <div><span class="k">预计剩余</span><span class="v mono">{{ Number.isFinite(state.nav.eta) ? fmtSimTime(state.nav.eta) : '--' }}</span></div>
        <div><span class="k">已用时间</span><span class="v mono">{{ Number.isFinite(state.nav.navTime) ? fmtSimTime(state.nav.navTime) : '--' }}</span></div>
        <div><span class="k">恢复次数</span><span class="v mono">{{ state.nav.hasGoal ? state.nav.recoveries : '--' }}</span></div>
      </div>
      <details class="adv">
        <summary>下发方式</summary>
        <label class="row">
          <span>导航目标</span>
          <select v-model="settings.goalMethod">
            <option value="topic">/goal_pose 话题</option>
            <option value="action">NavigateToPose 动作</option>
          </select>
        </label>
        <label v-if="settings.goalMethod === 'topic'" class="row">
          <span>目标话题</span>
          <input v-model="settings.navGoalTopic" class="mono" />
        </label>
        <label v-else class="row">
          <span>动作名</span>
          <input v-model="settings.navAction" class="mono" />
        </label>
        <label class="row">
          <span>初始位姿话题</span>
          <input v-model="settings.initialPoseTopic" class="mono" />
        </label>
        <p class="muted small">话题方式兼容所有 rosbridge 版本；动作方式需要 rosbridge 支持 send_action_goal，失败时自动回退到话题。</p>
      </details>
    </div>
  </div>
</template>

<style scoped>
.body {
  padding: 0 12px 12px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.tools {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
}
.tools .btn:last-child {
  grid-column: 1 / -1;
}
.kv {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
}
.kv > div {
  background: var(--panel-2);
  border: 1px solid #262a32;
  border-radius: 6px;
  padding: 6px 8px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.k {
  font-size: 11px;
  color: var(--text-mute);
}
.v {
  font-size: 15px;
  font-weight: 600;
}
.adv summary {
  cursor: pointer;
  color: var(--text-dim);
  font-size: 12px;
}
.row {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  margin: 6px 0;
}
.row span {
  min-width: 72px;
  color: var(--text-dim);
}
.row input,
.row select {
  flex: 1;
  min-width: 0;
  font-size: 12px;
}
.small {
  font-size: 11px;
  line-height: 1.5;
}
</style>
