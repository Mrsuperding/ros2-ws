<script setup>
// 话题浏览器：列出 ROS 图中的全部话题（rosapi），按类型推断可直接"显示"，或加入检视器查看原始内容。
import { ref, computed } from 'vue'
import { state, settings, refreshTopics, meta } from '../ros/store.js'
import { suggestKind, createDisplay, KINDS } from '../viz/registry.js'

const emit = defineEmits(['inspect'])
const filter = ref('')

const list = computed(() => {
  const f = filter.value.trim().toLowerCase()
  let arr = state.topics
  if (!state.topicsKnown) arr = Object.keys(meta).map((t) => ({ name: t, type: meta[t].type || '' }))
  return arr.filter((t) => !f || t.name.toLowerCase().includes(f) || (t.type || '').toLowerCase().includes(f))
})

const canShow = (t) => !!suggestKind(t.name, t.type)

function addDisplay(t) {
  const kind = suggestKind(t.name, t.type)
  const d = createDisplay(kind, t.name, { name: `${KINDS[kind].label} · ${t.name}` })
  if (d) settings.displays.push(d)
}

const hz = (t) => (meta[t]?.hz > 0 ? meta[t].hz.toFixed(1) : null)
</script>

<template>
  <div class="panel topics">
    <div class="panel-head">
      <h2>话题</h2>
      <input v-model="filter" class="filter" placeholder="筛选名称 / 类型…" />
      <button class="btn sm" title="重新从 ROS 图拉取话题列表" @click="refreshTopics()">刷新</button>
    </div>
    <div v-if="state.topicsError" class="empty">
      无法获取话题列表（{{ state.topicsError }}）。请确认 rosbridge 附带 rosapi；下面仅显示已订阅的话题。
    </div>
    <div v-else-if="!state.topicsKnown && state.status !== 'connected'" class="empty">连接后自动拉取话题列表。</div>
    <div class="list">
      <div v-for="t in list" :key="t.name" class="row">
        <div class="names">
          <span class="name mono">{{ t.name }}</span>
          <span class="type mono">{{ t.type.replace('/msg/', '/') }}</span>
        </div>
        <span class="hz mono">{{ hz(t.name) ? hz(t.name) + ' Hz' : '' }}</span>
        <button v-if="canShow(t)" class="btn sm" title="按消息类型添加到 Displays">显示</button>
        <button class="btn sm" title="在检视器中查看原始消息" @click="emit('inspect', t.name)">检视</button>
      </div>
      <div v-if="!list.length" class="empty">没有匹配的话题。</div>
    </div>
  </div>
</template>

<style scoped>
.topics {
  display: flex;
  flex-direction: column;
  height: 100%;
  min-height: 0;
}
.filter {
  flex: 1;
  min-width: 0;
  font-size: 12px;
}
.list {
  flex: 1;
  overflow: auto;
  padding: 0 6px 8px;
}
.row {
  display: flex;
  align-items: center;
  gap: 6px;
  padding: 4px 4px;
  border-bottom: 1px solid #1f2229;
}
.names {
  flex: 1;
  min-width: 0;
  display: flex;
  flex-direction: column;
}
.name {
  font-size: 12px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.type {
  font-size: 10.5px;
  color: var(--text-mute);
}
.hz {
  color: var(--ok);
  font-size: 10.5px;
  min-width: 42px;
  text-align: right;
}
</style>
