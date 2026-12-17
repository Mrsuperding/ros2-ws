<script setup>
// 消息检视器：钉住若干话题，以截断后的 JSON 展示最新消息（大数组只显示前 40 项）。
import { ref, onBeforeUnmount, watch } from 'vue'
import { state, msgs, meta, ensureTopic, releaseTopic } from '../ros/store.js'

const pinned = ref([]) // [{topic, type}]
const current = ref('')
const manual = ref('')
const text = ref('')
let timer = null

function pin(topic) {
  if (!pinned.value.some((p) => p.topic === topic)) {
    const type = state.topics.find((t) => t.name === topic)?.type || meta[topic]?.type || ''
    pinned.value.push({ topic, type })
    ensureTopic(topic, { type })
  }
  current.value = topic
  render()
}

function unpin(topic) {
  const i = pinned.value.findIndex((p) => p.topic === topic)
  if (i >= 0) {
    releaseTopic(topic)
    pinned.value.splice(i, 1)
  }
  if (current.value === topic) current.value = pinned.value[0]?.topic || ''
  render()
}

function pinManual() {
  const t = manual.value.trim()
  if (t) pin(t)
  manual.value = ''
}

function render() {
  const t = current.value
  const m = t ? msgs[t] : null
  if (!m) {
    text.value = t ? `等待 ${t} 上的消息…` : '从"话题"面板点击"检视"，或在上方输入话题名。'
    return
  }
  try {
    text.value = JSON.stringify(m, replacer, 2)
  } catch (e) {
    text.value = '无法序列化：' + e.message
  }
}

function replacer(key, value) {
  if (Array.isArray(value) && value.length > 40) {
    const head = value.slice(0, 40)
    head.push(`… (+${value.length - 40} 项)`)
    return head
  }
  return value
}

// 消息频率很高，节流刷新
watch(
  () => state.msgVersion,
  () => {
    if (timer) return
    timer = setTimeout(() => {
      timer = null
      if (current.value) render()
    }, 250)
  },
)

async function copy() {
  try {
    await navigator.clipboard.writeText(text.value)
  } catch {
    /* clipboard unavailable */
  }
}

onBeforeUnmount(() => {
  if (timer) clearTimeout(timer)
  for (const p of pinned.value) releaseTopic(p.topic)
})

defineExpose({ pin })
</script>

<template>
  <div class="panel inspector">
    <div class="panel-head">
      <h2>消息检视器</h2>
      <input v-model="manual" class="manual mono" placeholder="/topic" @keydown.enter.prevent="pinManual" />
      <button class="btn sm" @click="pinManual">检视</button>
    </div>
    <div v-if="pinned.length" class="chips">
      <span v-for="p in pinned" :key="p.topic" class="chip" :class="{ active: p.topic === current }" :title="p.type" @click="current = p.topic; render()">
        <span class="mono">{{ p.topic }}</span><span class="x" @click.stop="unpin(p.topic)">×</span>
      </span>
    </div>
    <div class="body">
      <div class="bar">
        <span class="dim mono">{{ current }} <template v-if="meta[current]?.hz"> · {{ meta[current].hz.toFixed(1) }} Hz</template></span>
        <span class="grow" />
        <button v-if="current" class="btn sm" @click="copy">复制</button>
      </div>
      <pre class="json mono">{{ text }}</pre>
    </div>
  </div>
</template>

<style scoped>
.inspector {
  display: flex;
  flex-direction: column;
  height: 100%;
  min-height: 0;
}
.manual {
  flex: 1;
  min-width: 0;
  font-size: 12px;
}
.chips {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
  padding: 0 10px 6px;
}
.chip {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 11px;
  padding: 2px 6px;
  border-radius: 999px;
  background: var(--panel-3);
  border: 1px solid var(--border-2);
  cursor: pointer;
}
.chip.active {
  border-color: var(--accent);
  color: var(--accent-2);
}
.chip .x {
  color: var(--text-mute);
  padding: 0 2px;
}
.chip .x:hover {
  color: var(--bad);
}
.body {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
  padding: 0 8px 8px;
}
.bar {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 11px;
  margin-bottom: 4px;
}
.grow {
  flex: 1;
}
.json {
  flex: 1;
  min-height: 0;
  overflow: auto;
  margin: 0;
  font-size: 11px;
  line-height: 1.45;
  color: #c9d1d9;
  background: #0b0d11;
  border: 1px solid #1f2229;
  border-radius: 6px;
  padding: 8px;
  white-space: pre;
}
</style>
