<script setup>
// RViz 式 Displays 面板：每个显示可开关、改话题、编辑属性；可添加 / 删除 / 排序。
import { ref, computed } from 'vue'
import { settings, resetDisplays, meta } from '../ros/store.js'
import { KINDS, KIND_LIST, createDisplay, KINDS_3D_SET, OVERLAY_KINDS } from '../viz/registry.js'

const props = defineProps({ topics: { type: Array, default: () => [] } })
const expanded = ref(null)
const addKind = ref('')

const displays = computed(() => settings.displays)
const hz = (t) => (t && meta[t]?.hz > 0 ? meta[t].hz.toFixed(1) + ' Hz' : '')

function addDisplay() {
  if (!addKind.value) return
  const d = createDisplay(addKind.value, '')
  if (d) {
    settings.displays.push(d)
    expanded.value = d.id
  }
  addKind.value = ''
}

function removeDisplay(d) {
  const i = settings.displays.indexOf(d)
  if (i >= 0) settings.displays.splice(i, 1)
}

function move(d, dir) {
  const arr = settings.displays
  const i = arr.indexOf(d)
  const j = i + dir
  if (i < 0 || j < 0 || j >= arr.length) return
  arr.splice(i, 1)
  arr.splice(j, 0, d)
}

function topicOptions(d) {
  const t = KINDS[d.kind]?.type
  return props.topics.filter((x) => !t || x.type === t).map((x) => x.name)
}

function optionLabel(s, v) {
  const i = s.options.indexOf(v)
  return s.labels?.[i] ?? v
}

function schemeLabel(v) {
  return { rviz: 'RViz 经典', dark: '深色', costmap: '代价地图' }[v] || v
}
</script>

<template>
  <div class="panel displays">
    <div class="panel-head">
      <h2>Displays</h2>
      <select v-model="addKind" class="add-select" title="添加显示">
        <option value="">+ 添加显示…</option>
        <option v-for="k in KIND_LIST" :key="k.id" :value="k.id">{{ k.label }}<span v-if="k.type"> · {{ k.type.replace('/msg/', '/') }}</span></option>
      </select>
      <button class="btn sm" title="恢复默认显示列表" @click="resetDisplays()">重置</button>
    </div>
    <div class="list">
      <div v-for="d in displays" :key="d.id" class="item" :class="{ off: !d.enabled }">
        <div class="row">
          <input v-model="d.enabled" type="checkbox" />
          <span class="name" :title="d.name">{{ d.name }}</span>
          <label v-if="KINDS_3D_SET.has(d.kind)" class="d3" :title="OVERLAY_KINDS.has(d.kind) ? '在 3D 世界中显示此 RViz 叠加层（默认关闭）' : '在 3D 世界中显示'">
            <input v-model="d.show3d" type="checkbox" /><span>3D</span>
          </label>
          <span class="tag" :class="{ n3d: !KINDS_3D_SET.has(d.kind) }">{{ KINDS[d.kind]?.label || d.kind }}<template v-if="!KINDS_3D_SET.has(d.kind)"> · 2D</template></span>
          <button class="icon" :class="{ open: expanded === d.id }" title="属性" @click="expanded = expanded === d.id ? null : d.id">⚙</button>
        </div>
        <div v-if="KINDS[d.kind]?.type && d.kind !== 'tf'" class="row topic">
          <span class="lbl">Topic</span>
          <input v-model="d.topic" list="topic-options" class="topic-input mono" placeholder="/topic" />
          <span class="hz mono">{{ hz(d.topic) }}</span>
        </div>
        <div v-if="expanded === d.id" class="props">
          <div v-for="(s, key) in KINDS[d.kind]?.props" :key="key" class="prop">
            <label>{{ s.label || key }}</label>
            <template v-if="s.type === 'range'">
              <input v-model.number="d.props[key]" type="range" :min="s.min" :max="s.max" :step="s.step" />
              <span class="val mono">{{ d.props[key] }}</span>
            </template>
            <input v-else-if="s.type === 'color'" v-model="d.props[key]" type="color" />
            <select v-else-if="s.type === 'select'" v-model="d.props[key]">
              <option v-for="o in s.options" :key="o" :value="o">{{ key === 'colorScheme' ? schemeLabel(o) : optionLabel(s, o) }}</option>
            </select>
            <input v-else-if="s.type === 'checkbox'" v-model="d.props[key]" type="checkbox" />
            <input v-else-if="s.type === 'number'" v-model.number="d.props[key]" type="number" :min="s.min" :max="s.max" :step="s.step" />
          </div>
          <div class="prop actions">
            <button class="btn sm" title="上移" @click="move(d, -1)">↑</button>
            <button class="btn sm" title="下移" @click="move(d, 1)">↓</button>
            <span class="grow" />
            <button class="btn sm danger" @click="removeDisplay(d)">删除</button>
          </div>
        </div>
      </div>
      <datalist id="topic-options">
        <option v-for="t in topics" :key="t.name" :value="t.name">{{ t.type }}</option>
      </datalist>
    </div>
  </div>
</template>

<style scoped>
.displays {
  display: flex;
  flex-direction: column;
  height: 100%;
  min-height: 0;
}
.panel-head {
  flex-wrap: wrap;
}
.add-select {
  max-width: 150px;
  font-size: 12px;
  padding: 3px 6px;
}
.list {
  flex: 1;
  overflow: auto;
  padding: 0 6px 8px;
}
.item {
  border-bottom: 1px solid #1f2229;
  padding: 4px 4px 2px;
  position: relative;
}
.item.off .name {
  color: var(--text-mute);
}
.row {
  display: flex;
  align-items: center;
  gap: 6px;
  min-height: 22px;
}
.row.topic {
  padding-left: 22px;
  font-size: 12px;
}
.lbl {
  color: var(--text-mute);
  width: 36px;
}
.name {
  flex: 1;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  font-size: 12.5px;
}
.tag {
  font-size: 10px;
  padding: 1px 6px;
  border-radius: 4px;
  background: #1e3a5f;
  color: #63b3ed;
  white-space: nowrap;
}
.tag.n3d {
  background: #2a2d35;
  color: #9aa3b2;
}
.d3 {
  display: inline-flex;
  align-items: center;
  gap: 2px;
  font-size: 10px;
  color: var(--text-mute);
  cursor: pointer;
}
.d3 input {
  width: 12px;
  height: 12px;
}
.icon {
  background: transparent;
  border: none;
  color: var(--text-mute);
  padding: 0 4px;
}
.icon.open {
  color: var(--accent-2);
}
.topic-input {
  flex: 1;
  min-width: 0;
  font-size: 11.5px;
  padding: 2px 6px;
}
.hz {
  color: var(--ok);
  font-size: 10.5px;
  min-width: 44px;
  text-align: right;
}
.spacer {
  height: 3px;
}
.props {
  background: #121419;
  border: 1px solid #1f2229;
  border-radius: 6px;
  padding: 6px 8px;
  margin: 4px 0 6px 22px;
}
.prop {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 11.5px;
  margin: 3px 0;
}
.prop label {
  min-width: 84px;
  color: var(--text-dim);
}
.prop input[type='range'] {
  flex: 1;
}
.prop input[type='number'] {
  width: 80px;
}
.prop .val {
  min-width: 34px;
  text-align: right;
}
.prop.actions {
  margin-top: 6px;
}
.grow {
  flex: 1;
}
</style>
