<script setup>
// 实时指标：里程计、激光、电量、仿真时间 / 实时率。
import { computed } from 'vue'
import { state, msgs, meta } from '../ros/store.js'
import { fmtSimTime } from '../viz/geom.js'
import MetricCard from './MetricCard.vue'

const scanStats = computed(() => {
  const m = msgs['/scan']
  if (!m?.ranges) return { min: NaN, count: 0 }
  let min = Infinity
  let n = 0
  for (const r of m.ranges) if (Number.isFinite(r) && r > (m.range_min || 0)) {
    n++
    if (r < min) min = r
  }
  return { min: n ? min : NaN, count: n }
})

const fmt = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d) : '--')
</script>

<template>
  <div class="panel">
    <div class="panel-head">
      <h2>实时指标</h2>
      <span class="badge info mono">{{ meta['/odom']?.hz ? meta['/odom'].hz.toFixed(0) + ' Hz' : '' }}</span>
    </div>
    <div class="metrics">
      <MetricCard label="位置 x" :value="fmt(state.odom.x)" unit="m" />
      <MetricCard label="位置 y" :value="fmt(state.odom.y)" unit="m" />
      <MetricCard label="朝向" :value="fmt((state.odom.yaw * 180) / Math.PI, 1)" unit="°" />
      <MetricCard label="线速度" :value="fmt(state.odom.v)" unit="m/s" />
      <MetricCard label="角速度" :value="fmt(state.odom.w)" unit="rad/s" />
      <MetricCard label="最近障碍" :value="fmt(scanStats.min)" unit="m" />
      <MetricCard label="激光点数" :value="String(scanStats.count)" unit="" />
      <MetricCard label="电量" :value="state.battery.percent != null ? (state.battery.percent * 100).toFixed(0) : '--'" unit="%" />
      <MetricCard label="电压" :value="fmt(state.battery.voltage, 1)" unit="V" />
      <MetricCard label="仿真时间" :value="Number.isFinite(state.simTime) ? fmtSimTime(state.simTime) : '--'" unit="" />
      <MetricCard label="实时率" :value="fmt(state.rtf, 2)" unit="×" />
    </div>
  </div>
</template>

<style scoped>
.metrics {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 6px;
  padding: 0 10px 10px;
}
</style>
