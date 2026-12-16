<script setup>
defineProps({
  label: String,
  value: [String, Number],
  unit: String,
})
</script>

<template>
  <div class="card">
    <div class="label">{{ label }}</div>
    <div class="value">{{ value }}<span class="unit">{{ unit }}</span></div>
  </div>
</template>

<style scoped>
.card {
  background: #262a31;
  border-radius: 6px;
  padding: 10px 12px;
}
.label {
  font-size: 11px;
  color: #9aa3b2;
  margin-bottom: 4px;
}
.value {
  font-size: 20px;
  font-weight: 600;
  color: #e8eaed;
  font-variant-numeric: tabular-nums;
}
.unit {
  font-size: 12px;
  color: #7c8593;
  margin-left: 4px;
}
</style>
