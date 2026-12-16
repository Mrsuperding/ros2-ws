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
    <div class="value">
      {{ value }}<span v-if="unit" class="unit">{{ unit }}</span>
    </div>
  </div>
</template>

<style scoped>
.card {
  background: #1b1e24;
  border: 1px solid #262a32;
  border-radius: 8px;
  padding: 10px 12px;
  transition: border-color 0.15s;
}
.card:hover { border-color: #2b6cb0; }
.label {
  font-size: 11px;
  color: #8b93a1;
  margin-bottom: 5px;
  letter-spacing: 0.3px;
}
.value {
  font-size: 21px;
  font-weight: 600;
  color: #e8eaed;
  font-variant-numeric: tabular-nums;
  line-height: 1.1;
}
.unit {
  font-size: 11px;
  color: #6b7280;
  margin-left: 4px;
  font-weight: 400;
}
</style>
