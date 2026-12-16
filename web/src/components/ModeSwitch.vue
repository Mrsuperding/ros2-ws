<script setup>
// physical <-> simulation mode switch.
const props = defineProps({ modelValue: String })
const emit = defineEmits(['update:modelValue'])

function set(m) {
  emit('update:modelValue', m)
}
</script>

<template>
  <div class="switch">
    <button
      :class="{ active: modelValue === 'physical' }"
      @click="set('physical')"
    >物理世界</button>
    <button
      :class="{ active: modelValue === 'simulation' }"
      @click="set('simulation')"
    >仿真世界</button>
  </div>
</template>

<style scoped>
.switch {
  display: inline-flex;
  background: #16181d;
  border: 1px solid #2c313a;
  border-radius: 8px;
  padding: 3px;
  gap: 2px;
}
button {
  padding: 6px 16px;
  background: transparent;
  color: #8b93a1;
  border: none;
  border-radius: 6px;
  cursor: pointer;
  font-size: 13px;
  transition: all 0.15s;
}
button.active {
  background: #1e3a5f;
  color: #63b3ed;
  font-weight: 600;
}
</style>
