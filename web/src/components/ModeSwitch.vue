<script setup>
// physical <-> simulation mode switch.
// Switching restarts the nav stack via a mode_switcher service (to be added
// server-side); for now it only changes the frontend display source.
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
  border: 1px solid #3a4150;
  border-radius: 6px;
  overflow: hidden;
}
button {
  padding: 6px 14px;
  background: #262a31;
  color: #9aa3b2;
  border: none;
  cursor: pointer;
}
button.active {
  background: #1b3a5a;
  color: #4fc3f7;
}
</style>
