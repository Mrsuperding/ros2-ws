import { createApp } from 'vue'
import './style.css'
import App from './App.vue'
import { isDebug, scheduleDebugReport } from './ros/debugReport.js'

createApp(App).mount('#app')

if (isDebug()) scheduleDebugReport(5000)
