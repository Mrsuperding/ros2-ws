<script setup>
import { ref, reactive, onMounted, onUnmounted, computed } from 'vue'
import { RosbridgeClient } from './rosbridge.js'
import MapCanvas from './components/MapCanvas.vue'
import MetricCard from './components/MetricCard.vue'
import ModeSwitch from './components/ModeSwitch.vue'

// ---------- rosbridge connection ----------
// via SSH tunnel (corporate network blocks direct 9090); see web/tunnel.py
const rosUrl = ref('ws://localhost:9090')
const connStatus = ref('disconnected')
const ros = new RosbridgeClient(rosUrl.value)
ros.onStatus = (s) => (connStatus.value = s)

// ---------- live metrics ----------
const odom = reactive({ x: 0, y: 0, yaw: 0, v: 0, w: 0 })
const scan = reactive({ min: 0, count: 0, rate: 0 })
const battery = reactive({ percent: null, voltage: null })
const clock = reactive({ simTime: 0 })

// ---------- map (OccupancyGrid) ----------
const mapData = ref(null)   // {width, height, resolution, origin, data}

// ---------- mode ----------
const mode = ref('simulation')  // physical | simulation

const unsubs = []
onMounted(async () => {
  try {
    await ros.connect()
  } catch (e) {
    connStatus.value = 'error'
  }
  unsubs.push(
    ros.subscribe('/odom', (m) => {
      odom.x = m.pose.pose.position.x
      odom.y = m.pose.pose.position.y
      const q = m.pose.pose.orientation
      odom.yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
      odom.v = m.twist.twist.linear.x
      odom.w = m.twist.twist.angular.z
    }),
    ros.subscribe('/scan', (m) => {
      const valid = m.ranges.filter((r) => Number.isFinite(r) && r > m.range_min)
      scan.min = valid.length ? Math.min(...valid) : 0
      scan.count = m.ranges.length
    }),
    ros.subscribe('/battery_state', (m) => {
      battery.percent = m.percentage
      battery.voltage = m.voltage
    }),
    ros.subscribe('/map', (m) => {
      mapData.value = {
        width: m.info.width,
        height: m.info.height,
        resolution: m.info.resolution,
        origin: m.info.origin.position,
        data: m.data,
      }
    }),
    ros.subscribe('/clock', (m) => {
      clock.simTime = m.clock.sec
    }),
  )
})

onUnmounted(() => {
  unsubs.forEach((u) => u && u())
  ros.disconnect()
})

// ---------- teleop ----------
const teleop = reactive({ linear: 0.15, angular: 0.3 })
function drive(v, w) {
  ros.publish('/cmd_vel', 'geometry_msgs/msg/Twist', {
    linear: { x: v, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: w },
  })
}
function stop() {
  drive(0, 0)
}

// ---------- nav goal ----------
function sendNavGoal(x, y, yaw) {
  ros.publish('/navigate_to_pose', 'geometry_msgs/msg/PoseStamped', {
    header: { frame_id: 'map' },
    pose: { position: { x, y, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
  })
}

const connClass = computed(() =>
  connStatus.value === 'connected' ? 'ok' : connStatus.value === 'error' ? 'bad' : 'warn',
)
</script>

<template>
  <div class="dashboard">
    <header class="topbar">
      <h1>Maturo 监控面板</h1>
      <ModeSwitch v-model="mode" />
      <span class="conn" :class="connClass">{{ connStatus }}</span>
    </header>

    <main class="grid">
      <section class="panel map-panel">
        <h2>地图 / 激光 / 机器人</h2>
        <MapCanvas :map="mapData" :odom="odom" :scan="scan" />
      </section>

      <section class="panel metrics-panel">
        <h2>指标</h2>
        <div class="metrics">
          <MetricCard label="位置 x" :value="odom.x.toFixed(2)" unit="m" />
          <MetricCard label="位置 y" :value="odom.y.toFixed(2)" unit="m" />
          <MetricCard label="朝向" :value="(odom.yaw * 57.3).toFixed(1)" unit="deg" />
          <MetricCard label="线速度" :value="odom.v.toFixed(2)" unit="m/s" />
          <MetricCard label="角速度" :value="odom.w.toFixed(2)" unit="rad/s" />
          <MetricCard label="最近障碍" :value="scan.min.toFixed(2)" unit="m" />
          <MetricCard label="雷达点数" :value="scan.count" unit="" />
          <MetricCard
            label="电量"
            :value="battery.percent != null ? (battery.percent * 100).toFixed(0) : '--'"
            unit="%"
          />
          <MetricCard label="仿真时间" :value="clock.simTime" unit="s" />
        </div>
      </section>

      <section class="panel teleop-panel">
        <h2>遥控</h2>
        <div class="teleop">
          <button @click="drive(teleop.linear, 0)">↑ 前进</button>
          <div class="row">
            <button @click="drive(0, teleop.angular)">↺ 左转</button>
            <button class="stop" @click="stop()">■ 停止</button>
            <button @click="drive(0, -teleop.angular)">↻ 右转</button>
          </div>
          <button @click="drive(-teleop.linear, 0)">↓ 后退</button>
        </div>
      </section>
    </main>
  </div>
</template>

<style scoped>
.dashboard {
  font-family: system-ui, sans-serif;
  color: #e0e0e0;
  background: #14161a;
  min-height: 100vh;
  padding: 16px;
}
.topbar {
  display: flex;
  align-items: center;
  gap: 16px;
  margin-bottom: 16px;
}
.topbar h1 {
  font-size: 18px;
  margin: 0;
}
.conn {
  margin-left: auto;
  font-size: 12px;
  padding: 4px 10px;
  border-radius: 10px;
}
.conn.ok { background: #1b3a1b; color: #6fcf6f; }
.conn.bad { background: #3a1b1b; color: #cf6f6f; }
.conn.warn { background: #3a331b; color: #cfbb6f; }
.grid {
  display: grid;
  grid-template-columns: 2fr 1fr;
  gap: 16px;
}
.panel {
  background: #1d2025;
  border: 1px solid #2c313a;
  border-radius: 8px;
  padding: 12px;
}
.panel h2 {
  font-size: 14px;
  margin: 0 0 10px;
  color: #9aa3b2;
}
.metrics {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 8px;
}
.teleop {
  display: flex;
  flex-direction: column;
  gap: 8px;
  align-items: center;
}
.teleop .row {
  display: flex;
  gap: 8px;
}
.teleop button {
  min-width: 90px;
  padding: 10px;
  background: #2c313a;
  color: #e0e0e0;
  border: 1px solid #3a4150;
  border-radius: 6px;
  cursor: pointer;
}
.teleop button.stop {
  background: #4a2020;
  border-color: #6a3030;
}
</style>
