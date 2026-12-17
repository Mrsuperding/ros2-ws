<script setup>
import { ref, reactive, onMounted, onUnmounted, computed } from 'vue'
import { RosbridgeClient } from './rosbridge.js'
import MapCanvas from './components/MapCanvas.vue'
import GazeboView from './components/GazeboView.vue'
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
const scan = reactive({ min: 0, count: 0 })
const battery = reactive({ percent: null, voltage: null })
const clock = reactive({ simTime: 0 })
const mapData = ref(null)
const mapReceived = ref(false)
const scanMsg = ref(null) // raw LaserScan for 3D ray rendering

// ---------- view mode: 2D map / 3D gazebo ----------
const view = ref('3d')

// ---------- mode ----------
const mode = ref('simulation')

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
    // /scan is BEST_EFFORT sensor data
    ros.subscribe('/scan', (m) => {
      const valid = m.ranges.filter((r) => Number.isFinite(r) && r > m.range_min)
      scan.min = valid.length ? Math.min(...valid) : 0
      scan.count = m.ranges.length
      scanMsg.value = m
    }),
    ros.subscribe('/battery_state', (m) => {
      battery.percent = m.percentage
      battery.voltage = m.voltage
    }),
    // /map is latched (transient_local + reliable) - needs matching QoS
    ros.subscribe('/map', (m) => {
      mapReceived.value = true
      mapData.value = {
        width: m.info.width,
        height: m.info.height,
        resolution: m.info.resolution,
        origin: m.info.origin.position,
        data: m.data,
      }
    }, { durability: 'transient_local', reliability: 'reliable' }),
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
// Hold-to-drive: publish Twist continuously while a button is held,
// auto-stop (zero Twist) on release. Single-shot clicks made teleop
// feel unresponsive because cmd_vel is not latched by the driver.
const teleop = reactive({ linear: 0.15, angular: 0.3 })
let holdTimer = null
function drive(v, w) {
  ros.publish('/cmd_vel', 'geometry_msgs/msg/Twist', {
    linear: { x: v, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: w },
  })
}
function startHold(v, w) {
  stopHold()
  drive(v, w)
  holdTimer = setInterval(() => drive(v, w), 100)
}
function stopHold() {
  if (holdTimer) {
    clearInterval(holdTimer)
    holdTimer = null
  }
  drive(0, 0)
}
function stop() {
  stopHold()
}
onUnmounted(() => {
  if (holdTimer) clearInterval(holdTimer)
})

const connClass = computed(() =>
  connStatus.value === 'connected' ? 'ok' : connStatus.value.startsWith('error') ? 'bad' : 'warn',
)
</script>

<template>
  <div class="dashboard">
    <header class="topbar">
      <div class="brand">
        <span class="logo">M</span>
        <h1>Maturo 监控面板</h1>
      </div>
      <ModeSwitch v-model="mode" />
      <span class="conn" :class="connClass">
        <span class="dot" />{{ connStatus }}
      </span>
    </header>

    <main class="layout">
      <!-- 左：地图 -->
      <section class="panel map-panel">
        <div class="panel-head">
          <h2>{{ view === '3d' ? 'Gazebo 3D 世界' : '地图 / 激光 / 机器人' }}</h2>
          <div class="view-toggle">
            <button :class="{ active: view === '2d' }" @click="view = '2d'">2D 地图</button>
            <button :class="{ active: view === '3d' }" @click="view = '3d'">3D 世界</button>
          </div>
          <span v-if="mapReceived" class="badge ok">地图已加载</span>
          <span v-else class="badge warn">等待 /map</span>
        </div>
        <GazeboView v-if="view === '3d'" :map="mapData" :odom="odom" :scan-msg="scanMsg" />
        <MapCanvas v-else :map="mapData" :odom="odom" :scan="scan" />
      </section>

      <!-- 右：指标 + 遥控 -->
      <aside class="sidebar">
        <section class="panel">
          <div class="panel-head"><h2>实时指标</h2></div>
          <div class="metrics">
            <MetricCard label="位置 x" :value="odom.x.toFixed(2)" unit="m" />
            <MetricCard label="位置 y" :value="odom.y.toFixed(2)" unit="m" />
            <MetricCard label="朝向" :value="(odom.yaw * 57.3).toFixed(1)" unit="°" />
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

        <section class="panel">
          <div class="panel-head"><h2>遥控</h2></div>
          <div class="teleop">
            <div class="speeds">
              <label>线速度 <input v-model.number="teleop.linear" type="range" min="0.05" max="0.5" step="0.05" /> {{ teleop.linear }} m/s</label>
              <label>角速度 <input v-model.number="teleop.angular" type="range" min="0.1" max="1.0" step="0.1" /> {{ teleop.angular }} rad/s</label>
            </div>
            <div class="pad">
              <button
                class="dir up"
                @pointerdown.prevent="startHold(teleop.linear, 0)"
                @pointerup.prevent="stopHold()"
                @pointerleave="stopHold()"
              >▲</button>
              <div class="row">
                <button
                  class="dir left"
                  @pointerdown.prevent="startHold(0, teleop.angular)"
                  @pointerup.prevent="stopHold()"
                  @pointerleave="stopHold()"
                >◀</button>
                <button class="stop" @click="stop()">■</button>
                <button
                  class="dir right"
                  @pointerdown.prevent="startHold(0, -teleop.angular)"
                  @pointerup.prevent="stopHold()"
                  @pointerleave="stopHold()"
                >▶</button>
              </div>
              <button
                class="dir down"
                @pointerdown.prevent="startHold(-teleop.linear, 0)"
                @pointerup.prevent="stopHold()"
                @pointerleave="stopHold()"
              >▼</button>
            </div>
          </div>
        </section>
      </aside>
    </main>
  </div>
</template>

<style scoped>
.dashboard {
  font-family: 'Segoe UI', system-ui, sans-serif;
  color: #e8eaed;
  background: #0f1115;
  min-height: 100vh;
  padding: 20px 24px;
  box-sizing: border-box;
}

/* ---- top bar ---- */
.topbar {
  display: flex;
  align-items: center;
  gap: 20px;
  padding-bottom: 16px;
  border-bottom: 1px solid #23262d;
  margin-bottom: 16px;
}
.brand { display: flex; align-items: center; gap: 10px; }
.logo {
  width: 34px; height: 34px;
  display: grid; place-items: center;
  background: linear-gradient(135deg, #2b6cb0, #1a365d);
  border-radius: 8px;
  font-weight: 700; font-size: 18px; color: #fff;
}
.topbar h1 { font-size: 17px; margin: 0; font-weight: 600; }
.conn {
  margin-left: auto;
  display: inline-flex; align-items: center; gap: 6px;
  font-size: 12px; padding: 5px 12px;
  border-radius: 999px;
  background: #1d2025;
  border: 1px solid #2c313a;
}
.conn .dot { width: 8px; height: 8px; border-radius: 50%; background: #888; }
.conn.ok .dot { background: #34d399; box-shadow: 0 0 6px #34d399; }
.conn.bad .dot { background: #f87171; }
.conn.warn .dot { background: #fbbf24; }

/* ---- layout ---- */
.layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 340px;
  gap: 16px;
  align-items: start;
}
.sidebar { display: flex; flex-direction: column; gap: 16px; }

/* ---- panels ---- */
.panel {
  background: #16181d;
  border: 1px solid #23262d;
  border-radius: 10px;
  padding: 14px;
}
.panel-head {
  display: flex; align-items: center; gap: 10px;
  margin-bottom: 10px;
}
.panel-head h2 {
  font-size: 13px; margin: 0;
  color: #9aa3b2; font-weight: 600;
  text-transform: uppercase; letter-spacing: 0.5px;
}
.badge {
  font-size: 11px; padding: 2px 8px; border-radius: 999px;
}
.badge.ok { background: #14351f; color: #34d399; }
.badge.warn { background: #3a331b; color: #fbbf24; }

/* ---- 2D/3D view toggle ---- */
.view-toggle {
  display: inline-flex;
  border: 1px solid #2c313a;
  border-radius: 8px;
  overflow: hidden;
  margin-left: auto;
}
.view-toggle button {
  background: #1d2025;
  color: #9aa3b2;
  border: none;
  padding: 4px 12px;
  font-size: 12px;
  cursor: pointer;
  transition: background 0.15s, color 0.15s;
}
.view-toggle button.active {
  background: #2b6cb0;
  color: #fff;
}

/* ---- metrics ---- */
.metrics {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 8px;
}

/* ---- teleop ---- */
.speeds { display: flex; flex-direction: column; gap: 6px; margin-bottom: 12px; }
.speeds label {
  display: flex; align-items: center; gap: 8px;
  font-size: 12px; color: #9aa3b2;
}
.speeds input[type='range'] { flex: 1; accent-color: #2b6cb0; }
.pad { display: flex; flex-direction: column; gap: 8px; align-items: center; }
.pad .row { display: flex; gap: 8px; }
.pad button {
  min-width: 64px; padding: 12px 0;
  background: #23262d; color: #e8eaed;
  border: 1px solid #2c313a; border-radius: 8px;
  cursor: pointer; font-size: 16px;
  transition: background 0.15s;
}
.pad button:hover { background: #2c313a; }
.pad button:active { background: #2b6cb0; }
.pad button.stop {
  background: #3a1d1d; border-color: #5a2d2d; color: #f87171;
}
.pad button.stop:hover { background: #4a2323; }

/* responsive: narrow screens stack vertically */
@media (max-width: 900px) {
  .layout { grid-template-columns: 1fr; }
}
</style>
