// 遥控：按住按钮持续下发 /cmd_vel；键盘 WASD / 方向键控制，空格急停，窗口失焦自动停车。
import { reactive, computed, onMounted, onBeforeUnmount } from 'vue'
import { publish, settings } from './store.js'

const KEYMAP = {
  KeyW: 'fwd',
  ArrowUp: 'fwd',
  KeyS: 'back',
  ArrowDown: 'back',
  KeyA: 'left',
  ArrowLeft: 'left',
  KeyD: 'right',
  ArrowRight: 'right',
}

export function useTeleop() {
  const keys = reactive(new Set())
  const active = computed(() => keys.size > 0)
  let timer = null
  let hold = null // {v, w} 按钮按住

  const intent = computed(() => {
    let v = 0
    let w = 0
    const L = settings.teleop.linear
    const A = settings.teleop.angular
    if (keys.has('fwd')) v += L
    if (keys.has('back')) v -= L
    if (keys.has('left')) w += A
    if (keys.has('right')) w -= A
    if (v && w) v *= 0.7
    return { v, w }
  })

  function drive(v, w) {
    publish('/cmd_vel', 'geometry_msgs/msg/Twist', {
      linear: { x: v, y: 0, z: 0 },
      angular: { x: 0, y: 0, z: w },
    })
  }

  function tick() {
    if (hold) drive(hold.v, hold.w)
    else if (keys.size) drive(intent.value.v, intent.value.w)
    else drive(0, 0)
  }

  function ensureTimer() {
    if (timer) return
    tick()
    timer = setInterval(tick, 100)
  }

  function stop() {
    keys.clear()
    hold = null
    drive(0, 0)
    if (timer) {
      clearInterval(timer)
      timer = null
    }
  }

  function startHold(v, w) {
    hold = { v, w }
    ensureTimer()
  }

  function endHold() {
    hold = null
    if (!keys.size) stop()
  }

  function isTyping(t) {
    return t && (t.tagName === 'INPUT' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT' || t.isContentEditable)
  }

  function onKeyDown(e) {
    if (isTyping(e.target)) return
    if (e.code === 'Space') {
      e.preventDefault()
      stop()
      return
    }
    const k = KEYMAP[e.code]
    if (!k) return
    e.preventDefault()
    if (e.repeat) return
    keys.add(k)
    ensureTimer()
  }

  function onKeyUp(e) {
    const k = KEYMAP[e.code]
    if (k) keys.delete(k)
  }

  onMounted(() => {
    window.addEventListener('keydown', onKeyDown)
    window.addEventListener('keyup', onKeyUp)
    window.addEventListener('blur', stop)
  })
  onBeforeUnmount(() => {
    stop()
    window.removeEventListener('keydown', onKeyDown)
    window.removeEventListener('keyup', onKeyUp)
    window.removeEventListener('blur', stop)
  })

  return { keys, active, intent, startHold, endHold, stop }
}
