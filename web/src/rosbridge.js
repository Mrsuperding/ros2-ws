// Minimal rosbridge v2 protocol client (WebSocket + JSON).
// Hand-written because roslibjs is unreachable behind the corporate proxy.
// Covers the subset we need: advertise / subscribe / publish, call_service,
// ROS 2 actions (send_action_goal / cancel_action_goal), auto-reconnect.
// Protocol spec: https://github.com/RobotWebTools/rosbridge_suite

export const ROSBRIDGE_DEFAULT_QOS = {
  // rosbridge accepts these keys in the `qos` object of a subscribe op
  // history: 'system_default' | 'keep_last' | 'keep_all'
  // depth: number
  // reliability: 'system_default' | 'reliable' | 'best_effort'
  // durability: 'system_default' | 'transient_local' | 'volatile'
}

// convenience profiles
export const QOS = {
  default: undefined,
  reliable: { reliability: 'reliable', durability: 'volatile', history: 'keep_last', depth: 10 },
  sensor: { reliability: 'best_effort', durability: 'volatile', history: 'keep_last', depth: 5 },
  latched: { reliability: 'reliable', durability: 'transient_local', history: 'keep_last', depth: 1 },
}

export class RosbridgeClient {
  constructor(url) {
    this.url = url
    this.ws = null
    this.connected = false
    this.wantConnected = false // user intention: keep (re)connecting
    this.reconnectDelay = 500
    this.reconnectTimer = null
    this.idCounter = 0
    this.subscribers = new Map() // topic -> {cbs:[], type, qos}
    this.advertised = new Set() // topics advertised in the current socket
    this.serviceCbs = new Map() // callId -> {resolve, reject, timer}
    this.actionCbs = new Map() // callId -> {onFeedback}
    this.fragments = new Map() // 分片重组缓冲：id -> {total, parts}
    this.onStatus = null // optional: (status, detail) => void
  }

  // ---------- connection ----------

  connect() {
    this.wantConnected = true
    return new Promise((resolve, reject) => {
      this._status('connecting')
      let ws
      try {
        ws = new WebSocket(this.url)
      } catch (e) {
        this._status('error', String(e.message || e))
        reject(e)
        return
      }
      this.ws = ws
      ws.onopen = () => {
        this.connected = true
        this.reconnectDelay = 500
        this.advertised.clear() // must re-advertise on the new socket
        this._status('connected')
        for (const [topic, s] of this.subscribers) {
          this._sendSubscribe(topic, s.type, s.qos)
        }
        resolve()
      }
      ws.onclose = (ev) => {
        const wasConnected = this.connected
        this.connected = false
        this.ws = null
        this._failPending('connection closed')
        if (this.wantConnected) {
          this._status('reconnecting', `code ${ev.code}`)
          this._scheduleReconnect()
        } else {
          this._status('disconnected')
        }
        // reject the initial connect promise if we never opened
        if (!wasConnected && !this.connected) reject(new Error('websocket closed: ' + ev.code))
      }
      ws.onerror = () => {
        // onclose follows; nothing else to do here
      }
      ws.onmessage = (ev) => this._onMessage(ev)
    })
  }

  disconnect() {
    this.wantConnected = false
    if (this.reconnectTimer) {
      clearTimeout(this.reconnectTimer)
      this.reconnectTimer = null
    }
    if (this.ws) {
      this.ws.close()
      this.ws = null
    }
    this.connected = false
    this._status('disconnected')
  }

  _scheduleReconnect() {
    if (this.reconnectTimer || !this.wantConnected) return
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null
      if (!this.wantConnected) return
      this.connect().catch(() => {
        /* status already reported; will retry */
      })
    }, this.reconnectDelay)
    this.reconnectDelay = Math.min(8000, this.reconnectDelay * 2)
  }

  _status(s, detail) {
    if (this.onStatus) this.onStatus(s, detail)
  }

  _send(obj) {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(obj))
      return true
    }
    return false
  }

  _onMessage(ev) {
    let msg
    try {
      msg = JSON.parse(ev.data)
    } catch {
      return
    }
    // 大消息（如地图）可能被 rosbridge 分片发送：{op:'fragment', id, num, total, data}
    if (msg.op === 'fragment') {
      msg = this._reassemble(msg)
      if (!msg) return
    }
    this._dispatch(msg)
  }

  _reassemble(f) {
    const key = f.id ?? 'default'
    if (f.num === 0 || !this.fragments.has(key)) this.fragments.set(key, { total: f.total, parts: [] })
    const buf = this.fragments.get(key)
    buf.parts[f.num] = f.data
    const total = f.total ?? buf.total
    let have = 0
    for (const p of buf.parts) if (p !== undefined) have++
    if (have < total) return null
    this.fragments.delete(key)
    try {
      return JSON.parse(buf.parts.join(''))
    } catch {
      return null
    }
  }

  _dispatch(msg) {
    switch (msg.op) {
      case 'publish': {
        const s = this.subscribers.get(msg.topic)
        if (s) for (const cb of s.cbs) cb(msg.msg, msg.topic)
        break
      }
      case 'service_response': {
        const entry = this.serviceCbs.get(msg.id)
        if (entry) {
          clearTimeout(entry.timer)
          this.serviceCbs.delete(msg.id)
          // rosbridge 失败时返回 {result: false, values: "<异常文本>"}；成功时 values 为响应消息对象
          if (msg.result === false) entry.reject(new Error(typeof msg.values === 'string' && msg.values ? msg.values : 'service error'))
          else if (msg.values !== undefined && typeof msg.values !== 'string') entry.resolve(msg.values)
          else entry.reject(new Error(typeof msg.result === 'string' && msg.result ? msg.result : typeof msg.values === 'string' ? msg.values : 'service error'))
        }
        break
      }
      case 'action_feedback': {
        const cb = this.actionCbs.get(msg.id)
        if (cb && cb.onFeedback) cb.onFeedback(msg.feedback)
        break
      }
      case 'action_result': {
        const entry = this.serviceCbs.get(msg.id)
        if (entry) {
          clearTimeout(entry.timer)
          this.serviceCbs.delete(msg.id)
          this.actionCbs.delete(msg.id)
          if (msg.result !== undefined && msg.status !== 6) entry.resolve({ result: msg.result, status: msg.status })
          else entry.reject(new Error(msg.result ? JSON.stringify(msg.result) : 'action aborted (status ' + msg.status + ')'))
        }
        break
      }
      case 'status': {
        // level: info | warning | error
        if (msg.level === 'error') this._status('error', msg.msg || '')
        break
      }
      default:
        break
    }
  }

  _failPending(reason) {
    for (const [id, entry] of this.serviceCbs) {
      clearTimeout(entry.timer)
      entry.reject(new Error(reason))
    }
    this.serviceCbs.clear()
    this.actionCbs.clear()
  }

  // ---------- topics ----------
  _sendSubscribe(topic, type, qos) {
    const msg = { op: 'subscribe', topic, id: 'sub:' + topic }
    if (type) msg.type = type
    if (qos) msg.qos = qos
    this._send(msg)
  }

  subscribe(topic, cb, opts = {}) {
    let s = this.subscribers.get(topic)
    if (!s) {
      s = { cbs: [], type: opts.type, qos: opts.qos }
      this.subscribers.set(topic, s)
      if (this.connected) this._sendSubscribe(topic, s.type, s.qos)
    }
    s.cbs.push(cb)
    return () => this.unsubscribe(topic, cb)
  }

  unsubscribe(topic, cb) {
    const s = this.subscribers.get(topic)
    if (!s) return
    const i = s.cbs.indexOf(cb)
    if (i >= 0) s.cbs.splice(i, 1)
    if (s.cbs.length === 0) {
      this.subscribers.delete(topic)
      this._send({ op: 'unsubscribe', topic, id: 'sub:' + topic })
    }
  }

  publish(topic, type, msg) {
    // advertise once per topic per socket (re-advertised after reconnect)
    if (!this.advertised.has(topic)) {
      if (!this._send({ op: 'advertise', topic, type, id: 'pub:' + topic })) return
      this.advertised.add(topic)
    }
    this._send({ op: 'publish', topic, msg })
  }

  /**
   * @param timeoutMs 客户端等待上限（毫秒）
   * @param serverTimeoutSec 传给 rosbridge 的服务端等待上限（秒）；rosbridge 默认只等 5 秒，耗时服务需调大
   */
  callService(service, type, args = {}, timeoutMs = 10000, serverTimeoutSec = 0) {
    return new Promise((resolve, reject) => {
      const id = 'svc:' + ++this.idCounter
      const timer = setTimeout(() => {
        this.serviceCbs.delete(id)
        reject(new Error('service timeout: ' + service))
      }, timeoutMs)
      this.serviceCbs.set(id, { resolve, reject, timer })
      const msg = { op: 'call_service', id, service, type, args }
      if (serverTimeoutSec > 0) msg.timeout = serverTimeoutSec
      if (!this._send(msg)) {
        clearTimeout(timer)
        this.serviceCbs.delete(id)
        reject(new Error('not connected'))
      }
    })
  }

  // ROS 2 action client (rosbridge >= 1.3 with action support).
  // Resolves with {result, status}; status codes follow action_msgs/GoalStatus.
  sendActionGoal(action, type, goal, { timeoutMs = 0, onFeedback } = {}) {
    return new Promise((resolve, reject) => {
      const id = 'act:' + ++this.idCounter
      const timer = timeoutMs > 0 ? setTimeout(() => {
        this.serviceCbs.delete(id)
        this.actionCbs.delete(id)
        reject(new Error('action timeout: ' + action))
      }, timeoutMs) : null
      this.serviceCbs.set(id, { resolve, reject, timer })
      this.actionCbs.set(id, { onFeedback })
      if (!this._send({ op: 'send_action_goal', id, action, type, goal })) {
        if (timer) clearTimeout(timer)
        this.serviceCbs.delete(id)
        this.actionCbs.delete(id)
        reject(new Error('not connected'))
      }
    })
  }

  cancelActionGoal(action, id = null) {
    return this._send({ op: 'cancel_action_goal', action, id })
  }

  // ---------- rosapi helpers ----------

  /** [{name, type}] of all topics known to the ROS graph (needs rosapi). */
  async getTopics(timeoutMs = 8000) {
    const r = await this.callService('/rosapi/get_topics', 'rosapi_msgs/srv/GetTopics', {}, timeoutMs)
    const names = Array.isArray(r.topics) ? r.topics : []
    return Promise.all(
      names.map(async (name) => {
        try {
          const t = await this.callService('/rosapi/get_topic_type', 'rosapi_msgs/srv/GetTopicType', { topic: name }, timeoutMs)
          return { name, type: t.type || '' }
        } catch {
          return { name, type: '' }
        }
      }),
    )
  }

  async getParam(name, timeoutMs = 8000) {
    const r = await this.callService('/rosapi/get_param', 'rosapi_msgs/srv/GetParam', { name }, timeoutMs)
    return r.value
  }

  hasParam(name, timeoutMs = 8000) {
    return this.callService('/rosapi/has_param', 'rosapi_msgs/srv/HasParam', { name }, timeoutMs).then((r) => !!r.exists)
  }
}
