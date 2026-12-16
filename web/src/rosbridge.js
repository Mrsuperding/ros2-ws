// Minimal rosbridge protocol client (WebSocket + JSON).
// Vendored because roslibjs is unreachable behind the corporate proxy.
// Implements the subset we need: advertise/subscribe/publish topics,
// call services. Protocol spec: https://github.com/RobotWebTools/rosbridge_suite

export class RosbridgeClient {
  constructor(url) {
    this.url = url
    this.ws = null
    this.connected = false
    this.idCounter = 0
    this.subscribers = new Map()   // topic -> [callback]
    this.serviceCbs = new Map()    // callId -> {resolve, reject, timer}
    this.onStatus = null           // optional: (status) => void
  }

  connect() {
    return new Promise((resolve, reject) => {
      this.ws = new WebSocket(this.url)
      this.ws.onopen = () => {
        this.connected = true
        this._status('connected')
        // re-subscribe all topics after (re)connect
        for (const topic of this.subscribers.keys()) {
          this._send({ op: 'subscribe', topic, id: 'sub:' + topic })
        }
        resolve()
      }
      this.ws.onclose = () => {
        this.connected = false
        this._status('disconnected')
      }
      this.ws.onerror = () => reject(new Error('websocket error: ' + this.url))
      this.ws.onmessage = (ev) => this._onMessage(ev)
    })
  }

  disconnect() {
    if (this.ws) {
      this.ws.close()
      this.ws = null
    }
    this.connected = false
  }

  _status(s) {
    if (this.onStatus) this.onStatus(s)
  }

  _send(obj) {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify(obj))
    }
  }

  _onMessage(ev) {
    let msg
    try {
      msg = JSON.parse(ev.data)
    } catch {
      return
    }
    if (msg.op === 'publish' && msg.topic) {
      const cbs = this.subscribers.get(msg.topic)
      if (cbs) for (const cb of cbs) cb(msg.msg)
    } else if (msg.op === 'service_response' && msg.id) {
      const entry = this.serviceCbs.get(msg.id)
      if (entry) {
        clearTimeout(entry.timer)
        this.serviceCbs.delete(msg.id)
        if (msg.values) entry.resolve(msg.values)
        else entry.reject(new Error(msg.result || 'service error'))
      }
    } else if (msg.op === 'status' && msg.level === 'error') {
      this._status('error: ' + (msg.msg || ''))
    }
  }

  subscribe(topic, cb, opts) {
    if (!this.subscribers.has(topic)) {
      this.subscribers.set(topic, [])
      if (this.connected) {
        const msg = { op: 'subscribe', topic, id: 'sub:' + topic }
        if (opts) {
          // rosbridge supports qos overrides in subscribe op
          msg.qos = opts
        }
        this._send(msg)
      }
    }
    this.subscribers.get(topic).push(cb)
    return () => this.unsubscribe(topic, cb)
  }

  unsubscribe(topic, cb) {
    const cbs = this.subscribers.get(topic)
    if (!cbs) return
    const i = cbs.indexOf(cb)
    if (i >= 0) cbs.splice(i, 1)
    if (cbs.length === 0) {
      this.subscribers.delete(topic)
      this._send({ op: 'unsubscribe', topic, id: 'sub:' + topic })
    }
  }

  publish(topic, type, msg) {
    // advertise once per type, then publish
    this._send({ op: 'advertise', topic, type, id: 'pub:' + topic })
    this._send({ op: 'publish', topic, msg })
  }

  callService(service, type, args = {}, timeoutMs = 10000) {
    return new Promise((resolve, reject) => {
      const id = 'svc:' + ++this.idCounter
      const timer = setTimeout(() => {
        this.serviceCbs.delete(id)
        reject(new Error('service timeout: ' + service))
      }, timeoutMs)
      this.serviceCbs.set(id, { resolve, reject, timer })
      this._send({ op: 'call_service', id, service, type, args })
    })
  }
}
