/** Minimal rosbridge WebSocket client. */
class Rosbridge {
  constructor() {
    this.ws = null;
    this._id = 0;
    this._handlers = new Map();
    this._services = new Map();
    this.onStatus = function () {};
  }

  connect(url) {
    this.close();
    this.onStatus("connecting", url);
    const ws = new WebSocket(url);
    this.ws = ws;
    ws.onopen = () => this.onStatus("open", url);
    ws.onclose = () => {
      if (this.ws === ws) this.ws = null;
      this._failPending("connection closed");
      this.onStatus("closed", url);
    };
    ws.onerror = () => this.onStatus("error", url);
    ws.onmessage = (ev) => {
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch (e) {
        return;
      }
      if (msg.op === "publish" && msg.topic) {
        const fn = this._handlers.get(msg.topic);
        if (fn) fn(msg.msg);
      } else if (msg.op === "service_response" && msg.id) {
        const pending = this._services.get(msg.id);
        if (pending) {
          this._services.delete(msg.id);
          if (msg.result === false) {
            pending.reject(new Error(msg.values || "service failed"));
          } else {
            pending.resolve(msg.values || {});
          }
        }
      }
    };
  }

  close() {
    this._failPending("connection closed");
    if (this.ws) {
      try {
        this.ws.close();
      } catch (e) {}
    }
    this.ws = null;
  }

  subscribe(topic, type, handler, qos) {
    this._handlers.set(topic, handler);
    const msg = {
      op: "subscribe",
      id: "sub_" + ++this._id,
      topic: topic,
      queue_length: 1,
      throttle_rate: 0,
    };
    if (type) msg.type = type;
    if (qos) msg.qos = qos;
    this._send(msg);
  }

  callService(service, type, args) {
    const id = "call_" + ++this._id;
    return new Promise((resolve, reject) => {
      if (!this.ws || this.ws.readyState !== WebSocket.OPEN) {
        reject(new Error("not connected"));
        return;
      }
      this._services.set(id, { resolve: resolve, reject: reject });
      const msg = {
        op: "call_service",
        id: id,
        service: service,
        args: args || {},
      };
      if (type) msg.type = type;
      this._send(msg);
    });
  }

  _failPending(reason) {
    this._services.forEach((p) => p.reject(new Error(reason)));
    this._services.clear();
  }

  _send(obj) {
    if (!this.ws || this.ws.readyState !== WebSocket.OPEN) return;
    this.ws.send(JSON.stringify(obj));
  }
}

window.Rosbridge = Rosbridge;
