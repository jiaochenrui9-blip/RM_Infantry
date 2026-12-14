/*
 * 传输层: 串口 (Web Serial, 连接发射端 ESP32) / 内置模拟车
 * 统一接口: connect() disconnect() write(Uint8Array) onData(cb) onClose(cb) isOpen
 */
(function () {
  'use strict';
  const L = window.RMLink;

  /* ===================== Web Serial ===================== */
  class SerialTransport {
    constructor(baud) {
      this.name = 'serial';
      this.baud = baud || 921600;
      this.port = null;
      this.reader = null;
      this.writer = null;
      this.isOpen = false;
      this._data = () => {};
      this._close = () => {};
    }
    static supported() { return 'serial' in navigator; }
    onData(cb) { this._data = cb; }
    onClose(cb) { this._close = cb; }
    async connect() {
      if (!SerialTransport.supported()) throw new Error('当前浏览器不支持 Web Serial, 请使用 Chrome / Edge 桌面版');
      this.port = await navigator.serial.requestPort({});
      await this.port.open({ baudRate: this.baud, dataBits: 8, stopBits: 1, parity: 'none', bufferSize: 4096 });
      try { await this.port.setSignals({ dataTerminalReady: false, requestToSend: false }); } catch (e) { /* 部分驱动不支持 */ }
      this.writer = this.port.writable.getWriter();
      this.isOpen = true;
      this._readLoop();
      const info = this.port.getInfo();
      return info.usbVendorId ? `USB ${info.usbVendorId.toString(16).padStart(4, '0')}:${(info.usbProductId || 0).toString(16).padStart(4, '0')}` : '串口';
    }
    async _readLoop() {
      while (this.isOpen && this.port && this.port.readable) {
        this.reader = this.port.readable.getReader();
        try {
          for (;;) {
            const { value, done } = await this.reader.read();
            if (done) break;
            if (value) this._data(value);
          }
        } catch (e) {
          console.warn('serial read error', e);
          break;
        } finally {
          try { this.reader.releaseLock(); } catch (e) { /* ignore */ }
        }
      }
      if (this.isOpen) { this.isOpen = false; this._close('串口已断开'); }
    }
    write(u8) {
      if (!this.isOpen || !this.writer) return false;
      this.writer.write(u8).catch((e) => console.warn('serial write', e));
      return true;
    }
    async disconnect() {
      this.isOpen = false;
      try { if (this.reader) await this.reader.cancel(); } catch (e) { /* ignore */ }
      try { if (this.writer) { this.writer.releaseLock(); } } catch (e) { /* ignore */ }
      try { if (this.port) await this.port.close(); } catch (e) { /* ignore */ }
      this.port = this.reader = this.writer = null;
    }
  }

  /* ===================== 模拟车 =====================
   * 行为与 firmware/esp32_car 一致: 解析帧 → 模式逻辑 → 回传 CAR_STATUS / HEARTBEAT / ACK,
   * 同时扮演发射端生成 LINK_STATUS。全部通过真实协议字节流交互, 用于在无硬件时验证整条链路。
   */
  const DEG = Math.PI / 180;
  const wrapPi = (a) => { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; };
  const approach = (cur, tgt, step) => (cur < tgt ? Math.min(tgt, cur + step) : Math.max(tgt, cur - step));

  class SimCar {
    constructor(emit) {
      this.emit = emit; // emit(Uint8Array) -> 送往上位机
      this.enc = new L.Encoder();
      this.parser = new L.Parser((f) => this._onFrame(f));
      this.params = { 1: 3000, 2: 6000, 3: 8000, 4: 6000, 5: 200 };
      this.cmd = null;
      this.lastCmd = 0;
      this.estop = false;
      this.heading = 0;
      this.gYaw = 0;
      this.gPitch = 0;
      this.vx = 0; this.vy = 0; this.wz = 0; // 云台系实测
      this.battery = 24800;
      this.temp = 36;
      this.lossRate = 0.01;
      this.tx_ok = 0; this.tx_fail = 0; this.rx_count = 0;
      this.lossWin = [];
      this.t = 0;
      this._acc = { status: 0, link: 0 };
    }
    receive(u8) {
      // 模拟无线丢包: 逐帧丢 (这里按 write 调用粒度丢弃, 一次 write = 一帧)
      const lost = Math.random() < this.lossRate;
      this.lossWin.push(lost ? 1 : 0);
      if (this.lossWin.length > 60) this.lossWin.shift();
      if (lost) { this.tx_fail = (this.tx_fail + 1) & 0xFFFF; return; }
      this.tx_ok = (this.tx_ok + 1) & 0xFFFF;
      this.parser.push(u8);
    }
    _send(cmd, obj) {
      this.rx_count = (this.rx_count + 1) & 0xFFFF;
      this.emit(this.enc.encode(cmd, obj));
    }
    _onFrame(f) {
      const p = f.payload;
      if (!p) return;
      switch (f.cmd) {
        case L.CMD.CHASSIS_CMD:
          this.cmd = p; this.lastCmd = performance.now();
          if (p.flags & L.FLAG.ESTOP) this.estop = true;
          break;
        case L.CMD.ESTOP:
          this.estop = !!p.active;
          break;
        case L.CMD.HEARTBEAT:
          this._send(L.CMD.HEARTBEAT, { timestamp: p.timestamp, src: 2, state: this.estop ? 2 : this._failsafe() ? 1 : 0 });
          break;
        case L.CMD.PARAM_SET: {
          const ok = Object.prototype.hasOwnProperty.call(this.params, p.param_id);
          if (ok) this.params[p.param_id] = p.value;
          this._send(L.CMD.ACK, { cmd_id: f.cmd, seq: f.seq, result: ok ? 0 : 1 });
          break;
        }
        default: break;
      }
    }
    _failsafe() { return performance.now() - this.lastCmd > this.params[5]; }

    step(dt) {
      this.t += dt;
      const c = this.cmd;
      const fs = this._failsafe();
      const active = c && !fs && !this.estop && (c.flags & L.FLAG.ENABLE) && c.mode !== L.MODE.RELAX;
      const maxV = this.params[1], maxW = this.params[2] / 1000, spinW = this.params[3] / 1000, acc = this.params[4];

      let tvx = 0, tvy = 0, twz = 0;
      if (active) {
        tvx = Math.max(-maxV, Math.min(maxV, c.vx));
        tvy = Math.max(-maxV, Math.min(maxV, c.vy));
        if (c.mode === L.MODE.PRECISE) { tvx *= 0.3; tvy *= 0.3; }
        // 云台: 世界系角度目标, 限速 720°/s
        const yawT = (c.yaw / 100) * DEG;
        const err = wrapPi(yawT - this.gYaw);
        this.gYaw = wrapPi(this.gYaw + Math.max(-12.5 * dt, Math.min(12.5 * dt, err)));
        this.gPitch = approach(this.gPitch, (c.pitch / 100) * DEG, 6 * dt);
        switch (c.mode) {
          case L.MODE.FOLLOW:
          case L.MODE.PRECISE:
          case L.MODE.AUTO:
            twz = Math.max(-maxW, Math.min(maxW, 6 * wrapPi(this.gYaw - this.heading)));
            break;
          case L.MODE.SPIN: twz = spinW; break;
          case L.MODE.INDEPENDENT: twz = Math.max(-maxW, Math.min(maxW, c.wz / 1000)); break;
          default: break;
        }
      }
      const brake = active ? 1 : 2.5;
      this.vx = approach(this.vx, tvx, acc * brake * dt);
      this.vy = approach(this.vy, tvy, acc * brake * dt);
      this.wz = approach(this.wz, twz, 25 * brake * dt);
      this.heading = wrapPi(this.heading + this.wz * dt);

      // 电池/温度
      const load = (Math.abs(this.vx) + Math.abs(this.vy)) / 3000 + Math.abs(this.wz) / 8;
      this.battery = Math.max(21000, this.battery - load * dt * 4 + (Math.random() - 0.5) * 6);
      this.temp += ((36 + load * 12) - this.temp) * dt * 0.05;

      this._acc.status += dt;
      if (this._acc.status >= 0.05) {
        this._acc.status = 0;
        let err = 0;
        if (fs) err |= 1 << 3;
        if (this.battery < 22200) err |= 1 << 1;
        const flags = (active ? L.FLAG.ENABLE : 0) | (c ? c.flags & (L.FLAG.FRICTION | L.FLAG.FIRE | L.FLAG.AIM) : 0) | (this.estop ? L.FLAG.ESTOP : 0);
        this._send(L.CMD.CAR_STATUS, {
          mode: c ? c.mode : 0, flags, battery_mv: this.battery,
          vx: this.vx, vy: this.vy, wz: this.wz * 1000,
          heading: (this.heading / DEG) * 100, gimbal_yaw: (this.gYaw / DEG) * 100, gimbal_pitch: (this.gPitch / DEG) * 100,
          err_code: err, temp: this.temp, cpu_load: 18 + Math.random() * 8,
        });
      }
      this._acc.link += dt;
      if (this._acc.link >= 0.2) {
        this._acc.link = 0;
        const loss = this.lossWin.length ? (1000 * this.lossWin.reduce((a, b) => a + b, 0)) / this.lossWin.length : 0;
        this.rx_count = (this.rx_count + 1) & 0xFFFF;
        this.emit(this.enc.encode(L.CMD.LINK_STATUS, {
          rssi: -42 - 6 * Math.sin(this.t * 0.4) - Math.random() * 4, channel: 1, peer_online: 1,
          tx_ok: this.tx_ok, tx_fail: this.tx_fail, rx_count: this.rx_count, loss_permille: loss,
        }));
      }
    }
  }

  class SimTransport {
    constructor() {
      this.name = 'sim';
      this.isOpen = false;
      this._data = () => {};
      this._close = () => {};
      this.car = null;
      this.latency = 4; // ms 单向
    }
    onData(cb) { this._data = cb; }
    onClose(cb) { this._close = cb; }
    async connect() {
      this.car = new SimCar((u8) => {
        // 模拟串口分片: 随机切成 1-3 段送达, 用于验证粘包/半包处理
        const cut = Math.random() < 0.3 ? 1 + Math.floor(Math.random() * (u8.length - 1)) : u8.length;
        setTimeout(() => {
          if (!this.isOpen) return;
          this._data(u8.slice(0, cut));
          if (cut < u8.length) this._data(u8.slice(cut));
        }, this.latency);
      });
      this.isOpen = true;
      let last = performance.now();
      this._timer = setInterval(() => {
        const now = performance.now();
        this.car.step(Math.min(0.05, (now - last) / 1000));
        last = now;
      }, 10);
      return '模拟车 (SimCar)';
    }
    write(u8) {
      if (!this.isOpen) return false;
      const copy = u8.slice();
      setTimeout(() => this.isOpen && this.car.receive(copy), this.latency);
      return true;
    }
    async disconnect() {
      this.isOpen = false;
      clearInterval(this._timer);
      this.car = null;
    }
  }

  window.Transports = { SerialTransport, SimTransport, SimCar };
})();
