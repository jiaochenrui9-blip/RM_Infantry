/*
 * 传输层: 串口 (Web Serial, 连接发射端 ESP32) / UDP (树莓派, 只有桌面版) / 内置模拟车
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

  /* ===================== UDP → 树莓派上的 pi_bridge (Wireless/Pi_Bridge) =====================
   * 页面里发不了 UDP, 收发在 Electron 主进程, 经 electron/preload.js 的 window.rmUdp。
   * 一个 UDP 包就是一整帧: write 一次发一个包 (pi_bridge 按长度把关, 一个包里拼两帧会整包丢掉)。
   * UDP 没有连接: 对方没开、断网都不报错, 只是收不到数据, 所以不会自己断开。 */
  class UdpTransport {
    constructor(host, port) {
      this.name = 'udp';
      this.host = host;
      this.port = port;
      this.isOpen = false;
      this._data = () => {};
    }
    static supported() { return 'rmUdp' in window; }
    onData(cb) { this._data = cb; }
    onClose() {} // 不会自己断开
    async connect() {
      this.ip = await window.rmUdp.open(this.host, this.port); // 解析出的 IP, 取画面也用它
      window.rmUdp.onData((u8) => { if (this.isOpen) this._data(u8); });
      this.isOpen = true;
      return `UDP ${this.host} (${this.ip}):${this.port}`;
    }
    write(u8) {
      if (!this.isOpen) return false;
      window.rmUdp.send(u8);
      return true;
    }
    async disconnect() {
      this.isOpen = false;
      await window.rmUdp.close();
    }
  }

  /* ===================== 模拟车 =====================
   * 照 C 板 (Gimbal_test_JM 的 robot_cmd + Shared/Link/pc_link) 写: 收控制帧、急停、心跳,
   * 回 CAR_STATUS / 心跳 / 急停应答; 同时扮演桥端 ESP32 发 LINK_STATUS。全部走真实协议字节流。
   * 整车无力的条件和 C 板一样: 100 ms 没收到控制帧、急停锁着、没 ENABLE、mode 不在 1~4、IMU 没好。
   * C 板不填的字段 (电池、速度、温度、CPU) 也填 0; 底盘平移 C 板不知道, 不模拟。
   */
  const SIM = {
    TIMEOUT_MS: 100,        // pc_link.h 的 PC_LINK_TIMEOUT_MS
    IMU_READY_S: 2,         // 连上后这么久 IMU 才算好 (实车是上电后升温、标定, 要更久), 这之前选模式车不进
    GIMBAL_DPS: 100,        // 云台斜坡最大速度 (gimbal_config.h 0.1 °/ms)
    PITCH_MIN: -13.9,       // pitch 软限位, 编码器角 (gimbal_config.h)
    PITCH_MAX: 5.7,
    FOLLOW_KP: 3,           // 底盘跟随: wz = KP × 云台相对底盘的角 (chassis_config.h)
    FOLLOW_MAX_DPS: 180,
    SPIN_DPS: 250,          // 小陀螺, 逆时针
    WZ_ACC_DPS2: 720,
  };
  const wrap180 = (d) => ((d + 180) % 360 + 360) % 360 - 180;
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const approach = (cur, tgt, step) => (cur < tgt ? Math.min(tgt, cur + step) : Math.max(tgt, cur - step));

  class SimCar {
    constructor(emit) {
      this.emit = emit; // emit(Uint8Array) -> 送往上位机
      this.enc = new L.Encoder();
      this.parser = new L.Parser((f) => this._onFrame(f));
      this.cmd = null;
      this.lastCmd = 0;
      this.estop = false;
      this.active = false;
      this.heading = 0;   // 底盘对地航向, °
      this.gYaw = 0;      // 云台 yaw 对地角, °
      this.gPitch = -8;   // 云台 pitch 编码器角, °; 无力时停在原地 (静摩擦撑得住)
      this.wz = 0;        // 底盘角速度, °/s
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
          this._send(L.CMD.ACK, { cmd_id: f.cmd, seq: f.seq, result: 0 });
          break;
        case L.CMD.HEARTBEAT:
          if (p.src === 0) this._send(L.CMD.HEARTBEAT, { timestamp: p.timestamp, src: 2, state: this.active ? 0 : 2 });
          break;
        default: break;
      }
    }

    step(dt) {
      this.t += dt;
      const c = this.cmd;
      const online = !!c && performance.now() - this.lastCmd <= SIM.TIMEOUT_MS;
      const imuValid = this.t >= SIM.IMU_READY_S;
      const active = online && !this.estop && imuValid && (c.flags & L.FLAG.ENABLE) !== 0 && c.mode >= 1 && c.mode <= 4;
      this.active = active;

      // 云台: 使能时按斜坡转向目标 (yaw 对地角; pitch 编码器角, 目标限在软限位里), 无力时停在原地
      if (active) {
        const step = SIM.GIMBAL_DPS * dt;
        this.gYaw = wrap180(this.gYaw + clamp(wrap180(c.yaw / 100 - this.gYaw), -step, step));
        this.gPitch = approach(this.gPitch, clamp(c.pitch / 100, SIM.PITCH_MIN, SIM.PITCH_MAX), step);
      }

      // 底盘只转: 跟随按云台相对底盘的角转, 小陀螺定速, 不跟随不转
      let wzT = 0;
      if (active) {
        if (c.mode === L.MODE.SPIN) wzT = SIM.SPIN_DPS;
        else if (c.mode !== L.MODE.INDEPENDENT) wzT = clamp(SIM.FOLLOW_KP * wrap180(this.gYaw - this.heading), -SIM.FOLLOW_MAX_DPS, SIM.FOLLOW_MAX_DPS);
      }
      this.wz = approach(this.wz, wzT, SIM.WZ_ACC_DPS2 * dt);
      this.heading = wrap180(this.heading + this.wz * dt);

      this._acc.status += dt;
      if (this._acc.status >= 0.05) {
        this._acc.status = 0;
        this._send(L.CMD.CAR_STATUS, {
          mode: active ? c.mode : L.MODE.RELAX,
          flags: (active ? L.FLAG.ENABLE : 0) | (this.estop ? L.FLAG.ESTOP : 0),
          heading: this.heading * 100, gimbal_yaw: this.gYaw * 100, gimbal_pitch: this.gPitch * 100,
          err_code: 0,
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

  window.Transports = { SerialTransport, UdpTransport, SimTransport, SimCar };
})();
