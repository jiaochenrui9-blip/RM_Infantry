/*
 * RM-Link 协议 (JS 实现) —— 与 firmware 下各工程的 rm_link_protocol.h 一一对应
 *
 * 帧格式 (小端, 参考 RM 裁判系统帧):
 *   [0]     SOF       0xA5
 *   [1..2]  data_len  uint16  (仅 data 段长度)
 *   [3]     seq       uint8   (发送方自增)
 *   [4]     CRC8      对 [0..3] 计算, CRC-8/MAXIM, init 0xFF
 *   [5..6]  cmd_id    uint16
 *   [7..]   data      data_len 字节
 *   [末2]   CRC16     对 [0 .. 7+len-1] 计算, CRC-16/MCRF4XX (poly 0x8408 反射, init 0xFFFF)
 * 帧总长 = data_len + 9
 *
 * 同时支持浏览器 (window.RMLink) 与 Node (module.exports)。
 */
(function (root) {
  'use strict';

  const SOF = 0xA5;
  const HEADER_LEN = 5;
  const OVERHEAD = 9;
  const MAX_DATA_LEN = 64; // ESP-NOW 单包 ≤250B, 预留余量

  const CMD = {
    HEARTBEAT:   0x0001, // PC<->Car  心跳 (车端原样回显 timestamp 用于测 RTT)
    ESTOP:       0x0002, // PC->Car   急停/解除
    RC_INPUT:    0x0101, // PC->Car   原始键鼠 (RM 键位位图)
    CHASSIS_CMD: 0x0102, // PC->Car   运动指令 (主控制帧)
    CAR_STATUS:  0x0201, // Car->PC   车辆状态反馈
    LINK_STATUS: 0x0202, // Bridge->PC 无线链路状态 (由发射端 ESP32 生成)
    PARAM_SET:   0x0301, // PC->Car   参数设置
    ACK:         0x0302, // Car->PC   应答
  };

  const MODE = {
    RELAX: 0,       // 无力 (所有输出为 0)
    FOLLOW: 1,      // 底盘跟随云台
    SPIN: 2,        // 小陀螺
    INDEPENDENT: 3, // 底盘独立 (Q/E 自转, 云台不影响底盘)
    PRECISE: 4,     // 精准低速
    AUTO: 5,        // 自主/自瞄 (保留, 由车端决定)
  };

  const FLAG = {
    ENABLE: 1 << 0,
    FRICTION: 1 << 1,
    FIRE: 1 << 2,
    AIM: 1 << 3,
    ESTOP: 1 << 4,
  };

  // RM 键位位图顺序
  const KEY_BITS = ['W', 'S', 'A', 'D', 'SHIFT', 'CTRL', 'Q', 'E', 'R', 'F', 'G', 'Z', 'X', 'C', 'V', 'B'];

  const PARAM = {
    MAX_SPEED: 1,    // mm/s
    MAX_WZ: 2,       // mrad/s
    SPIN_WZ: 3,      // mrad/s
    ACCEL: 4,        // mm/s^2
    FAILSAFE_MS: 5,  // ms
  };

  /* ---------------- CRC ---------------- */
  const CRC8_TABLE = new Uint8Array(256);
  const CRC16_TABLE = new Uint16Array(256);
  (function buildTables() {
    for (let i = 0; i < 256; i++) {
      let c = i;
      for (let b = 0; b < 8; b++) c = (c & 1) ? (c >>> 1) ^ 0x8C : c >>> 1;
      CRC8_TABLE[i] = c;
      let d = i;
      for (let b = 0; b < 8; b++) d = (d & 1) ? (d >>> 1) ^ 0x8408 : d >>> 1;
      CRC16_TABLE[i] = d;
    }
  })();

  function crc8(buf, start, len, init) {
    let c = init === undefined ? 0xFF : init;
    for (let i = start; i < start + len; i++) c = CRC8_TABLE[(c ^ buf[i]) & 0xFF];
    return c;
  }
  function crc16(buf, start, len, init) {
    let c = init === undefined ? 0xFFFF : init;
    for (let i = start; i < start + len; i++) c = ((c >>> 8) ^ CRC16_TABLE[(c ^ buf[i]) & 0xFF]) & 0xFFFF;
    return c;
  }

  /* ---------------- 负载定义 ---------------- */
  // 字段类型: u8 i8 u16 i16 u32 i32
  const SIZES = { u8: 1, i8: 1, u16: 2, i16: 2, u32: 4, i32: 4 };
  const SCHEMA = {
    [CMD.HEARTBEAT]: [['timestamp', 'u32'], ['src', 'u8'], ['state', 'u8']],
    [CMD.ESTOP]: [['active', 'u8'], ['reason', 'u8']],
    [CMD.RC_INPUT]: [['mouse_x', 'i16'], ['mouse_y', 'i16'], ['mouse_z', 'i16'], ['press_l', 'u8'], ['press_r', 'u8'], ['keys', 'u16'], ['reserved', 'u16']],
    [CMD.CHASSIS_CMD]: [['mode', 'u8'], ['flags', 'u8'], ['vx', 'i16'], ['vy', 'i16'], ['wz', 'i16'], ['yaw', 'i16'], ['pitch', 'i16'], ['speed_level', 'u8'], ['shoot', 'u8'], ['reserved', 'u16']],
    [CMD.CAR_STATUS]: [['mode', 'u8'], ['flags', 'u8'], ['battery_mv', 'u16'], ['vx', 'i16'], ['vy', 'i16'], ['wz', 'i16'], ['heading', 'i16'], ['gimbal_yaw', 'i16'], ['gimbal_pitch', 'i16'], ['err_code', 'u16'], ['temp', 'i8'], ['cpu_load', 'u8']],
    [CMD.LINK_STATUS]: [['rssi', 'i8'], ['channel', 'u8'], ['peer_online', 'u8'], ['reserved', 'u8'], ['tx_ok', 'u16'], ['tx_fail', 'u16'], ['rx_count', 'u16'], ['loss_permille', 'u16']],
    [CMD.PARAM_SET]: [['param_id', 'u16'], ['value', 'i32']],
    [CMD.ACK]: [['cmd_id', 'u16'], ['seq', 'u8'], ['result', 'u8']],
  };
  const SCHEMA_LEN = {};
  for (const k in SCHEMA) SCHEMA_LEN[k] = SCHEMA[k].reduce((s, f) => s + SIZES[f[1]], 0);

  const clampInt = (v, lo, hi) => Math.max(lo, Math.min(hi, Math.round(v || 0)));
  const RANGE = { u8: [0, 255], i8: [-128, 127], u16: [0, 65535], i16: [-32768, 32767], u32: [0, 4294967295], i32: [-2147483648, 2147483647] };

  function encodePayload(cmd, obj) {
    const schema = SCHEMA[cmd];
    if (!schema) throw new Error('unknown cmd 0x' + cmd.toString(16));
    const out = new Uint8Array(SCHEMA_LEN[cmd]);
    const dv = new DataView(out.buffer);
    let o = 0;
    for (const [name, t] of schema) {
      const r = RANGE[t];
      const v = t === 'u32' ? Math.max(0, Math.min(r[1], Math.floor(obj[name] || 0))) : clampInt(obj[name], r[0], r[1]);
      switch (t) {
        case 'u8': dv.setUint8(o, v); break;
        case 'i8': dv.setInt8(o, v); break;
        case 'u16': dv.setUint16(o, v, true); break;
        case 'i16': dv.setInt16(o, v, true); break;
        case 'u32': dv.setUint32(o, v >>> 0, true); break;
        case 'i32': dv.setInt32(o, v, true); break;
      }
      o += SIZES[t];
    }
    return out;
  }

  function decodePayload(cmd, data) {
    const schema = SCHEMA[cmd];
    if (!schema || data.length < SCHEMA_LEN[cmd]) return null;
    const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
    const obj = {};
    let o = 0;
    for (const [name, t] of schema) {
      switch (t) {
        case 'u8': obj[name] = dv.getUint8(o); break;
        case 'i8': obj[name] = dv.getInt8(o); break;
        case 'u16': obj[name] = dv.getUint16(o, true); break;
        case 'i16': obj[name] = dv.getInt16(o, true); break;
        case 'u32': obj[name] = dv.getUint32(o, true); break;
        case 'i32': obj[name] = dv.getInt32(o, true); break;
      }
      o += SIZES[t];
    }
    return obj;
  }

  /* ---------------- 打包 ---------------- */
  function packFrame(cmd, data, seq) {
    const len = data.length;
    if (len > MAX_DATA_LEN) throw new Error('payload too long');
    const f = new Uint8Array(len + OVERHEAD);
    f[0] = SOF;
    f[1] = len & 0xFF;
    f[2] = (len >> 8) & 0xFF;
    f[3] = seq & 0xFF;
    f[4] = crc8(f, 0, 4);
    f[5] = cmd & 0xFF;
    f[6] = (cmd >> 8) & 0xFF;
    f.set(data, 7);
    const c = crc16(f, 0, 7 + len);
    f[7 + len] = c & 0xFF;
    f[8 + len] = (c >> 8) & 0xFF;
    return f;
  }

  class Encoder {
    constructor() { this.seq = 0; }
    encode(cmd, obj) {
      const f = packFrame(cmd, encodePayload(cmd, obj), this.seq);
      this.seq = (this.seq + 1) & 0xFF;
      return f;
    }
  }

  /* ---------------- 流式解析 (状态机, 可抗粘包/半包/噪声) ---------------- */
  class Parser {
    constructor(onFrame) {
      this.onFrame = onFrame;
      this.buf = new Uint8Array(512);
      this.n = 0;
      this.stats = { frames: 0, crc8Err: 0, crc16Err: 0, lenErr: 0, dropped: 0 };
    }
    push(chunk) {
      for (let i = 0; i < chunk.length; i++) this._byte(chunk[i]);
    }
    _byte(b) {
      const buf = this.buf;
      if (this.n === 0) {
        if (b === SOF) buf[this.n++] = b; else this.stats.dropped++;
        return;
      }
      buf[this.n++] = b;
      if (this.n === HEADER_LEN) {
        if (crc8(buf, 0, 4) !== buf[4]) { this.stats.crc8Err++; this._resync(); return; }
        const len = buf[1] | (buf[2] << 8);
        if (len > MAX_DATA_LEN) { this.stats.lenErr++; this._resync(); return; }
        this.need = len + OVERHEAD;
        return;
      }
      if (this.n > HEADER_LEN && this.n === this.need) {
        const len = this.need - OVERHEAD;
        const c = crc16(buf, 0, 7 + len);
        if ((buf[7 + len] | (buf[8 + len] << 8)) !== c) { this.stats.crc16Err++; this._resync(); return; }
        const cmd = buf[5] | (buf[6] << 8);
        const data = buf.slice(7, 7 + len);
        const seq = buf[3];
        const raw = buf.slice(0, this.need);
        this.n = 0;
        this.stats.frames++;
        this.onFrame({ cmd, seq, data, raw, payload: decodePayload(cmd, data) });
      }
    }
    // 校验失败时: 丢掉首字节, 在剩余字节中重新寻找 SOF
    _resync() {
      const rest = this.buf.slice(1, this.n);
      this.n = 0;
      this.need = 0;
      for (let i = 0; i < rest.length; i++) this._byte(rest[i]);
    }
  }

  function keysToMask(set) {
    let m = 0;
    KEY_BITS.forEach((k, i) => { if (set.has(k)) m |= 1 << i; });
    return m;
  }
  function maskToKeys(m) {
    return KEY_BITS.filter((_, i) => m & (1 << i));
  }

  function toHex(u8) {
    return Array.from(u8, (b) => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
  }

  const CMD_NAME = {};
  for (const k in CMD) CMD_NAME[CMD[k]] = k;
  const MODE_NAME = {};
  for (const k in MODE) MODE_NAME[MODE[k]] = k;

  const api = {
    SOF, HEADER_LEN, OVERHEAD, MAX_DATA_LEN, CMD, CMD_NAME, MODE, MODE_NAME, FLAG, KEY_BITS, PARAM,
    SCHEMA, SCHEMA_LEN, crc8, crc16, encodePayload, decodePayload, packFrame,
    Encoder, Parser, keysToMask, maskToKeys, toHex,
  };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.RMLink = api;
})(typeof window !== 'undefined' ? window : globalThis);
