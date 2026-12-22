/*
 * 手柄控制层: 墨将 彩虹2 PRO (XInput 模式, 浏览器 Gamepad API "standard" 映射)
 *
 * 只做"原始手柄 → 归一化状态 + 按键事件", 不碰车辆状态; app.js 决定每个事件干什么。
 * 浏览器与 Node 通用 (tests/gamepad.test.js 用假手柄对象测)。
 *
 * 彩虹2 PRO 在 PC 上请用 XInput 模式 (系统里识别为 "Xbox 360 Controller"),
 * 有线 / 2.4G 接收器都行。Switch Pro 模式 Chrome 也给 standard 映射, 按键按"位置"对应,
 * 同样能用。D-Input 模式不是 standard 映射, 轴/键序号不固定, 这里拒绝使用 (防止扳机轴
 * 静止值不为 0 导致误开火)。
 * 背键 M1–M4 在 XInput 里不单独上报 (出厂 M1 = A, M2 = B), 需要在手柄上 (FN + 背键, 或
 * BIGBIG WON 助手) 映射成别的键: M2 → RB (开火), M1 → LB (瞄准微调), M3 → L3 (加速), M4 → R3 (减速)。
 */
(function (root) {
  'use strict';

  /* standard 映射下的按键序号 (W3C Gamepad 规范, 按位置; 括号里是 Xbox 标签) */
  const BTN = {
    a: 0, b: 1, x: 2, y: 3,        // 下 / 右 / 左 / 上 (A B X Y)
    lb: 4, rb: 5, lt: 6, rt: 7,    // 肩键 / 扳机 (扳机是模拟量)
    back: 8, start: 9,             // View(⧉) / Menu(≡)
    l3: 10, r3: 11,                // 摇杆按下
    up: 12, down: 13, left: 14, right: 15,
    home: 16,                      // XInput 下浏览器通常拿不到
  };
  const BTN_NAMES = Object.keys(BTN);

  const PROFILE = {
    key: 'rainbow2pro',
    name: '墨将 彩虹2 PRO',
    // 霍尔摇杆, 中位很干净, 死区可以给小一点
    deadzone: 0.08,
    expo: 0.35,
    triggerOn: 0.15,      // 扳机超过即视为按下 (霍尔扳机, 有一点余量防抖)
    holdMs: 800,          // 长按判定
  };

  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));

  /** 圆形死区 + 指数曲线: 死区外从 0 平滑起步, 输出模长 ≤ 1, 方向不变 */
  function shapeStick(x, y, deadzone, expo) {
    x = +x || 0; y = +y || 0;
    let m = Math.hypot(x, y);
    if (m <= deadzone) return { x: 0, y: 0 };
    if (m > 1) { x /= m; y /= m; m = 1; }
    let n = (m - deadzone) / (1 - deadzone);           // 0..1
    n = (1 - expo) * n + expo * n * n * n;              // expo: 小推量更细
    const k = n / m;
    return { x: x * k, y: y * k };
  }

  /** 从 navigator.getGamepads() 里挑一个: 优先 standard 映射, 其次第一个已连接的 */
  function pickPad(pads) {
    const list = Array.from(pads || []).filter((p) => p && p.connected);
    return list.find((p) => p.mapping === 'standard') || list[0] || null;
  }

  function btnValue(g, i) {
    const b = g.buttons && g.buttons[i];
    if (!b) return 0;
    return typeof b === 'object' ? (b.value || (b.pressed ? 1 : 0)) : +b;
  }

  /**
   * 把每周期的原始手柄变成: 轴 (已整形) + 按键电平 + 事件
   * 事件: { type: 'press' | 'release' | 'hold', btn }  hold 在按住 holdMs 后触发一次
   *       { type: 'connect', id } / { type: 'disconnect', id } / { type: 'unsupported', id, mapping }
   */
  class PadController {
    constructor(opts) {
      this.opt = Object.assign({}, PROFILE, opts || {});
      this.prev = {};
      this.downAt = {};
      this.held = {};
      this.id = null;          // 当前手柄 id (连着且可用时)
      this.badId = null;       // 已报过"不支持"的 id
      this.raw = null;         // 最近一次原始 Gamepad 对象 (震动要用)
      this.state = null;
    }

    setOptions(o) { Object.assign(this.opt, o); }

    update(gp, now) {
      const o = this.opt;
      const events = [];
      // ---- 连接 / 断开 / 映射检查 ----
      const usable = gp && gp.connected && gp.mapping === 'standard';
      if (gp && gp.connected && !usable && this.badId !== gp.id) {
        this.badId = gp.id;
        events.push({ type: 'unsupported', id: gp.id, mapping: gp.mapping || '' });
      }
      if (!usable) {
        if (this.id) {
          events.push({ type: 'disconnect', id: this.id });
          // 断开时把按住的键都当作松开, 防止"卡键"
          BTN_NAMES.forEach((n) => { if (this.prev[n]) events.push({ type: 'release', btn: n }); });
        }
        this.id = null; this.prev = {}; this.downAt = {}; this.held = {}; this.raw = null;
        this.state = null;
        return { state: null, events };
      }
      if (this.id !== gp.id) {
        if (this.id) events.push({ type: 'disconnect', id: this.id });
        this.id = gp.id; this.badId = null;
        this.prev = {}; this.downAt = {}; this.held = {};
        events.push({ type: 'connect', id: gp.id });
      }
      this.raw = gp;

      // ---- 轴 ----
      const ax = gp.axes || [];
      const l = shapeStick(ax[0], ax[1], o.deadzone, o.expo);
      const r = shapeStick(ax[2], ax[3], o.deadzone, o.expo);
      const lt = clamp(btnValue(gp, BTN.lt), 0, 1);
      const rt = clamp(btnValue(gp, BTN.rt), 0, 1);

      // ---- 按键电平 ----
      const btn = {};
      BTN_NAMES.forEach((n) => {
        if (n === 'lt') btn.lt = lt > o.triggerOn;
        else if (n === 'rt') btn.rt = rt > o.triggerOn;
        else btn[n] = btnValue(gp, BTN[n]) > 0.5;
      });

      // ---- 边沿 / 长按 ----
      BTN_NAMES.forEach((n) => {
        if (btn[n] && !this.prev[n]) { this.downAt[n] = now; this.held[n] = false; events.push({ type: 'press', btn: n }); }
        else if (!btn[n] && this.prev[n]) { events.push({ type: 'release', btn: n }); this.held[n] = false; }
        else if (btn[n] && !this.held[n] && now - this.downAt[n] >= o.holdMs) { this.held[n] = true; events.push({ type: 'hold', btn: n }); }
      });
      this.prev = btn;

      this.state = { id: gp.id, lx: l.x, ly: l.y, rx: r.x, ry: r.y, lt, rt, btn, rawAxes: ax.slice(0, 4) };
      return { state: this.state, events };
    }

    /** 按住时长 (ms), 没按返回 0 */
    heldFor(n, now) { return this.prev[n] ? now - this.downAt[n] : 0; }

    /** 震动反馈; 手柄/浏览器不支持时静默 */
    rumble(ms, strong, weak) {
      const a = this.raw && this.raw.vibrationActuator;
      if (!a || !a.playEffect) return;
      try {
        const p = a.playEffect('dual-rumble', { startDelay: 0, duration: ms, strongMagnitude: strong, weakMagnitude: weak == null ? strong : weak });
        if (p && p.catch) p.catch(() => {});
      } catch (e) { /* ignore */ }
    }
  }

  const api = { BTN, BTN_NAMES, PROFILE, shapeStick, pickPad, PadController };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.RMPad = api;
})(typeof window !== 'undefined' ? window : globalThis);
