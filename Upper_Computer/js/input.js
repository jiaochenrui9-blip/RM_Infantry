/*
 * 输入层: 键盘 / 鼠标 (Pointer Lock) / 虚拟摇杆 / 手柄 (Gamepad API)
 */
(function () {
  'use strict';

  const CODE_MAP = {
    KeyW: 'W', KeyS: 'S', KeyA: 'A', KeyD: 'D', ShiftLeft: 'SHIFT', ShiftRight: 'SHIFT',
    ControlLeft: 'CTRL', ControlRight: 'CTRL', KeyQ: 'Q', KeyE: 'E', KeyR: 'R', KeyF: 'F',
    KeyG: 'G', KeyZ: 'Z', KeyX: 'X', KeyC: 'C', KeyV: 'V', KeyB: 'B',
    Space: 'SPACE', Digit1: '1', Digit2: '2', Digit3: '3', Digit4: '4', Digit5: '5', Digit6: '6',
    Escape: 'ESC', Backquote: '`',
  };

  class InputManager {
    constructor(lockTarget) {
      this.lockTarget = lockTarget;
      this.keys = new Set();
      this.mouse = { dx: 0, dy: 0, wheel: 0, l: false, r: false, lDown: 0 };
      this.locked = false;
      this.enabledKb = true;
      this.listeners = {};
      this.joy = { x: 0, y: 0, active: false }; // 虚拟摇杆 (-1..1)
      this.pad = null; // 手柄快照
      this._bind();
    }
    on(ev, cb) { (this.listeners[ev] = this.listeners[ev] || []).push(cb); }
    _emit(ev, a) { (this.listeners[ev] || []).forEach((cb) => cb(a)); }

    _isTyping(e) {
      const t = e.target;
      return t && (t.tagName === 'INPUT' && t.type !== 'range' && t.type !== 'checkbox' || t.tagName === 'TEXTAREA' || t.tagName === 'SELECT');
    }

    _bind() {
      window.addEventListener('keydown', (e) => {
        if (this._isTyping(e) || !this.enabledKb) return;
        const k = CODE_MAP[e.code];
        if (!k) return;
        // 阻止 Ctrl+W/S/D 等浏览器快捷键 (Ctrl+W 仅在全屏键盘锁定下可拦截)
        if (k !== 'ESC') e.preventDefault();
        if (!this.keys.has(k)) {
          this.keys.add(k);
          if (!e.repeat) this._emit('press', k);
        }
      }, { capture: true });
      window.addEventListener('keyup', (e) => {
        const k = CODE_MAP[e.code];
        if (!k) return;
        this.keys.delete(k);
        this._emit('release', k);
      }, { capture: true });
      // 失焦: 释放全部按键, 防止"卡键"导致车辆持续运动
      const clear = () => {
        this.keys.clear();
        this.mouse.l = this.mouse.r = false;
        this._emit('blur');
      };
      window.addEventListener('blur', clear);
      document.addEventListener('visibilitychange', () => { if (document.hidden) clear(); });

      const el = this.lockTarget;
      el.addEventListener('mousedown', (e) => {
        if (!this.locked) {
          if (e.button === 0) this.requestLock();
          return;
        }
        if (e.button === 0) { this.mouse.l = true; this.mouse.lDown = performance.now(); }
        if (e.button === 2) this.mouse.r = true;
      });
      window.addEventListener('mouseup', (e) => {
        if (e.button === 0) this.mouse.l = false;
        if (e.button === 2) this.mouse.r = false;
      });
      el.addEventListener('contextmenu', (e) => e.preventDefault());
      document.addEventListener('mousemove', (e) => {
        if (!this.locked) return;
        this.mouse.dx += e.movementX;
        this.mouse.dy += e.movementY;
      });
      el.addEventListener('wheel', (e) => {
        e.preventDefault();
        this.mouse.wheel += Math.sign(e.deltaY);
        this._emit('wheel', Math.sign(e.deltaY));
      }, { passive: false });
      document.addEventListener('pointerlockchange', () => {
        this.locked = document.pointerLockElement === el;
        if (!this.locked) { this.mouse.l = this.mouse.r = false; }
        this._emit('lock', this.locked);
      });
    }

    requestLock() {
      try {
        const p = this.lockTarget.requestPointerLock({ unadjustedMovement: true });
        if (p && p.catch) p.catch(() => this.lockTarget.requestPointerLock());
      } catch (e) { this.lockTarget.requestPointerLock(); }
    }
    exitLock() { if (document.pointerLockElement) document.exitPointerLock(); }

    async fullscreen() {
      const root = document.documentElement;
      if (!document.fullscreenElement) {
        await root.requestFullscreen({ navigationUI: 'hide' });
        // 键盘锁: 全屏下可拦截 Ctrl+W / Esc 等系统快捷键 (Chrome/Edge)
        if (navigator.keyboard && navigator.keyboard.lock) {
          try { await navigator.keyboard.lock(); } catch (e) { /* ignore */ }
        }
      } else {
        if (navigator.keyboard && navigator.keyboard.unlock) navigator.keyboard.unlock();
        await document.exitFullscreen();
      }
    }

    /** 取走本周期鼠标增量 */
    consumeMouse() {
      const m = { dx: this.mouse.dx, dy: this.mouse.dy, wheel: this.mouse.wheel };
      this.mouse.dx = this.mouse.dy = this.mouse.wheel = 0;
      return m;
    }

    pollGamepad(deadzone) {
      const pads = navigator.getGamepads ? navigator.getGamepads() : [];
      const g = Array.from(pads || []).find((p) => p && p.connected);
      if (!g) { this.pad = null; return null; }
      const dz = (v) => (Math.abs(v) < deadzone ? 0 : (v - Math.sign(v) * deadzone) / (1 - deadzone));
      const b = (i) => !!(g.buttons[i] && g.buttons[i].pressed);
      this.pad = {
        id: g.id,
        lx: dz(g.axes[0] || 0), ly: dz(g.axes[1] || 0),
        rx: dz(g.axes[2] || 0), ry: dz(g.axes[3] || 0),
        lt: g.buttons[6] ? g.buttons[6].value : 0, rt: g.buttons[7] ? g.buttons[7].value : 0,
        lb: b(4), rb: b(5), a: b(0), bBtn: b(1), x: b(2), y: b(3), start: b(9), back: b(8),
      };
      return this.pad;
    }
  }

  /* 虚拟摇杆 (鼠标/触屏拖拽) */
  class VirtualStick {
    constructor(canvas, state, onChange) {
      this.c = canvas; this.ctx = canvas.getContext('2d'); this.s = state; this.onChange = onChange;
      const pos = (e) => {
        const r = canvas.getBoundingClientRect();
        const cx = r.width / 2, cy = r.height / 2, R = r.width / 2 - 14;
        let x = (e.clientX - r.left - cx) / R, y = (e.clientY - r.top - cy) / R;
        const m = Math.hypot(x, y);
        if (m > 1) { x /= m; y /= m; }
        this.s.x = x; this.s.y = y;
      };
      canvas.addEventListener('pointerdown', (e) => { canvas.setPointerCapture(e.pointerId); this.s.active = true; pos(e); this.onChange && this.onChange(); });
      canvas.addEventListener('pointermove', (e) => { if (this.s.active) pos(e); });
      const up = () => { this.s.active = false; this.s.x = this.s.y = 0; this.onChange && this.onChange(); };
      canvas.addEventListener('pointerup', up);
      canvas.addEventListener('pointercancel', up);
    }
    draw(accent) {
      const c = this.c, dpr = window.devicePixelRatio || 1;
      const w = c.clientWidth, h = c.clientHeight;
      if (c.width !== w * dpr) { c.width = w * dpr; c.height = h * dpr; }
      const g = this.ctx;
      g.setTransform(dpr, 0, 0, dpr, 0, 0);
      g.clearRect(0, 0, w, h);
      const cx = w / 2, cy = h / 2, R = w / 2 - 14;
      g.strokeStyle = 'rgba(140,170,210,.25)'; g.lineWidth = 1;
      for (let i = 1; i <= 3; i++) { g.beginPath(); g.arc(cx, cy, (R * i) / 3, 0, Math.PI * 2); g.stroke(); }
      g.beginPath(); g.moveTo(cx - R, cy); g.lineTo(cx + R, cy); g.moveTo(cx, cy - R); g.lineTo(cx, cy + R); g.stroke();
      const kx = cx + this.s.x * R, ky = cy + this.s.y * R;
      if (this.s.active) {
        g.strokeStyle = accent; g.lineWidth = 2; g.beginPath(); g.moveTo(cx, cy); g.lineTo(kx, ky); g.stroke();
      }
      const grd = g.createRadialGradient(kx - 4, ky - 4, 2, kx, ky, 16);
      grd.addColorStop(0, '#fff'); grd.addColorStop(1, accent);
      g.fillStyle = grd; g.shadowColor = accent; g.shadowBlur = this.s.active ? 18 : 6;
      g.beginPath(); g.arc(kx, ky, 13, 0, Math.PI * 2); g.fill(); g.shadowBlur = 0;
    }
  }

  window.InputManager = InputManager;
  window.VirtualStick = VirtualStick;
})();
