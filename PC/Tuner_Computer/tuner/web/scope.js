// 示波器：环形缓冲 + Canvas 绘制。单位相同的通道画在同一栏，各栏各自一个 Y 轴、共用时间轴。
// 时间用车端时间戳（ms），实时模式下右边缘按估出来的车端时钟连续走，画面不会跟着数据包一跳一跳。

const CAP = 200000;                 // 500 Hz 约 6.7 分钟
const PAD = { l: 58, r: 84, t: 6, b: 26 };
const LANE_GAP = 14;
const UNIT_TITLE = { deg: "角度 °", dps: "角速度 °/s", A: "电流 A", rpm: "转速 rpm", raw: "电流 raw",
  "℃": "温度 ℃", "%": "占空比 %", "": "状态" };
const MIN_SPAN = { deg: 0.5, dps: 5, A: 0.05, rpm: 20, raw: 100, "℃": 0.5, "%": 2, "": 1 };

export function niceStep(span, count) {
  const raw = span / Math.max(1, count);
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const m = raw / p;
  return (m <= 1 ? 1 : m <= 2 ? 2 : m <= 5 ? 5 : 10) * p;
}

export function fmtValue(v, unit) {
  if (!Number.isFinite(v)) return "—";
  const a = Math.abs(v);
  const d = unit === "raw" || unit === "rpm" ? (a >= 100 ? 0 : 1)
    : a >= 1000 ? 0 : a >= 100 ? 1 : a >= 10 ? 2 : a >= 1 ? 3 : 4;
  return v.toFixed(d);
}

export class Scope {
  constructor(canvas, tip) {
    this.cv = canvas;
    this.ctx = canvas.getContext("2d");
    this.tip = tip;
    this.t = new Float64Array(CAP);
    this.v = new Float32Array(CAP * 8);
    this.n = 0;
    this.head = 0;
    this.channels = [];
    this.visible = new Array(8).fill(true);
    this.lanes = [];
    this.span = 5000;
    this.live = true;
    this.right = 0;
    this.clock = 0;
    this.lastTs = null;
    this.lastArrive = 0;
    this.prevFrame = 0;
    this.hoverX = null;
    this.cursors = [];
    this.markers = [];
    this.colors = { series: [], surface: "#1a1a19", grid: "#2c2c2a", axis: "#383835", muted: "#898781",
      ink: "#f0efec", ink2: "#c3c2b7", accent: "#3987e5" };
    this.onLiveChange = null;
    this.dirty = true;
    this._drag = null;
    this._bind();
    this._loop = this._loop.bind(this);
    requestAnimationFrame(this._loop);
  }

  // ---------------------------------------------------------------- 数据

  setChannels(chs) {
    this.channels = chs;
    const order = [];
    for (const [, unit] of chs) if (!order.includes(unit)) order.push(unit);
    this.lanes = order.map((unit) => ({
      unit, title: UNIT_TITLE[unit] ?? unit, chans: chs.map((c, i) => (c[1] === unit ? i : -1)).filter((i) => i >= 0),
      lo: 0, hi: 1, init: false, top: 0, h: 0,
    }));
    this.clear();
  }

  setVisible(i, on) { this.visible[i] = on; this.dirty = true; }

  setColors(c) { Object.assign(this.colors, c); this.dirty = true; }

  setSpan(ms) { this.span = Math.min(Math.max(ms, 200), 120000); this.dirty = true; }

  clear() {
    this.n = 0;
    this.head = 0;
    this.lastTs = null;
    this.markers = [];
    this.cursors = [];
    for (const l of this.lanes) l.init = false;
    this.dirty = true;
  }

  push(ts, vals, nch) {
    const now = performance.now();
    for (let j = 0; j < ts.length; j++) {
      const t = ts[j];
      if (this.lastTs !== null) {
        if (t < this.lastTs - 1000) { this.clear(); }       // 车端复位
        else if (t <= this.lastTs) continue;
      }
      const h = this.head;
      this.t[h] = t;
      const base = h * 8, src = j * nch;
      for (let c = 0; c < 8; c++) this.v[base + c] = c < nch ? vals[src + c] : NaN;
      this.head = (h + 1) % CAP;
      if (this.n < CAP) this.n++;
      this.lastTs = t;
    }
    this.lastArrive = now;
    if (this.clock < this.lastTs - 2000 || this.clock > this.lastTs + 2000) this.clock = this.lastTs;
    this.dirty = true;
  }

  _phys(i) { return (this.head - this.n + i + CAP) % CAP; }
  _time(i) { return this.t[this._phys(i)]; }
  _val(i, c) { return this.v[this._phys(i) * 8 + c]; }

  // 第一个时间 ≥ time 的逻辑下标
  _index(time) {
    let lo = 0, hi = this.n;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this._time(mid) < time) lo = mid + 1; else hi = mid;
    }
    return lo;
  }

  nowTs() {
    if (this.lastTs === null) return null;
    return Math.min(this.lastTs + (performance.now() - this.lastArrive), this.lastTs + 100);
  }

  latest(c) { return this.n ? this._val(this.n - 1, c) : NaN; }

  // 时间段 [t0, t1] 的数据拷贝（分析、导出用）
  slice(t0, t1) {
    const i0 = this._index(t0), i1 = this._index(t1 + 1e-6);
    const m = Math.max(0, i1 - i0);
    const t = new Float64Array(m);
    const ch = Array.from({ length: 8 }, () => new Float32Array(m));
    for (let k = 0; k < m; k++) {
      const p = this._phys(i0 + k);
      t[k] = this.t[p];
      for (let c = 0; c < 8; c++) ch[c][k] = this.v[p * 8 + c];
    }
    return { t, ch };
  }

  toCSV() {
    const d = this.slice(-Infinity, Infinity);
    const names = this.channels.map(([n, u]) => (u ? `${n}(${u})` : n));
    const rows = ["车端时间(ms)," + names.join(",")];
    for (let k = 0; k < d.t.length; k++) {
      rows.push(d.t[k] + "," + this.channels.map((_, c) => d.ch[c][k]).join(","));
    }
    return rows.join("\r\n");
  }

  addMarker(t, label) { this.markers.push({ t, label }); this.dirty = true; }

  setLive(on) {
    if (this.live === on) return;
    this.live = on;
    this.cursors = [];
    if (on) this.right = this.clock;
    this.dirty = true;
    this.onLiveChange?.(on);
  }

  // ---------------------------------------------------------------- 交互

  _bind() {
    const cv = this.cv;
    new ResizeObserver(() => { this.dirty = true; }).observe(cv.parentElement);
    cv.addEventListener("pointermove", (e) => {
      this.hoverX = e.offsetX;
      this._hoverY = e.offsetY;
      if (this._drag) {
        const dx = e.offsetX - this._drag.x;
        if (Math.abs(dx) > 3) this._drag.moved = true;
        if (this._drag.moved) {
          if (this.live) this.setLive(false);
          this.right = this._drag.right - (dx / this._plotW()) * this.span;
        }
      }
      this.dirty = true;
    });
    cv.addEventListener("pointerleave", () => { this.hoverX = null; this.dirty = true; });
    cv.addEventListener("pointerdown", (e) => {
      cv.setPointerCapture(e.pointerId);
      this._drag = { x: e.offsetX, right: this.right, moved: false };
    });
    cv.addEventListener("pointerup", (e) => {
      const d = this._drag;
      this._drag = null;
      if (d && !d.moved && !this.live && this.n) {
        const t = this._timeAtX(e.offsetX);
        this.cursors = this.cursors.length >= 2 ? [t] : [...this.cursors, t];
        this.dirty = true;
      }
    });
    cv.addEventListener("dblclick", () => this.setLive(true));
    cv.addEventListener("wheel", (e) => {
      e.preventDefault();
      const f = e.deltaY > 0 ? 1.25 : 0.8;
      if (this.live) { this.setSpan(this.span * f); return; }
      const tc = this._timeAtX(e.offsetX);
      const old = this.span;
      this.setSpan(this.span * f);
      this.right = tc + (this.right - tc) * (this.span / old);
    }, { passive: false });
  }

  _plotW() { return Math.max(10, this.cv.clientWidth - PAD.l - PAD.r); }
  _timeAtX(x) { return this.right - this.span + ((x - PAD.l) / this._plotW()) * this.span; }

  // ---------------------------------------------------------------- 绘制

  _loop(now) {
    requestAnimationFrame(this._loop);
    const dt = this.prevFrame ? now - this.prevFrame : 0;
    this.prevFrame = now;
    if (this.live && this.lastTs !== null) {
      const est = Math.min(this.lastTs + (now - this.lastArrive), this.lastTs + 100);
      this.clock += dt;
      const err = est - this.clock;
      this.clock = Math.abs(err) > 200 ? est : this.clock + err * 0.1;
      if (this.right !== this.clock) { this.right = this.clock; this.dirty = true; }
    }
    if (this.dirty) {
      this.dirty = false;
      this._draw();
    }
  }

  _draw() {
    const cv = this.cv, ctx = this.ctx, C = this.colors;
    const W = cv.clientWidth, H = cv.clientHeight;
    const dpr = window.devicePixelRatio || 1;
    if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
      cv.width = Math.round(W * dpr);
      cv.height = Math.round(H * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    const px = (x) => (Math.round(x * dpr) + 0.5) / dpr;
    const lanes = this.lanes.filter((l) => l.chans.some((c) => this.visible[c]));
    const plotW = this._plotW(), l = PAD.l, r = l + plotW;
    const tR = this.right, tL = tR - this.span;
    const i0 = Math.max(0, this._index(tL) - 1), i1 = Math.min(this.n, this._index(tR) + 1);
    const xOf = (t) => l + ((t - tL) / this.span) * plotW;

    const usable = H - PAD.t - PAD.b - LANE_GAP * Math.max(0, lanes.length - 1);
    const laneH = lanes.length ? usable / lanes.length : 0;
    ctx.font = "11px " + getComputedStyle(cv).fontFamily;
    ctx.textBaseline = "middle";

    lanes.forEach((lane, li) => {
      lane.top = PAD.t + li * (laneH + LANE_GAP);
      lane.h = laneH;
      this._autoRange(lane, i0, i1);
      const yOf = (v) => lane.top + (1 - (v - lane.lo) / (lane.hi - lane.lo)) * lane.h;
      lane.yOf = yOf;

      // 网格、刻度
      const step = niceStep(lane.hi - lane.lo, Math.max(2, Math.floor(lane.h / 42)));
      ctx.lineWidth = 1 / dpr;
      ctx.textAlign = "right";
      for (let v = Math.ceil(lane.lo / step) * step; v <= lane.hi + 1e-9; v += step) {
        const y = px(yOf(v));
        ctx.strokeStyle = Math.abs(v) < step * 1e-6 ? C.axis : C.grid;
        ctx.beginPath(); ctx.moveTo(l, y); ctx.lineTo(r, y); ctx.stroke();
        ctx.fillStyle = C.muted;
        ctx.fillText((Math.abs(v) < step * 1e-6 ? 0 : v).toFixed(Math.max(0, -Math.floor(Math.log10(step) + 1e-9))), l - 8, y);
      }
      ctx.strokeStyle = C.axis;
      ctx.beginPath(); ctx.moveTo(px(l), lane.top); ctx.lineTo(px(l), lane.top + lane.h); ctx.stroke();
      ctx.textAlign = "left";
      ctx.fillStyle = C.ink2;
      ctx.font = "600 11px " + getComputedStyle(cv).fontFamily;
      ctx.fillText(lane.title, l + 8, lane.top + 9);
      ctx.font = "11px " + getComputedStyle(cv).fontFamily;

      // 曲线
      ctx.save();
      ctx.beginPath(); ctx.rect(l, lane.top, plotW, lane.h); ctx.clip();
      ctx.lineWidth = 2; ctx.lineJoin = "round"; ctx.lineCap = "round";
      for (const c of lane.chans) {
        if (!this.visible[c]) continue;
        ctx.strokeStyle = C.series[c];
        this._trace(c, i0, i1, xOf, yOf, plotW);
      }
      ctx.restore();

      // 右边的当前值标签：同一栏不超过 4 条线才标
      const shown = lane.chans.filter((c) => this.visible[c]);
      if (shown.length <= 4 && i1 > i0) {
        const last = i1 - 1;
        const tags = shown.map((c) => ({ c, v: this._val(last, c) })).filter((g) => Number.isFinite(g.v))
          .map((g) => ({ ...g, y: Math.min(Math.max(yOf(g.v), lane.top + 7), lane.top + lane.h - 7) }))
          .sort((a, b) => a.y - b.y);
        for (let k = 1; k < tags.length; k++) tags[k].y = Math.max(tags[k].y, tags[k - 1].y + 14);
        const over = tags.length ? tags[tags.length - 1].y - (lane.top + lane.h - 7) : 0;
        if (over > 0) for (const g of tags) g.y -= over;
        ctx.textAlign = "left";
        for (const g of tags) {
          ctx.strokeStyle = C.series[g.c]; ctx.lineWidth = 2;
          ctx.beginPath(); ctx.moveTo(r + 6, g.y); ctx.lineTo(r + 16, g.y); ctx.stroke();
          ctx.fillStyle = C.ink;
          ctx.fillText(fmtValue(g.v, lane.unit), r + 20, g.y);
        }
      }
    });

    // 时间轴：刻度相对右边缘固定，数据从刻度下面滚过去
    const tstep = niceStep(this.span, Math.max(2, Math.floor(plotW / 110)));
    const baseY = H - PAD.b;
    ctx.textAlign = "center";
    ctx.fillStyle = C.muted;
    ctx.strokeStyle = C.grid;
    ctx.lineWidth = 1 / dpr;
    for (let k = 0; k * tstep <= this.span + 1e-6; k++) {
      const x = px(r - (k * tstep / this.span) * plotW);
      for (const lane of lanes) { ctx.beginPath(); ctx.moveTo(x, lane.top); ctx.lineTo(x, lane.top + lane.h); ctx.stroke(); }
      const s = -(k * tstep) / 1000;
      ctx.fillText(k === 0 ? (this.live ? "现在" : "0 s") : `${s.toFixed(tstep < 1000 ? (tstep < 100 ? 2 : 1) : 0)} s`, x, baseY + 13);
    }

    // 激励标记
    if (lanes.length) {
      const top = lanes[0].top, bottom = lanes[lanes.length - 1].top + lanes[lanes.length - 1].h;
      ctx.textAlign = "left";
      for (const m of this.markers) {
        if (m.t < tL || m.t > tR) continue;
        const x = px(xOf(m.t));
        ctx.strokeStyle = C.axis; ctx.lineWidth = 1 / dpr;
        ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke();
        ctx.fillStyle = C.muted;
        ctx.fillText(m.label, x + 4, bottom - 8);
      }
      // A / B 游标
      this.cursors.forEach((t, k) => {
        const x = px(xOf(t));
        ctx.strokeStyle = C.accent; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(x, top); ctx.lineTo(x, bottom); ctx.stroke();
        ctx.fillStyle = C.accent;
        ctx.font = "600 11px " + getComputedStyle(cv).fontFamily;
        ctx.fillText(k ? "B" : "A", x + 4, top + 9);
        ctx.font = "11px " + getComputedStyle(cv).fontFamily;
      });
      this._hover(lanes, i0, i1, xOf, top, bottom, px);
    }
  }

  _autoRange(lane, i0, i1) {
    let lo = Infinity, hi = -Infinity;
    for (const c of lane.chans) {
      if (!this.visible[c]) continue;
      for (let i = i0; i < i1; i++) {
        const v = this._val(i, c);
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    if (!Number.isFinite(lo)) { if (!lane.init) { lane.lo = -1; lane.hi = 1; } return; }
    const minSpan = MIN_SPAN[lane.unit] ?? 1;
    if (hi - lo < minSpan) { const m = (hi + lo) / 2; lo = m - minSpan / 2; hi = m + minSpan / 2; }
    const pad = (hi - lo) * 0.1;
    lo -= pad; hi += pad;
    if (!lane.init) { lane.lo = lo; lane.hi = hi; lane.init = true; return; }
    // 数据出界立刻放大，范围变小时慢慢收，刻度不会抖
    lane.lo = lo < lane.lo ? lo : lane.lo + (lo - lane.lo) * 0.08;
    lane.hi = hi > lane.hi ? hi : lane.hi + (hi - lane.hi) * 0.08;
    if (Math.abs(lo - lane.lo) > 1e-9 || Math.abs(hi - lane.hi) > 1e-9) this.dirty = true;
  }

  // 一个通道的折线：点比像素多时每列只画最小、最大值（按出现的先后），尖峰不会被抽掉
  _trace(c, i0, i1, xOf, yOf, plotW) {
    const ctx = this.ctx;
    ctx.beginPath();
    let started = false;
    const line = (x, y) => { if (started) ctx.lineTo(x, y); else { ctx.moveTo(x, y); started = true; } };
    if (i1 - i0 <= plotW * 2) {
      for (let i = i0; i < i1; i++) {
        const v = this._val(i, c);
        if (Number.isFinite(v)) line(xOf(this._time(i)), yOf(v)); else started = false;
      }
    } else {
      let col = null, mn = 0, mx = 0, imn = 0, imx = 0, x = 0;
      const flush = () => {
        if (col === null) return;
        if (imn <= imx) { line(x, yOf(mn)); line(x, yOf(mx)); } else { line(x, yOf(mx)); line(x, yOf(mn)); }
      };
      for (let i = i0; i < i1; i++) {
        const v = this._val(i, c);
        if (!Number.isFinite(v)) continue;
        const xi = xOf(this._time(i));
        const cc = Math.floor(xi);
        if (cc !== col) { flush(); col = cc; x = xi; mn = mx = v; imn = imx = i; }
        else { if (v < mn) { mn = v; imn = i; } if (v > mx) { mx = v; imx = i; } }
      }
      flush();
    }
    ctx.stroke();
  }

  _hover(lanes, i0, i1, xOf, top, bottom, px) {
    const ctx = this.ctx, C = this.colors, tip = this.tip;
    const x = this.hoverX;
    if (x === null || x < PAD.l || x > PAD.l + this._plotW() || i1 <= i0) { tip.hidden = true; return; }
    const t = this._timeAtX(x);
    let i = Math.min(Math.max(this._index(t), i0), i1 - 1);
    if (i > i0 && Math.abs(this._time(i - 1) - t) < Math.abs(this._time(i) - t)) i--;
    const ts = this._time(i), xs = px(xOf(ts));
    ctx.strokeStyle = C.axis; ctx.lineWidth = 1 / (window.devicePixelRatio || 1);
    ctx.beginPath(); ctx.moveTo(xs, top); ctx.lineTo(xs, bottom); ctx.stroke();
    const rows = [];
    for (const lane of lanes) {
      for (const c of lane.chans) {
        if (!this.visible[c]) continue;
        const v = this._val(i, c);
        if (!Number.isFinite(v)) continue;
        const y = lane.yOf(v);
        if (y >= lane.top && y <= lane.top + lane.h) {
          ctx.fillStyle = C.surface; ctx.beginPath(); ctx.arc(xs, y, 6, 0, Math.PI * 2); ctx.fill();
          ctx.fillStyle = C.series[c]; ctx.beginPath(); ctx.arc(xs, y, 4, 0, Math.PI * 2); ctx.fill();
        }
        rows.push({ c, v, unit: lane.unit });
      }
    }
    tip.replaceChildren();
    const head = document.createElement("div");
    head.className = "tip-head";
    head.textContent = `车端 ${(ts / 1000).toFixed(3)} s`;
    tip.append(head);
    if (this.cursors.length === 2) {
      const dtm = Math.abs(this.cursors[1] - this.cursors[0]);
      const d = document.createElement("div");
      d.className = "tip-head";
      d.textContent = `A→B ${dtm.toFixed(0)} ms · ${(1000 / dtm).toFixed(2)} Hz`;
      tip.append(d);
    }
    for (const row of rows) {
      const el = document.createElement("div");
      el.className = "tip-row";
      const key = document.createElement("i");
      key.style.background = C.series[row.c];
      const val = document.createElement("b");
      val.textContent = fmtValue(row.v, row.unit);
      const name = document.createElement("span");
      name.textContent = this.channels[row.c][0] + (row.unit ? ` ${row.unit}` : "");
      el.append(key, val, name);
      tip.append(el);
    }
    tip.hidden = false;
    const wrap = this.cv.parentElement.getBoundingClientRect();
    const tw = tip.offsetWidth, th = tip.offsetHeight;
    let left = xs + 16;
    if (left + tw > wrap.width - 4) left = xs - 16 - tw;
    tip.style.left = `${Math.max(4, left)}px`;
    tip.style.top = `${Math.min(Math.max(4, (this._hoverY ?? top) - th / 2), wrap.height - th - 4)}px`;
  }
}
