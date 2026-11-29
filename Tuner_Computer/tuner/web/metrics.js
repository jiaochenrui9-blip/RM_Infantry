// 响应分析（纯函数，浏览器和 tests/test_metrics.mjs 共用）。t 是车端时间（ms），各数组等长。

function mean(a, i0, i1) {
  let s = 0;
  for (let i = i0; i < i1; i++) s += a[i];
  return i1 > i0 ? s / (i1 - i0) : NaN;
}

function changes(cmd) {
  let lo = Infinity, hi = -Infinity;
  for (const v of cmd) { if (v < lo) lo = v; if (v > hi) hi = v; }
  const eps = Math.max(1e-6, (hi - lo) * 1e-3);
  const idx = [];
  for (let i = 1; i < cmd.length; i++) if (Math.abs(cmd[i] - cmd[i - 1]) > eps) idx.push(i);
  return idx;
}

// 阶跃：取窗口里指令的第一次跳变，分析到下一次跳变（或窗口结束）为止。
// 进度、超调、稳定都对着新指令算；起点用跳变前 5 个点的实际值，原来有稳态误差也不影响上升时间。
// band 是“稳定”的最小绝对误差带，和 2% 阶跃量取大的。
export function analyzeStep({ t, cmd, act, ramp = null, cur = null, limit = 0, band = 0 }) {
  const n = t.length;
  const jumps = changes(cmd);
  if (n < 10 || !jumps.length) return null;
  const k = jumps[0];
  const e = jumps.length > 1 ? jumps[1] : n;
  if (e - k < 5) return null;
  const from = cmd[k - 1], to = cmd[k], delta = to - from;
  const mag = Math.abs(delta), sgn = Math.sign(delta);
  const t0 = t[k];
  const y0 = mean(act, Math.max(0, k - 5), k);
  const r = { kind: "step", from, to, delta, t0, window: t[e - 1] - t0 };

  if (ramp) {
    const tol = Math.max(1e-4, mag * 1e-4);
    let ri = -1;
    for (let i = k; i < e; i++) if (Math.abs(ramp[i] - to) <= tol) { ri = i; break; }
    r.rampTime = ri >= 0 ? t[ri] - t0 : null;
    let fe = 0;
    for (let i = k; i < (ri >= 0 ? ri + 1 : e); i++) fe = Math.max(fe, Math.abs(ramp[i] - act[i]));
    r.followErr = fe;
  }

  const full = to - y0;
  let t10 = null, t90 = null;
  if (Math.abs(full) > 1e-9) {
    for (let i = k; i < e; i++) {
      const p = (act[i] - y0) / full;
      if (t10 === null && p >= 0.1) t10 = t[i];
      if (p >= 0.9) { t90 = t[i]; break; }
    }
  }
  r.rise = t10 !== null && t90 !== null ? t90 - t10 : null;
  r.reach = t90 !== null ? t90 - t0 : null;

  let peak = -Infinity, ip = k;
  for (let i = k; i < e; i++) {
    const o = (act[i] - to) * sgn;
    if (o > peak) { peak = o; ip = i; }
  }
  r.overshoot = Math.max(0, peak);
  r.overshootPct = mag > 0 ? (r.overshoot / mag) * 100 : 0;
  r.peakTime = t[ip] - t0;

  r.band = Math.max(band, 0.02 * mag);
  let last = -1;
  for (let i = e - 1; i >= k; i--) if (Math.abs(act[i] - to) > r.band) { last = i; break; }
  r.settle = last < 0 ? 0 : last + 1 < e ? t[last + 1] - t0 : null;   // null：窗口里没稳定下来

  const s0 = Math.max(k, e - Math.max(5, Math.floor((e - k) * 0.2)));
  r.steadyErr = to - mean(act, s0, e);

  if (cur) {
    let pk = 0, sat = 0;
    for (let i = k; i < e; i++) {
      const c = Math.abs(cur[i]);
      if (c > pk) pk = c;
      if (limit > 0 && c >= 0.98 * limit) sat++;
    }
    r.curPeak = pk;
    r.curSat = limit > 0 ? (sat / (e - k)) * 100 : null;
  }
  return r;
}

// 正弦：x ≈ a·sin(ωt) + b·cos(ωt) + c 最小二乘，只用整数个周期；三个周期以上时丢掉第一个周期（过渡过程）。
// 增益 = 实际幅值 / 指令幅值，相位 = 实际 − 指令（负的是滞后）。
export function analyzeSine({ t, cmd, act, freq }) {
  const n = t.length;
  if (n < 20 || !(freq > 0)) return null;
  const T = 1000 / freq;
  let i0 = 0;
  if ((t[n - 1] - t[0]) / T >= 3) while (i0 < n && t[i0] < t[0] + T) i0++;
  const periods = Math.floor((t[n - 1] - t[i0]) / T);
  if (periods < 1) return null;
  const tEnd = t[i0] + periods * T;
  let i1 = i0;
  while (i1 < n && t[i1] < tEnd) i1++;
  if (i1 - i0 < 10) return null;

  const w = (2 * Math.PI) / T;
  const fit = (x) => {
    // 正规方程 [ss sc s; sc cc c; s c 1] · [a b c]ᵀ = [xs xc x]ᵀ
    let ss = 0, sc = 0, cc = 0, s1 = 0, c1 = 0, m = 0, xs = 0, xc = 0, x1 = 0;
    for (let i = i0; i < i1; i++) {
      const s = Math.sin(w * t[i]), c = Math.cos(w * t[i]);
      ss += s * s; sc += s * c; cc += c * c; s1 += s; c1 += c; m++;
      xs += x[i] * s; xc += x[i] * c; x1 += x[i];
    }
    const A = [[ss, sc, s1], [sc, cc, c1], [s1, c1, m]], B = [xs, xc, x1];
    for (let col = 0; col < 3; col++) {
      let piv = col;
      for (let r = col + 1; r < 3; r++) if (Math.abs(A[r][col]) > Math.abs(A[piv][col])) piv = r;
      [A[col], A[piv]] = [A[piv], A[col]];
      [B[col], B[piv]] = [B[piv], B[col]];
      for (let r = col + 1; r < 3; r++) {
        const f = A[r][col] / A[col][col];
        for (let k = col; k < 3; k++) A[r][k] -= f * A[col][k];
        B[r] -= f * B[col];
      }
    }
    const sol = [0, 0, 0];
    for (let r = 2; r >= 0; r--) {
      let s = B[r];
      for (let k = r + 1; k < 3; k++) s -= A[r][k] * sol[k];
      sol[r] = s / A[r][r];
    }
    return { amp: Math.hypot(sol[0], sol[1]), phase: Math.atan2(sol[1], sol[0]) };
  };
  const u = fit(cmd), y = fit(act);
  if (!(u.amp > 0)) return null;
  let ph = ((y.phase - u.phase) * 180) / Math.PI;
  ph = ((ph + 540) % 360) - 180;
  const gain = y.amp / u.amp;
  return { kind: "sine", freq, gain, gainDb: 20 * Math.log10(gain), phase: ph, periods, cmdAmp: u.amp };
}
