// 响应分析的测试：node --test tests/test_metrics.mjs（在 Tuner_Computer 目录下）
import { test } from "node:test";
import assert from "node:assert/strict";
import { analyzeStep, analyzeSine } from "../tuner/web/metrics.js";

const range = (n, f) => Array.from({ length: n }, (_, i) => f(i));

test("一阶响应：上升时间 ≈ 2.197τ，没有超调", () => {
  const tau = 50, dt = 1;
  const t = range(1200, (i) => i * dt);
  const cmd = t.map((x) => (x < 100 ? 0 : 10));
  const act = t.map((x) => (x < 100 ? 0 : 10 * (1 - Math.exp(-(x - 100) / tau))));
  const r = analyzeStep({ t, cmd, act, band: 0.1 });
  assert.ok(Math.abs(r.rise - 2.197 * tau) <= 2, `rise ${r.rise}`);
  assert.equal(r.overshoot, 0);
  assert.ok(Math.abs(r.settle - tau * Math.log(10 / 0.2)) <= 2, `settle ${r.settle}`);
  assert.ok(Math.abs(r.steadyErr) < 0.01);
});

test("二阶欠阻尼：超调 = exp(−πζ/√(1−ζ²))", () => {
  const zeta = 0.3, wn = 0.02;   // rad/ms
  const wd = wn * Math.sqrt(1 - zeta * zeta);
  const t = range(3000, (i) => i);
  const cmd = t.map((x) => (x < 50 ? 0 : -5));
  const act = t.map((x) => {
    if (x < 50) return 0;
    const s = x - 50;
    return -5 * (1 - Math.exp(-zeta * wn * s) * (Math.cos(wd * s) + (zeta / Math.sqrt(1 - zeta * zeta)) * Math.sin(wd * s)));
  });
  const r = analyzeStep({ t, cmd, act });
  const expect = 100 * Math.exp((-Math.PI * zeta) / Math.sqrt(1 - zeta * zeta));
  assert.ok(Math.abs(r.overshootPct - expect) < 0.5, `${r.overshootPct} vs ${expect}`);
  assert.ok(Math.abs(r.peakTime - Math.PI / wd) <= 2);
});

test("斜坡：跟随误差、斜坡用时；第二次跳变之后不算", () => {
  const t = range(2000, (i) => i);
  const cmd = t.map((x) => (x < 100 ? 0 : x < 1500 ? 10 : 0));
  const ramp = t.map((x) => (x < 100 ? 0 : Math.min(10, (x - 100) * 0.05)));
  const act = ramp.map((v, i) => (i < 5 ? 0 : ramp[i - 5]));
  const r = analyzeStep({ t, cmd, act, ramp });
  assert.equal(r.rampTime, 200);
  assert.ok(Math.abs(r.followErr - 0.25) < 1e-9);
  assert.ok(r.window < 1400);
});

test("电流顶限幅占比", () => {
  const t = range(1000, (i) => i);
  const cmd = t.map((x) => (x < 100 ? 0 : 1));
  const act = t.map((x) => (x < 100 ? 0 : 1));
  const cur = t.map((x) => (x >= 100 && x < 280 ? 1.0 : 0.2));
  const r = analyzeStep({ t, cmd, act, cur, limit: 1.0 });
  assert.equal(r.curPeak, 1.0);
  assert.ok(Math.abs(r.curSat - 20) < 0.5);
});

test("正弦过一阶惯性：增益 1/√(1+(ωτ)²)，相位 −atan(ωτ)", () => {
  const f = 2, tau = 40, w = (2 * Math.PI * f) / 1000;
  const t = range(4000, (i) => 10000 + i * 2);
  const cmd = t.map((x) => 3 + 5 * Math.sin(w * x));
  const g = 1 / Math.sqrt(1 + (w * tau) ** 2), ph = -Math.atan(w * tau);
  const act = t.map((x) => 3 + 5 * g * Math.sin(w * x + ph));
  const r = analyzeSine({ t, cmd, act, freq: f });
  assert.ok(Math.abs(r.gain - g) < 1e-3, `gain ${r.gain} vs ${g}`);
  assert.ok(Math.abs(r.phase - (ph * 180) / Math.PI) < 0.2, `phase ${r.phase}`);
});
