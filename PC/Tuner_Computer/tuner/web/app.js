// RM-Tuner 界面：参数、示波器、激励、响应分析。和本地服务之间只有一个 WebSocket。
import { Scope, fmtValue } from "./scope.js";
import { analyzeStep, analyzeSine } from "./metrics.js";

const $ = (id) => document.getElementById(id);
const el = (tag, cls, text) => {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
};
const store = {
  get(k, d) { try { const v = localStorage.getItem("rmt." + k); return v === null ? d : JSON.parse(v); } catch { return d; } },
  set(k, v) { try { localStorage.setItem("rmt." + k, JSON.stringify(v)); } catch { /* 存不了就算了 */ } },
};
const ICON = {
  ok: '<svg viewBox="0 0 16 16"><path d="M3.5 8.5l3 3 6-7"/></svg>',
  fail: '<svg viewBox="0 0 16 16"><circle cx="8" cy="8" r="6.2"/><path d="M8 4.8v3.8M8 11v.3"/></svg>',
  lock: '<svg viewBox="0 0 16 16"><rect x="3.5" y="7" width="9" height="6.5" rx="1.5"/><path d="M5.5 7V5a2.5 2.5 0 0 1 5 0v2"/></svg>',
  unlock: '<svg viewBox="0 0 16 16"><rect x="3.5" y="7" width="9" height="6.5" rx="1.5"/><path d="M5.5 7V5a2.5 2.5 0 0 1 4.8-1"/></svg>',
};
const MODES = [[0, "无力"], [1, "编码器"], [2, "IMU"]];
const KINDS = [[1, "阶跃"], [2, "方波"], [3, "正弦"]];
const SPANS = [[1000, "1 s"], [2000, "2 s"], [5000, "5 s"], [10000, "10 s"], [30000, "30 s"]];
const LABS = [["excite", "激励测试"], ["measure", "测惯量 / 重力"]];
const MS_AXES = [["both", "两个轴"], ["yaw", "Yaw"], ["pitch", "Pitch"]];
const AXIS_NAME = { yaw: "Yaw", pitch: "Pitch" };
// 测量结果表：轴、结果里的键、名字、参数 ID、能不能写、默认勾不勾。摩擦只给看
const MSR_ROWS = [
  ["yaw", "J", "Yaw 惯量 J", 0x0107, true, true],
  ["yaw", "friction", "Yaw 库仑摩擦 A", 0x0108, false],
  ["yaw", "viscous", "Yaw 粘滞 A/dps", 0x0109, false],
  ["pitch", "gravity", "Pitch 重力 A", 0x0207, true, true],
  ["pitch", "J", "Pitch 惯量 J", 0x0208, true, false],
  ["pitch", "friction", "Pitch 库仑摩擦 A", 0x020C, false],
];
const HINTS = {
  1: "阶跃：指令在当前值上加幅值，保持“时长”后回到原值；按第一个跳变分析",
  2: "方波：指令在当前值 ± 幅值之间切换；按第一个跳变分析",
  3: "正弦：当前值 + 幅值 · sin(2πft)，取整数个周期算增益和相位；换几个频率各发一次就是扫频",
};

const S = {
  meta: null, ws: null,
  connected: false, estop: false, mode: 0, spin: false, waveErr: "",
  rows: new Map(), tab: store.get("tab", "yaw"),
  group: store.get("group", 0), axis: store.get("axis", 0), kind: store.get("kind", 1),
  link: null, test: null, lastTest: null, sweep: [], req: 1, logs: [], chips: [],
  lab: store.get("lab", "excite"), msAxes: store.get("msAxes", "both"),
  ms: { msg: null, pick: {} },         // 最近一条测量消息；结果表里勾了哪些、填的数
};

const scope = new Scope($("scope"), $("tip"));
scope.setSpan(store.get("span", 5000));
scope.onLiveChange = (live) => {
  $("pause").firstChild.textContent = live ? "暂停" : "实时";
  $("paused-hint").hidden = live;
};

// ---------------------------------------------------------------- 通用

const eq = (a, b) => a !== null && b !== null && a !== undefined && b !== undefined &&
  Math.abs(a - b) <= Math.max(1e-6, Math.abs(b) * 1e-5);
const decimalsOf = (x) => (String(x).split(".")[1] || "").length;
function fmtP(v, p) {
  if (v === null || v === undefined || !Number.isFinite(v)) return "";
  const s = v.toFixed(p.decimals);
  return Math.abs(Number(s) - v) <= Math.max(1e-9, Math.abs(v) * 1e-6) ? s : String(Number(v.toPrecision(7)));
}
const current = (r) => r.staged ?? r.car ?? r.cfg;
const isDirty = (r) => r.staged !== null && !eq(r.staged, r.car);
const isLocked = (r) => !!r.p.lock && !r.unlocked;
const isFrozen = (r) => isLocked(r) || r.state === "missing";      // 改不了：锁着，或者车端没有这个参数
const testActive = () => S.test?.state === "running" || S.test?.state === "sent";
const measuring = () => S.ms.msg?.state === "running";
const groupTitle = (key) => S.meta.groups.find((g) => g[0] === key)?.[1] ?? key;
const label = (r) => `${groupTitle(r.p.group)} · ${r.p.sub} ${r.p.name}`;
const stamp = () => {
  const d = new Date(), z = (n) => String(n).padStart(2, "0");
  return `${d.getFullYear()}${z(d.getMonth() + 1)}${z(d.getDate())}-${z(d.getHours())}${z(d.getMinutes())}${z(d.getSeconds())}`;
};
const clock = () => new Date().toLocaleTimeString("zh-CN", { hour12: false });
const signed = (v) => (v > 0 ? "+" : "") + v;

function download(name, text, type) {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = el("a");
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function seg(container, items, selected, onPick) {
  container.replaceChildren();
  for (const [value, text] of items) {
    const b = el("button", value === selected ? "on" : "", text);
    b.type = "button";
    b.dataset.value = value;
    b.onclick = () => onPick(value);
    container.append(b);
  }
}
const markSeg = (container, value) => {
  for (const b of container.children) b.classList.toggle("on", b.dataset.value === String(value));
};

function confirmDlg(title, text, okText = "确定") {
  const d = $("confirm-dialog");
  $("cf-title").textContent = title;
  $("cf-text").textContent = text;
  $("cf-ok").textContent = okText;
  d.returnValue = "";
  d.showModal();
  return new Promise((resolve) => d.addEventListener("close", () => resolve(d.returnValue === "ok"), { once: true }));
}

const LEVEL = { info: "提示", warn: "警告", error: "错误" };
function log(level, text) {
  const entry = { at: new Date(), level, text };
  S.logs.push(entry);
  if (S.logs.length > 500) S.logs.shift();
  $("log-last").textContent = `${LEVEL[level] ?? ""}：${text}`;
  if (!$("log-drawer").hidden) appendLog(entry);
}
function appendLog(e) {
  const line = el("div", `log-line ${e.level}`);
  line.append(el("time", "", e.at.toLocaleTimeString("zh-CN", { hour12: false })), el("span", "lv", LEVEL[e.level] ?? ""),
    document.createTextNode(e.text));
  $("log-list").append(line);
  $("log-drawer").scrollTop = $("log-drawer").scrollHeight;
}

// ---------------------------------------------------------------- WebSocket

function connectWs() {
  const ws = new WebSocket(`ws://${location.host}/ws`);
  ws.binaryType = "arraybuffer";
  ws.onopen = () => { S.ws = ws; $("offline").hidden = true; send({ t: "hello" }); };
  ws.onclose = () => {
    if (S.ws === ws) S.ws = null;
    $("offline").hidden = false;
    setTimeout(connectWs, 1000);
  };
  ws.onmessage = (e) => (typeof e.data === "string" ? onMessage(JSON.parse(e.data)) : onWave(e.data));
}
const send = (m) => { if (S.ws && S.ws.readyState === 1) S.ws.send(JSON.stringify(m)); };

function onWave(buf) {
  const dv = new DataView(buf);
  const group = dv.getUint8(1), nch = dv.getUint8(2), n = dv.getUint32(4, true);
  if (group !== S.group) return;      // 切组时路上的旧组数据不要
  scope.push(new Uint32Array(buf, 8, n), new Float32Array(buf, 8 + 4 * n, n * nch), nch);
}

function onMessage(m) {
  switch (m.t) {
    case "hello": onHello(m); break;
    case "state": onState(m); break;
    case "ports": onPorts(m.list); break;
    case "link": onLink(m); break;
    case "param": onParam(m); break;
    case "ack": onAck(m); break;
    case "measure": onMeasure(m); break;
    case "guard": onGuard(m); break;
    case "notice": notice(m.title, m.text); break;
    case "defines": $("diff-code").textContent = m.text || "（没有选中的参数）"; break;
    case "log": log(m.level, m.text); break;
    case "error": log("error", m.text); break;
    default: break;
  }
}

// ---------------------------------------------------------------- 初始化（服务发来参数表等静态信息）

function onHello(m) {
  S.meta = m;
  $("ver").textContent = "v" + m.version;
  for (const p of m.params) {
    let row = S.rows.get(p.pid);
    if (!row) {
      row = { p, car: null, staged: null, state: "", reason: "", unlocked: !p.lock, invalid: false, timer: null, dom: null };
      S.rows.set(p.pid, row);
    }
    row.cfg = m.config[p.macro]?.value ?? null;
  }
  if (!m.groups.some((g) => g[0] === S.tab)) S.tab = m.groups[0][0];
  seg($("mode"), MODES, S.mode, (mode) => send({ t: "mode", mode }));
  seg($("param-tabs"), m.groups, S.tab, (key) => { S.tab = key; store.set("tab", key); markSeg($("param-tabs"), key); renderParams(); });
  seg($("wave-tabs"), m.wave_groups.map((g) => [g.id, g.name]), S.group, (gid) => selectGroup(Number(gid)));
  seg($("span-tabs"), SPANS, scope.span, (ms) => { scope.setSpan(Number(ms)); store.set("span", Number(ms)); });
  seg($("ex-axis"), m.excite_axes.map((a) => [a.id, a.name]), S.axis, (id) => selectAxis(Number(id), true));
  seg($("ex-kind"), KINDS, S.kind, (k) => selectKind(Number(k)));
  seg($("lab-tabs"), LABS, S.lab, selectLab);
  seg($("ms-axes"), MS_AXES, S.msAxes, (v) => { S.msAxes = v; store.set("msAxes", v); markSeg($("ms-axes"), v); });
  $("ex-freq").value = store.get("freq", 1);
  $("ex-dur").value = store.get("dur", 2000);
  selectGroup(S.group, false);
  selectAxis(S.axis, false);
  selectKind(S.kind);
  selectLab(S.lab);
  renderParams();
  log("info", `参数的 config.h 值来自${m.config_source}`);
}

// ---------------------------------------------------------------- 参数

function renderParams() {
  const list = $("param-list");
  list.replaceChildren();
  let sub = null;
  for (const row of S.rows.values()) {
    if (row.p.group !== S.tab) continue;
    if (row.p.sub !== sub) { sub = row.p.sub; list.append(el("div", "sub-title", sub)); }
    if (!row.dom) row.dom = makeRow(row);
    list.append(row.dom.root);
    paintRow(row);
  }
  updateFoot();
}

function makeRow(row) {
  const p = row.p;
  const root = el("div", "prow");
  const info = el("div", "pinfo");
  const name = el("div", "pname");
  name.append(el("span", "", p.name));
  if (p.unit) name.append(el("span", "unit", p.unit));
  const badges = el("span", "badges");
  name.append(badges);
  info.append(name, el("div", "pmacro", p.macro));
  const ctl = el("div", "pctl");
  let lock = null;
  if (p.lock) {
    lock = el("button", "lock");
    lock.type = "button";
    lock.onclick = () => toggleLock(row);
    ctl.append(lock);
  }
  const stepper = el("div", "stepper");
  const minus = el("button", "", "−");
  const input = el("input");
  const plus = el("button", "", "+");
  minus.type = plus.type = "button";
  minus.tabIndex = plus.tabIndex = -1;
  minus.title = plus.title = `步长 ${p.step}（Shift ×10），松手 0.35 s 后自动下发`;
  input.type = "text";
  input.inputMode = "decimal";
  input.spellcheck = false;
  input.autocomplete = "off";
  stepper.append(minus, input, plus);
  const state = el("span", "pstate");
  ctl.append(stepper, state);
  const rail = el("div", "rail");
  const iCfg = el("i", "cfg"), iCar = el("i", "car"), iStg = el("i", "stg");
  rail.append(iCfg, iCar, iStg);
  root.append(info, ctl, rail);

  minus.onclick = (e) => nudge(row, e.shiftKey ? -10 : -1);
  plus.onclick = (e) => nudge(row, e.shiftKey ? 10 : 1);
  input.addEventListener("input", () => onType(row));
  input.addEventListener("keydown", (e) => {
    if (e.key === "Enter") { e.preventDefault(); commit(row); }
    else if (e.key === "ArrowUp" || e.key === "ArrowDown") {
      e.preventDefault();
      nudge(row, (e.key === "ArrowUp" ? 1 : -1) * (e.shiftKey ? 10 : 1));
    }
  });
  input.addEventListener("blur", () => { row.invalid = false; paintRow(row); });
  return { root, badges, input, state, lock, iCfg, iCar, iStg };
}

function paintRow(row) {
  const d = row.dom;
  if (!d) return;
  const p = row.p;
  const dirty = isDirty(row);
  d.root.classList.toggle("dirty", dirty);
  d.root.classList.toggle("failed", row.state === "fail");
  d.root.classList.toggle("locked", isFrozen(row));
  if (document.activeElement !== d.input) d.input.value = fmtP(current(row), p);
  d.input.readOnly = isFrozen(row);
  d.input.classList.toggle("invalid", row.invalid);
  d.input.title = row.invalid ? `范围 ${fmtP(p.lo, p)} ~ ${fmtP(p.hi, p)}` : "";

  d.state.className = "pstate";
  d.state.innerHTML = "";
  d.state.title = "";
  if (row.state === "pending") { d.state.classList.add("pending"); d.state.title = "已下发，等车端确认"; }
  else if (row.state === "fail") { d.state.classList.add("fail"); d.state.innerHTML = ICON.fail; d.state.title = row.reason; }
  else if (dirty) { d.state.classList.add("dirty"); d.state.title = "改了还没下发（Enter 下发）"; }
  else if (row.state === "ok") { d.state.classList.add("ok"); d.state.innerHTML = ICON.ok; d.state.title = "车端已生效"; }

  d.badges.replaceChildren();
  if (row.state === "missing") d.badges.append(el("span", "badge", "车端没有"));
  if (row.car !== null && row.cfg !== null && !eq(row.car, row.cfg)) {
    const b = el("span", "badge changed", "≠ config");
    b.title = `config.h 里是 ${fmtP(row.cfg, p)}`;
    d.badges.append(b);
  }

  if (d.lock) {
    d.lock.classList.toggle("confirm", !!row.lockConfirm);
    if (row.lockConfirm) d.lock.textContent = "确认解锁";
    else d.lock.innerHTML = row.unlocked ? ICON.unlock : ICON.lock;
    d.lock.title = row.unlocked ? `已解锁（${p.lock}），点一下重新锁上` : `${p.lock}：点两下解锁才能改`;
  }

  const pos = (v) => `${Math.min(100, Math.max(0, ((v - p.lo) / (p.hi - p.lo)) * 100))}%`;
  d.iCfg.hidden = row.cfg === null;
  if (row.cfg !== null) d.iCfg.style.left = pos(row.cfg);
  d.iCar.hidden = row.car === null;
  if (row.car !== null) d.iCar.style.left = pos(row.car);
  d.iStg.hidden = !dirty || row.staged === null;
  if (dirty && row.staged !== null) d.iStg.style.left = pos(row.staged);
  d.root.title = [p.desc, `范围 ${fmtP(p.lo, p)} ~ ${fmtP(p.hi, p)} ${p.unit}`,
    `config.h：${row.cfg === null ? "没找到" : fmtP(row.cfg, p)}`, `车端：${row.car === null ? "—" : fmtP(row.car, p)}`]
    .filter(Boolean).join("\n");
}

function onType(row) {
  if (isFrozen(row)) return;
  const txt = row.dom.input.value.trim();
  const v = Number(txt);
  const ok = txt !== "" && Number.isFinite(v) && v >= row.p.lo - 1e-9 && v <= row.p.hi + 1e-9;
  row.invalid = !ok;
  if (ok) row.staged = v;
  if (row.state === "ok" || row.state === "fail") row.state = "";
  paintRow(row);
  updateFoot();
}

function nudge(row, k) {
  if (row.state === "missing") return;
  if (isLocked(row)) { toggleLock(row); return; }
  const p = row.p;
  const base = current(row) ?? (p.lo + p.hi) / 2;
  const dec = Math.max(p.decimals, decimalsOf(p.step)) + 2;
  row.staged = Math.min(p.hi, Math.max(p.lo, Number((base + k * p.step).toFixed(dec))));
  row.invalid = false;
  if (row.state === "ok" || row.state === "fail") row.state = "";
  row.dom.input.value = fmtP(row.staged, p);
  paintRow(row);
  updateFoot();
  clearTimeout(row.timer);
  row.timer = setTimeout(() => commit(row), 350);
}

function commit(row) {
  clearTimeout(row.timer);
  if (row.invalid || row.staged === null || isFrozen(row)) return;
  if (!S.connected) { log("warn", "还没连接，改动先留在界面上（橙色）"); return; }
  if (measuring()) { log("warn", "正在测量，改动先留在界面上（橙色），测完再下发"); return; }
  if (!isDirty(row)) { row.staged = null; paintRow(row); updateFoot(); return; }
  row.state = "pending";
  send({ t: "param", id: row.p.pid, value: row.staged });
  paintRow(row);
  updateFoot();
}

function toggleLock(row) {
  clearTimeout(row.lockTimer);
  if (row.unlocked) { row.unlocked = false; row.staged = null; row.invalid = false; }
  else if (row.lockConfirm) { row.unlocked = true; row.lockConfirm = false; }
  else {
    row.lockConfirm = true;
    row.lockTimer = setTimeout(() => { row.lockConfirm = false; paintRow(row); }, 2500);
  }
  paintRow(row);
  updateFoot();
}

function onParam(m) {
  const row = S.rows.get(m.id);
  if (!row) return;
  if (m.value !== null) row.car = m.value;
  if (row.staged !== null && eq(row.staged, row.car)) row.staged = null;
  if (m.state === "ok") {                 // 这次写成了
    row.state = "ok";
    setTimeout(() => { if (row.state === "ok") { row.state = ""; paintRow(row); } }, 1500);
  } else if (m.state === "fail") {
    row.state = "fail";
    row.reason = m.reason;
    log("warn", `${label(row)} 没改成：${m.reason}`);
  } else if (m.state === "missing") {
    row.state = "missing";
    row.staged = null;
  } else if (row.state === "missing" || (row.state === "fail" && row.staged === null)) {
    row.state = "";                       // value：读到的值，或者前一次写的回应
  }
  paintRow(row);
  updateFoot();
  if (m.id === 0x0303 || m.id === 0x0304) updateHint();
  paintMeasureCar(m.id);
  if ($("diff-dialog").open) fillDiff();
}

function dirtyRows() {
  return [...S.rows.values()].filter((r) => isDirty(r) && !r.invalid && !isFrozen(r));
}

function updateFoot() {
  const n = dirtyRows().length;
  const push = $("push");
  push.textContent = n ? `下发改动（${n}）` : "下发改动";
  push.disabled = !n || !S.connected;
  $("revert").disabled = ![...S.rows.values()].some((r) => r.staged !== null);
  $("pull").disabled = !S.connected;
  if (!S.meta) return;
  for (const b of $("param-tabs").children) {
    const has = [...S.rows.values()].some((r) => r.p.group === b.dataset.value && isDirty(r));
    b.textContent = groupTitle(b.dataset.value) + (has ? " •" : "");
  }
}

// ---------------------------------------------------------------- 示波器、图例

function selectGroup(gid, sendCmd = true) {
  if (sendCmd && measuring()) { log("warn", "正在测量，先点「取消」"); return; }
  const g = S.meta.wave_groups.find((x) => x.id === gid) ?? S.meta.wave_groups[0];
  S.group = g.id;
  S.waveErr = "";
  store.set("group", g.id);
  markSeg($("wave-tabs"), g.id);
  scope.setChannels(g.ch);
  const vis = store.get(`vis.${g.id}`, null);
  g.ch.forEach((_, i) => scope.setVisible(i, vis ? vis[i] !== false : true));
  renderLegend();
  if (sendCmd && S.connected) send({ t: "wave", group: g.id });
}

function renderLegend() {
  const g = S.meta?.wave_groups.find((x) => x.id === S.group);
  if (!g) return;
  const lg = $("legend");
  lg.replaceChildren();
  S.chips = g.ch.map(([name, unit], i) => {
    const chip = el("button", "chip");
    chip.type = "button";
    const key = el("span", "key");
    key.style.background = scope.colors.series[i];
    const val = el("b", "", "—");
    chip.append(key, el("span", "", name), val);
    chip.title = `${name}${unit ? `（${unit}）` : ""}：单击显示 / 隐藏，双击只看它`;
    chip.classList.toggle("off", !scope.visible[i]);
    chip.onclick = () => setVisible(i, !scope.visible[i]);
    chip.ondblclick = () => { g.ch.forEach((_, k) => setVisible(k, k === i)); };
    lg.append(chip);
    return { chip, val, unit };
  });
}

function setVisible(i, on) {
  scope.setVisible(i, on);
  S.chips[i]?.chip.classList.toggle("off", !on);
  store.set(`vis.${S.group}`, scope.visible.slice(0, 8));
}

function applyTheme() {
  const t = store.get("theme", null);
  if (t) document.documentElement.dataset.theme = t;
  else delete document.documentElement.dataset.theme;
  const cs = getComputedStyle(document.documentElement);
  const v = (n) => cs.getPropertyValue(n).trim();
  scope.setColors({
    series: [1, 2, 3, 4, 5, 6, 7, 8].map((i) => v(`--s${i}`)), surface: v("--surface"), grid: v("--grid"),
    axis: v("--axis"), muted: v("--muted"), ink: v("--ink"), ink2: v("--ink-2"), accent: v("--accent"),
  });
  renderLegend();
}

// ---------------------------------------------------------------- 激励、分析

function selectAxis(id, fromUser) {
  const ax = S.meta.excite_axes.find((a) => a.id === id) ?? S.meta.excite_axes[0];
  S.axis = ax.id;
  store.set("axis", ax.id);
  markSeg($("ex-axis"), ax.id);
  $("ex-unit").textContent = ax.unit;
  $("ex-amp").value = store.get(`amp.${ax.id}`, ax.amp);
  $("ex-amps").replaceChildren(...ax.amps.flatMap((a) => [a, -a]).map((a) => { const o = el("option"); o.value = a; return o; }));
  if (fromUser && ax.group !== S.group) selectGroup(ax.group);
  updateHint();
}

function selectKind(k) {
  S.kind = k;
  store.set("kind", k);
  markSeg($("ex-kind"), k);
  $("ex-freq").disabled = k === 1;
  updateHint();
}

// 云台的指令先过梯形斜坡：正弦的峰值速度 2πfA、峰值加速度 (2πf)²A 超过斜坡上限时，目标被削成三角波，测到的是斜坡
function updateHint() {
  const hint = $("ex-hint");
  hint.textContent = HINTS[S.kind];
  hint.classList.remove("warn");
  if (S.kind !== 3 || S.axis > 1 || !S.meta) return;
  const val = (pid) => { const r = S.rows.get(pid); return r ? (r.car ?? r.cfg) : null; };
  const vmax = val(0x0303) * 1000, amax = val(0x0304);
  const a = Math.abs(Number($("ex-amp").value)), w = 2 * Math.PI * Number($("ex-freq").value);
  if (!(a > 0 && w > 0 && vmax > 0 && amax > 0)) return;
  const v = w * a, acc = w * w * a;
  const over = [];
  if (v > vmax) over.push(`峰值速度 ${v.toFixed(0)}°/s 超过斜坡最大速度 ${vmax.toFixed(0)}°/s`);
  if (acc > amax) over.push(`峰值加速度 ${acc.toFixed(0)}°/s² 超过斜坡最大加速度 ${amax.toFixed(0)}°/s²`);
  if (over.length) {
    hint.textContent = `注意：${over.join("，")}，正弦会被斜坡削成三角波，测到的是斜坡不是 PID。把幅值减到 ${
      Math.min(vmax / w, amax / (w * w)).toFixed(2)}° 以下`;
    hint.classList.add("warn");
  }
}

function exStatus(text, bad = false) {
  const s = $("ex-status");
  s.textContent = text;
  s.classList.toggle("bad", bad);
}

// 停住的角加上幅值会不会走出软限位，会就说清能走多少。只有指令和软限位同一个坐标系的轴有 limits；
// 正在发激励时指令不是停住的角，不判。车端也会查，这里是为了把数说出来
function limitProblem(ax, amp) {
  if (!ax.limits || !S.mode || ax.group !== S.group || !scope.n || testActive()) return "";
  const [lo, hi] = ax.limits.map((pid) => { const r = S.rows.get(pid); return r.car ?? r.cfg; });
  const hold = scope.latest(ax.cmd), up = hi - hold, down = hold - lo, both = Math.min(up, down);
  if (S.kind === 1 ? amp <= up && -amp <= down : Math.abs(amp) <= both) return "";
  const u = (v) => Math.max(0, Math.floor(v * 10) / 10).toFixed(1);
  return `会走出软限位 ${lo.toFixed(1)}° ~ ${hi.toFixed(1)}°：现在停在 ${hold.toFixed(1)}°，` +
    (S.kind === 1 ? `往上最多 ${u(up)}°，往下最多 ${u(down)}°` : `两边都走，幅值最多 ${u(both)}°`);
}

function sendExcite() {
  if (!S.connected) { exStatus("还没连接", true); return; }
  if (measuring()) { exStatus("正在测量", true); return; }
  if (S.estop) { exStatus("急停中，先解除急停", true); return; }
  const ax = S.meta.excite_axes.find((a) => a.id === S.axis);
  const amp = Number($("ex-amp").value), freq = Number($("ex-freq").value), dur = Math.round(Number($("ex-dur").value));
  if (!Number.isFinite(amp) || amp === 0) { exStatus("幅值不能是 0", true); return; }
  if (S.kind !== 1 && !(freq > 0)) { exStatus("频率要大于 0", true); return; }
  if (!(dur >= 100 && dur <= 60000)) { exStatus("时长在 100 ~ 60000 ms 之间", true); return; }
  const beyond = limitProblem(ax, amp);
  if (beyond) { exStatus(beyond, true); return; }
  store.set(`amp.${ax.id}`, amp);
  store.set("freq", freq);
  store.set("dur", dur);
  if (ax.group !== S.group) selectGroup(ax.group);
  if (!scope.live) scope.setLive(true);
  clearTimeout(S.test?.timer);
  const req = S.req++;
  S.test = { req, axis: ax.id, kind: S.kind, amp, freq, dur, carT0: scope.nowTs(), state: "sent" };
  send({ t: "excite", axis: ax.id, kind: S.kind, amp, freq, dur, req });
  exStatus("已发送，等车端确认…");
}

function testLabel(tst) {
  const ax = S.meta.excite_axes.find((a) => a.id === tst.axis);
  return `${KINDS.find((k) => k[0] === tst.kind)[1]} ${signed(tst.amp)} ${ax.unit}${tst.kind !== 1 ? ` · ${tst.freq} Hz` : ""}`;
}

function onAck(m) {
  const tst = S.test;
  if (m.what === "excite" && tst && m.req === tst.req) {
    if (m.ok) {
      tst.state = "running";
      tst.ackAt = performance.now();
      tst.carT0 = tst.carT0 ?? scope.nowTs();
      if (tst.carT0 !== null) scope.addMarker(tst.carT0, testLabel(tst));
      tst.timer = setTimeout(() => finishTest(tst), tst.dur + 400);
    } else {
      tst.state = "fail";
      exStatus(`车端没执行：${m.reason}`, true);
      log("warn", `激励没执行：${m.reason}`);
    }
  } else if (m.what === "excite_stop") {
    exStatus(m.ok ? "已停止" : `停止没确认：${m.reason}`, !m.ok);
  } else if (m.what === "mode") {
    if (!m.ok) notice(m.mode ? "云台没使能" : "没切到无力，按 Esc 急停", m.reason);
  } else if (m.what === "spin") {
    if (!m.ok) notice(m.on ? "小陀螺没转起来" : "小陀螺没停下来，按 Esc 急停", m.reason);
  } else if (m.what === "reset_default") {
    if (m.ok) log("info", "车端已恢复默认值");
    else notice("恢复默认没成功", m.reason);
  } else if (m.what === "get_all") {
    log(m.ok ? "info" : "warn", m.ok ? "参数读完了" : `读参数没成功：${m.reason}`);
  } else if (m.what === "wave") {
    S.waveErr = m.ok ? "" : m.reason;
    if (!m.ok) log("warn", `切换波形组没成功：${m.reason}`);
  } else if ((m.what === "estop" || m.what === "estop_release") && !m.ok) {
    log("error", `${m.what === "estop" ? "急停" : "解除急停"}没得到车端确认：${m.reason}`);
  }
}

function finishTest(tst) {
  if (tst !== S.test || tst.state !== "running") return;
  tst.state = "done";
  exStatus("完成");
  analyze(tst);
}

function currentLimit(ax) {
  const row = S.rows.get(ax.limit);
  return row ? (row.car ?? row.cfg ?? 0) : 0;
}

function analyze(tst) {
  S.lastTest = tst;
  $("res-redo").disabled = false;
  const ax = S.meta.excite_axes.find((a) => a.id === tst.axis);
  if (ax.group !== S.group) { showResult(null, "波形组换过了，这次的数据已经不在示波器里"); return; }
  const t0 = tst.carT0 ?? -Infinity;
  const d = scope.slice(t0 - 300, t0 + tst.dur + 400);
  let r;
  if (tst.kind === 3) {
    const i0 = d.t.findIndex((x) => x >= t0);
    const sl = (a) => a.subarray(Math.max(0, i0));
    r = analyzeSine({ t: sl(d.t), cmd: sl(d.ch[ax.cmd]), act: sl(d.ch[ax.act]), freq: tst.freq });
  } else {
    r = analyzeStep({ t: d.t, cmd: d.ch[ax.cmd], act: d.ch[ax.act], ramp: ax.ramp !== undefined ? d.ch[ax.ramp] : null,
      cur: d.ch[ax.cur], limit: currentLimit(ax), band: ax.band });
  }
  if (!r) { showResult(null, "数据里没找到指令变化（没收到波形，或者被暂停、清空了）"); return; }
  if (r.kind === "sine") {
    S.sweep.unshift({ freq: r.freq, gain: r.gain, db: r.gainDb, phase: r.phase });
    S.sweep = S.sweep.slice(0, 12);
  }
  showResult(r, null, tst, ax);
}

function showResult(r, err, tst, ax) {
  const tiles = $("res-tiles");
  tiles.replaceChildren();
  tiles.hidden = !r;
  $("res-empty").hidden = !!r;
  if (err) $("res-empty").textContent = err;
  renderSweep();
  if (!r) return;
  $("res-title").textContent = `${ax.name} · ${testLabel(tst)} · ${clock()}`;
  const u = ax.unit, cu = ax.group <= 1 ? "A" : "raw";
  const tile = (name, value, extra, na = false) => {
    const t = el("div", na ? "tile na" : "tile");
    t.append(el("small", "", name), el("b", "", value));
    if (extra) t.append(el("em", "", extra));
    tiles.append(t);
  };
  const ms = (v) => (v === null || v === undefined ? "—" : String(Math.round(v)));
  if (r.kind === "step") {
    tile("超调", fmtValue(r.overshoot, u), `${u} · ${r.overshootPct.toFixed(1)}%`);
    tile("到 90%", ms(r.reach), r.reach === null ? "没到" : "ms", r.reach === null);
    tile("上升 10→90%", ms(r.rise), r.rise === null ? "" : "ms", r.rise === null);
    tile("稳定时间", r.settle === null ? "没稳定" : ms(r.settle), `${r.settle === null ? "" : "ms · "}±${fmtValue(r.band, u)}`, r.settle === null);
    tile("稳态误差", fmtValue(r.steadyErr, u), u);
    if (r.rampTime !== undefined) {
      tile("斜坡用时", ms(r.rampTime), r.rampTime === null ? "没走完" : "ms", r.rampTime === null);
      tile("最大跟随误差", fmtValue(r.followErr, u), `${u} 斜坡 − 实际`);
    }
    if (r.curPeak !== undefined) {
      tile("电流峰值", fmtValue(r.curPeak, cu), r.curSat === null ? cu : `${cu} · 顶限幅 ${r.curSat.toFixed(0)}%`);
    }
  } else {
    tile("增益", r.gain.toFixed(3), `${r.gainDb.toFixed(1)} dB`);
    tile("相位", r.phase.toFixed(1), "° 负的是滞后");
    tile("频率", String(r.freq), "Hz");
    tile("参与计算", String(r.periods), "个整周期");
  }
}

function renderSweep() {
  $("sweep").hidden = !S.sweep.length;
  const body = $("sweep-body");
  body.replaceChildren();
  for (const s of S.sweep) {
    const tr = el("tr");
    for (const v of [`${s.freq} Hz`, s.gain.toFixed(3), s.db.toFixed(1), `${s.phase.toFixed(1)}°`]) tr.append(el("td", "", v));
    body.append(tr);
  }
}

// ---------------------------------------------------------------- 测惯量 / 重力

function selectLab(v) {
  S.lab = v;
  store.set("lab", v);
  markSeg($("lab-tabs"), v);
  const measure = v === "measure";
  $("ex-pane").hidden = $("res-pane").hidden = measure;
  $("ms-pane").hidden = $("msr-pane").hidden = !measure;
  document.querySelector(".work").classList.toggle("measuring", measure);
  renderMeasure();
}

async function startMeasure() {
  if (measuring()) { send({ t: "measure_cancel" }); return; }
  const axes = S.msAxes === "both" ? ["pitch", "yaw"] : [S.msAxes];
  const moves = [axes.includes("yaw") ? "yaw 左右转 160°" : "", axes.includes("pitch") ? "pitch 抬起来上下动 8°" : ""];
  const ok = await confirmDlg("开始测量？",
    `云台会自己使能：${moves.filter(Boolean).join("，")}，约 ${axes.length * 18 + 4} s。周围清开、线别缠住，随时按 Esc 急停。`, "开始");
  if (!ok || !S.connected) return;
  if (testActive()) { clearTimeout(S.test.timer); S.test.state = "stopped"; exStatus("开始测量了"); }
  send({ t: "measure", axes });
}

// 写入栏的默认值：按这个参数的步长取整
function suggest(value, p) {
  return Math.min(p.hi, Math.max(p.lo, Math.round(value / p.step) * p.step)).toFixed(decimalsOf(p.step));
}

function onMeasure(m) {
  const was = measuring();
  S.ms.msg = m;
  if (m.state === "running") {
    if (m.group !== null && m.group !== S.group) selectGroup(m.group, false);
    if (!was) { scope.setLive(true); S.ms.pick = {}; }
  } else {
    S.ms.pick = {};
    for (const [axis, key, , pid, writable, preset] of MSR_ROWS) {
      const r = m.results[axis];
      if (writable && r && !r.error) S.ms.pick[pid] = { checked: preset && !r.warn, value: suggest(r[key], S.rows.get(pid).p) };
    }
    if (was) {
      if (m.state === "done") log("info", `测量完成，原始波形存在 ${m.files.join("、")}`);
      else log("warn", `测量中止：${m.text}`);
    }
  }
  updateArm();
  renderMeasure();
}

function renderMeasure() {
  if (!S.meta) return;
  const m = S.ms.msg, running = measuring();
  const start = $("ms-start");
  start.textContent = running ? "取消" : "开始测量";
  start.className = running ? "btn ms-start" : "btn primary ms-start";
  start.disabled = !running && (!S.connected || S.estop || S.spin);
  start.title = running ? "停掉方波，云台回到开始前的样子" : S.spin ? "先停小陀螺" : "";

  $("ms-progress").hidden = !m;
  if (m) {
    $("ms-progress").classList.toggle("bad", m.state === "failed");
    $("ms-status").textContent = running ? `${m.text}…` : m.state === "done" ? `完成，用时 ${m.elapsed} s` : "中止了，原因见右边";
    $("ms-bar").style.width = `${running ? m.frac * 100 : 100}%`;
  }

  const results = m && !running ? m.results : {};
  const body = $("msr-body");
  body.replaceChildren();
  const note = (text) => {
    const tr = el("tr", "note"), td = el("td", "", text);
    td.colSpan = 5;
    tr.append(td);
    body.append(tr);
  };
  const noted = new Set();
  for (const [axis, key, name, pid, writable] of MSR_ROWS) {
    const r = results[axis];
    if (!r) continue;
    if (!noted.has(axis)) {
      noted.add(axis);
      if (r.error) note(`${AXIS_NAME[axis]} 没算出来：${r.error}`);
      else if (r.warn) note(`${AXIS_NAME[axis]}：${r.warn} 建议重测一次`);
    }
    if (r.error) continue;
    const row = S.rows.get(pid), p = row.p;
    const tr = el("tr");
    const car = el("td", "", row.car === null ? "—" : fmtP(row.car, p));
    car.dataset.car = pid;
    tr.append(el("td", "", name), el("td", "", r[key].toFixed(p.decimals)), car,
      el("td", "cfg", row.cfg === null ? "—" : fmtP(row.cfg, p)));
    const td = el("td", "pick");
    if (!writable) td.append(el("span", "view", "只看"));
    else {
      const pick = S.ms.pick[pid];
      const box = el("input"), input = el("input");
      box.type = "checkbox";
      box.checked = pick.checked;
      box.onchange = () => { pick.checked = box.checked; updateWrite(); };
      input.type = "number";
      input.step = p.step;
      input.value = pick.value;
      input.oninput = () => { pick.value = input.value; updateWrite(); };
      td.append(box, input);
    }
    tr.append(td);
    body.append(tr);
    if (pid === 0x0208) {
      note(`pitch 的 J 前馈故意填得比实测小一点：填大了减速段刹过头、停短。这次测出 ${r.J.toFixed(4)}，` +
        `config.h 里是 ${row.cfg === null ? "—" : fmtP(row.cfg, p)}，要写就改小了再勾。`);
    }
  }
  const has = body.children.length > 0;
  $("msr-table").hidden = !has;
  $("msr-actions").hidden = !Object.keys(S.ms.pick).length || running;
  $("msr-empty").hidden = has || m?.state === "failed";
  $("msr-empty").textContent = running ? "测量中，结果出来以后显示在这里"
    : "点「开始测量」，这里给出 J、重力、摩擦，和车上现在、config.h 并排";
  $("msr-error").hidden = !(m && m.state === "failed");
  if (m && m.state === "failed") $("msr-error").textContent = `中止：${m.text}`;
  const what = !m || running ? "" : m.axes.length > 1 ? "两个轴" : AXIS_NAME[m.axes[0]];
  $("msr-sub").textContent = what ? `${m.at} · ${what}` : "";
  $("msr-sub").title = m?.files?.length ? `原始波形：\n${m.files.join("\n")}` : "";
  updateWrite();
}

function paintMeasureCar(pid) {
  const td = $("msr-body").querySelector(`td[data-car="${pid}"]`);
  if (!td) return;
  const row = S.rows.get(pid);
  td.textContent = row.car === null ? "—" : fmtP(row.car, row.p);
}

const picked = () => Object.entries(S.ms.pick).filter(([, k]) => k.checked)
  .map(([pid, k]) => [S.rows.get(Number(pid)), k.value === "" ? NaN : Number(k.value)]);

function updateWrite() {
  const items = picked();
  const bad = items.some(([row, v]) => !Number.isFinite(v) || v < row.p.lo || v > row.p.hi);
  const b = $("msr-write");
  b.textContent = `写入车端（${items.length} 项）`;
  b.disabled = !items.length || bad || !S.connected || measuring();
  b.title = bad ? "有超出范围的值" : "";
}

// 和参数面板走同一条路：下发、等车端回读
function writeMeasured() {
  for (const [row, v] of picked()) {
    if (isFrozen(row)) { log("warn", `${label(row)}：车端没有这个参数`); continue; }
    row.staged = v;
    row.invalid = false;
    if (row.dom) row.dom.input.value = fmtP(v, row.p);
    commit(row);
  }
}

// ---------------------------------------------------------------- 连接、状态

function onPorts(list) {
  const sel = $("port");
  const prev = sel.value || store.get("port", "");
  sel.replaceChildren();
  const opt = (v, t) => { const o = el("option", "", t); o.value = v; return o; };
  for (const p of list) sel.append(opt(p.dev, `${p.dev} · ${p.chip ? p.chip + " · " : ""}${p.desc}`));
  sel.append(opt("udp", "树莓派（UDP）"), opt("sim", "离线仿真（演示用）"));
  sel.value = list.some((p) => p.dev === prev) || prev === "udp" || prev === "sim"
    ? prev : (list.find((p) => p.chip)?.dev ?? "sim");
  showLinkKind();
}

// 串口和树莓派在顶栏上显示的东西不一样，style.css 按 body.udp 切换
function showLinkKind() {
  document.body.classList.toggle("udp", $("port").value === "udp");
}

function onState(m) {
  const was = S.connected;
  const relaxed = S.mode !== 0 && m.mode === 0;
  if (m.mode !== 0 && S.mode === 0) $("banner").hidden = true;    // 使能成了，上次没使能的原因不用留着
  S.connected = m.connected;
  S.estop = m.estop;
  S.mode = m.mode;
  $("guard").checked = m.guard;
  markSeg($("mode"), m.mode);
  if (m.spin !== S.spin && scope.nowTs() !== null) scope.addMarker(scope.nowTs(), m.spin ? "小陀螺" : "小陀螺停");
  S.spin = m.spin;
  updateArm();
  $("spin").classList.toggle("on", m.spin);
  const c = $("connect");
  c.textContent = m.connected ? "断开" : "连接";
  c.classList.toggle("on", m.connected);
  $("port").disabled = m.connected;
  document.body.classList.toggle("connected", m.connected);
  if ((m.estop || relaxed) && testActive()) {
    clearTimeout(S.test.timer);
    S.test.state = "stopped";
    exStatus(m.estop ? "急停了，这次不分析" : "云台无力了，这次不分析");
  }
  const es = $("estop");
  es.replaceChildren(document.createTextNode(m.estop ? "解除急停" : "急停"));
  if (!m.estop) es.append(el("kbd", "", "Esc"));
  es.className = m.estop ? "btn release" : "btn danger";
  if (m.connected !== was) {
    S.waveErr = "";
    scope.clear();
    for (const r of S.rows.values()) { r.car = null; if (r.state !== "") r.state = ""; }
    if (m.connected) S.ms = { msg: null, pick: {} };        // 换了车，上次测的不能往这台上写
  }
  if (!m.connected) {
    S.link = null;
    for (const id of ["st-bridge", "st-peer", "st-car"]) $(id).className = "pill";
    $("st-bridge").lastChild.textContent = "发射端";
    $("st-peer").lastChild.textContent = "车载端";
    $("st-car").lastChild.textContent = "主控";
    for (const id of ["st-rssi", "st-rtt", "st-wave", "st-loss"]) $(id).textContent = "—";
    if (testActive()) { clearTimeout(S.test.timer); S.test.state = "stopped"; exStatus("连接断了"); }
  }
  for (const r of S.rows.values()) paintRow(r);
  updateFoot();
  renderMeasure();
}

// 顶栏的使能、小陀螺按钮。测量中只留「无力」可点
function updateArm() {
  for (const b of $("mode").children) b.disabled = !S.connected || (measuring() && b.dataset.value !== "0");
  $("spin").disabled = S.mode !== 2 || measuring();
}

function onLink(m) {
  S.link = m;
  const pill = (id, cls, text) => { $(id).className = `pill ${cls}`; $(id).lastChild.textContent = text; };
  const b = m.bridge;
  if (m.sim) pill("st-bridge", "sim", "离线仿真");
  else pill("st-bridge", b ? "ok" : "bad", b ? `发射端 · CH${b.channel}` : "发射端 没回话");
  pill("st-peer", b ? (b.peer ? "ok" : "warn") : "", b ? (b.peer ? "车载端" : "车载端 没连上") : "车载端");
  const st = m.car_state;
  pill("st-car", m.car_alive ? (st === 2 ? "warn" : "ok") : "bad",
    m.car_alive ? `主控${st === 2 ? " · 无力" : st === 1 ? " · 演示" : ""}` : "主控 没数据");
  $("st-rssi").textContent = b ? `${b.rssi} dBm` : "—";
  $("st-rtt").textContent = m.rtt !== null ? `${Math.round(m.rtt)} ms` : "—";
  $("st-wave").textContent = m.wave_hz ? `${m.wave_hz} Hz` : "—";
  $("st-loss").textContent = m.wave_hz ? `${m.wave_loss.toFixed(1)}%` : "—";
  $("st-loss-wrap").classList.toggle("bad", m.wave_loss > 5);
  $("st-loss-wrap").title = `按车端时间戳算的波形丢帧率（最近 2 s）\n电脑收到 ${m.rx_ok} 帧，校验错 ${m.rx_err} 次`;
}

// 示波器上方的横幅。undo 给了就多一个“撤回这次修改”
function notice(title, text, undo = null) {
  $("banner-title").textContent = title;
  $("banner-text").textContent = text;
  $("banner-undo").hidden = !undo;
  $("banner-undo").onclick = () => { undo(); $("banner").hidden = true; };
  $("banner").hidden = false;
  log("warn", `${title}：${text}`);
}

function onGuard(m) {
  const row = m.change ? S.rows.get(m.change.id) : null;
  notice("振荡保护已急停", m.reason + (row ? `。最近一次修改（${m.change.ago} s 前）：${label(row)} ` +
    `${fmtP(m.change.old, row.p) || "—"} → ${fmtP(m.change.new, row.p)}` : ""),
    row && m.change.old !== null ? () => { row.staged = m.change.old; commit(row); } : null);
}

// ---------------------------------------------------------------- 对比 config.h、预设

function fillDiff() {
  const body = $("diff-body");
  const keep = new Set([...body.querySelectorAll("input:not(:checked)")].map((c) => Number(c.dataset.id)));
  body.replaceChildren();
  const rows = [...S.rows.values()].filter((r) => {
    const v = r.car ?? r.staged;
    return v !== null && r.cfg !== null && !eq(v, r.cfg);
  });
  for (const r of rows) {
    const tr = el("tr");
    const cb = el("input");
    cb.type = "checkbox";
    cb.checked = !keep.has(r.p.pid);
    cb.dataset.id = r.p.pid;
    cb.onchange = requestDefines;
    const td0 = el("td");
    td0.append(cb);
    tr.append(td0, el("td", "", label(r)), el("td", "macro", r.p.macro),
      el("td", "num", fmtP(r.cfg, r.p)), el("td", "num", fmtP(r.car ?? r.staged, r.p)));
    body.append(tr);
  }
  $("diff-sub").textContent = rows.length
    ? `共 ${rows.length} 项。“当前”是车端回读的值，没连车时是界面上改了的值。config.h 来自${S.meta.config_source}。`
    : "当前值和 config.h 都一样，没有要写回的。";
  requestDefines();
}

function requestDefines() {
  const items = [...$("diff-body").querySelectorAll("input:checked")].map((c) => {
    const r = S.rows.get(Number(c.dataset.id));
    return { id: r.p.pid, value: r.car ?? r.staged };
  });
  if (items.length) send({ t: "defines", items });
  else $("diff-code").textContent = "（没有选中的参数）";
}

function exportPreset() {
  const data = {};
  for (const r of S.rows.values()) {
    const v = r.car ?? r.staged ?? r.cfg;
    if (v !== null) data[r.p.macro] = Number(v.toPrecision(7));
  }
  download(`rm-tuner-preset-${stamp()}.json`, JSON.stringify(data, null, 2), "application/json");
  log("info", "预设已导出（浏览器的下载目录）");
}

async function importPreset(file) {
  let data;
  try { data = JSON.parse(await file.text()); } catch { log("error", "预设文件不是合法的 JSON"); return; }
  let n = 0;
  const skipped = [];
  for (const r of S.rows.values()) {
    if (!(r.p.macro in data)) continue;
    const v = Number(data[r.p.macro]);
    if (!Number.isFinite(v) || v < r.p.lo || v > r.p.hi) { skipped.push(`${r.p.macro}（超范围）`); continue; }
    if (isFrozen(r)) {
      if (!eq(v, r.car ?? r.cfg)) skipped.push(`${r.p.macro}（${r.state === "missing" ? "车端没有" : `${r.p.lock}，没解锁`}）`);
      continue;
    }
    if (eq(v, r.car)) continue;
    r.staged = v;
    n++;
    paintRow(r);
  }
  updateFoot();
  log("info", `导入了 ${n} 项改动，还没下发（点「下发改动」）` + (skipped.length ? `；跳过 ${skipped.join("、")}` : ""));
}

// ---------------------------------------------------------------- 事件绑定

function estopNow() {
  if (!S.connected) return;
  send({ t: "estop" });
  if (testActive()) {
    clearTimeout(S.test.timer);
    S.test.state = "stopped";
    exStatus("已急停");
  }
  log("warn", "已发急停");
}

$("spin").onclick = () => send({ t: "spin", on: !S.spin });
$("estop").onclick = () => {
  if (S.estop) send({ t: "estop", release: true });      // 解除以后还是无力，要重新使能，所以不用再确认
  else estopNow();
};
$("connect").onclick = () => {
  if (S.connected) { send({ t: "disconnect" }); return; }
  const port = $("port").value;
  store.set("port", port);
  const host = $("host").value.trim() || $("host").defaultValue;
  const udpPort = Number($("udp-port").value) || Number($("udp-port").defaultValue);
  $("host").value = host;
  $("udp-port").value = udpPort;
  store.set("host", host);
  store.set("udpPort", udpPort);
  send({ t: "connect", port, host, udpPort, baud: Number($("baud").value), group: S.group });
};
$("port").onchange = showLinkKind;
$("host").value = store.get("host", $("host").defaultValue);
$("udp-port").value = store.get("udpPort", Number($("udp-port").defaultValue));
$("refresh").onclick = () => send({ t: "ports" });
$("guard").onchange = () => send({ t: "guard", on: $("guard").checked });
$("theme").onclick = () => {
  const dark = getComputedStyle(document.documentElement).colorScheme === "dark";
  store.set("theme", dark ? "light" : "dark");
  applyTheme();
};
matchMedia("(prefers-color-scheme: dark)").addEventListener("change", applyTheme);

$("pull").onclick = () => send({ t: "get_all" });
$("push").onclick = () => dirtyRows().forEach(commit);
$("revert").onclick = () => {
  for (const r of S.rows.values()) {
    clearTimeout(r.timer);
    r.staged = null;
    r.invalid = false;
    if (r.state !== "pending") r.state = "";
    paintRow(r);
  }
  updateFoot();
};
$("more").onclick = (e) => { e.stopPropagation(); $("more-menu").hidden = !$("more-menu").hidden; };
document.addEventListener("click", () => { $("more-menu").hidden = true; });
$("more-menu").onclick = async (e) => {
  const act = e.target.closest("button")?.dataset.act;
  if (act === "diff") { fillDiff(); $("diff-dialog").showModal(); }
  else if (act === "export") exportPreset();
  else if (act === "import") $("import-file").click();
  else if (act === "reset") {
    if (!S.connected) { log("warn", "还没连接"); return; }
    if (await confirmDlg("车端恢复默认值？", "车端所有参数回到固件编译时的值，运行中改过的都会丢掉。云台要在「无力」。", "恢复默认")) {
      send({ t: "reset_default" });
    }
  }
};
$("import-file").onchange = (e) => { if (e.target.files[0]) importPreset(e.target.files[0]); e.target.value = ""; };
$("diff-copy").onclick = async () => {
  try {
    await navigator.clipboard.writeText($("diff-code").textContent);
    $("diff-copy").textContent = "已复制";
    setTimeout(() => { $("diff-copy").textContent = "复制 #define"; }, 1500);
  } catch { log("error", "复制失败，可以直接选中文字复制"); }
};

$("pause").onclick = () => scope.setLive(!scope.live);
$("clear").onclick = () => scope.clear();
$("csv").onclick = () => {
  const g = S.meta?.wave_groups.find((x) => x.id === S.group);
  if (!scope.n) { log("warn", "示波器里没有数据"); return; }
  download(`rm-tuner-${g?.name ?? "wave"}-${stamp()}.csv`, "\ufeff" + scope.toCSV(), "text/csv");
};
$("ex-send").onclick = sendExcite;
$("ms-start").onclick = startMeasure;
$("msr-write").onclick = writeMeasured;
$("ex-amp").addEventListener("input", updateHint);
$("ex-freq").addEventListener("input", updateHint);
$("ex-stop").onclick = () => {
  if (!S.connected) return;
  send({ t: "excite_stop", axis: S.axis, req: S.req++ });
  const tst = S.test;
  if (tst && tst.state === "running") {
    clearTimeout(tst.timer);
    tst.state = "stopped";
    setTimeout(() => analyze(tst), 300);
  }
};
$("res-redo").onclick = () => { if (S.lastTest) analyze(S.lastTest); };
$("sweep-clear").onclick = () => { S.sweep = []; renderSweep(); };
$("banner-close").onclick = () => { $("banner").hidden = true; };
$("log-toggle").onclick = () => {
  const d = $("log-drawer");
  d.hidden = !d.hidden;
  if (!d.hidden) { $("log-list").replaceChildren(); S.logs.forEach(appendLog); }
};

document.addEventListener("keydown", (e) => {
  if (e.key === "Escape") {
    if (S.connected) { e.preventDefault(); estopNow(); }
    return;
  }
  if (e.code === "Space" && !e.target.closest?.("input, select, textarea, dialog")) {
    e.preventDefault();
    scope.setLive(!scope.live);
  }
});
// 点过的按钮不留焦点，免得空格又按到它
document.addEventListener("click", (e) => {
  const b = e.target.closest?.("button");
  if (b && !b.closest("dialog")) b.blur();
});

setInterval(() => {
  S.chips.forEach((c, i) => { c.val.textContent = fmtValue(scope.latest(i), c.unit); });
  const fresh = scope.n > 0 && performance.now() - scope.lastArrive < 1500;
  const empty = $("empty");
  if (!S.connected) {
    empty.hidden = false;
    $("empty-title").textContent = "未连接";
    $("empty-text").textContent = "选发射端 ESP32 的串口或「树莓派」后点「连接」；没带车可以选「离线仿真」先看效果";
  } else if (!fresh && scope.live) {
    const l = S.link;
    const udp = document.body.classList.contains("udp");
    empty.hidden = false;
    $("empty-title").textContent = "等波形数据…";
    $("empty-text").textContent = !udp && !l?.bridge ? "串口开了，还没收到发射端 ESP32 的链路状态：波特率、串口选对了吗"
      : !udp && !l.bridge.peer ? "发射端在线，车载端 ESP32 没连上：车上通电了吗，信道一致吗"
        : !l?.car_alive ? (udp ? "主控没回话：pi_bridge 开着吗、C 板上电了吗、电脑和树莓派在同一个网吗"
          : "车载端在线，主控没回话：C 板上电了吗，它和车载端 ESP32 的串口接对了吗")
          : l.tuner_ok === false ? "主控在线，但不回调参帧：C 板烧的固件里有 App/tuner 吗"
            : S.waveErr || "主控在线，正在开波形";
  } else {
    empty.hidden = true;
  }
  const tst = S.test;
  if (tst?.state === "running") {
    exStatus(`进行中 ${((performance.now() - tst.ackAt) / 1000).toFixed(1)} / ${(tst.dur / 1000).toFixed(1)} s`);
  }
  markSeg($("span-tabs"), scope.span);
}, 100);
setInterval(() => { if (!S.connected) send({ t: "ports" }); }, 3000);

applyTheme();
connectWs();
