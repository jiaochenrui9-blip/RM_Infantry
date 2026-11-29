/*
 * RM-Link 上位机主程序: 控制解算 / 收发调度 / 渲染
 */
(function () {
  'use strict';
  const L = window.RMLink;
  const { SerialTransport, SimTransport } = window.Transports;
  const $ = (id) => document.getElementById(id);
  const DEG = Math.PI / 180;
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const approach = (cur, tgt, step) => (cur < tgt ? Math.min(tgt, cur + step) : Math.max(tgt, cur - step));
  const wrap180 = (d) => { d = ((d + 180) % 360 + 360) % 360 - 180; return d; };
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  /* ===================== 配置 ===================== */
  const DEFAULT_CFG = { maxV: 3000, maxW: 6000, spin: 8000, acc: 6000, sens: 0.08, rate: 50, fs: 200, level: 60, team: 'blue', transport: 'sim', baud: 921600, rcRaw: true, kb: true, pad: true, follow: true };
  let cfg = Object.assign({}, DEFAULT_CFG);
  try { Object.assign(cfg, JSON.parse(localStorage.getItem('rmlink.cfg') || '{}')); } catch (e) { /* ignore */ }
  const saveCfg = () => { try { localStorage.setItem('rmlink.cfg', JSON.stringify(cfg)); } catch (e) { /* ignore */ } };

  const MODES = [
    { id: L.MODE.RELAX, name: '无力', en: 'RELAX', ico: '⏻', key: 'V', num: '1', cls: 'relax' },
    { id: L.MODE.FOLLOW, name: '跟随', en: 'FOLLOW', ico: '⇧', key: 'Z', num: '2' },
    { id: L.MODE.SPIN, name: '小陀螺', en: 'SPIN', ico: '⟳', key: 'F', num: '3' },
    { id: L.MODE.INDEPENDENT, name: '独立', en: 'INDEPENDENT', ico: '✥', key: 'X', num: '4' },
    { id: L.MODE.PRECISE, name: '精准', en: 'PRECISE', ico: '◎', key: 'C', num: '5' },
    { id: L.MODE.AUTO, name: '自主', en: 'AUTO', ico: '⌬', key: '6', num: '6' },
  ];
  const modeById = (id) => MODES.find((m) => m.id === id) || MODES[0];

  /* ===================== 状态 ===================== */
  const st = {
    mode: L.MODE.RELAX, lastActiveMode: L.MODE.FOLLOW,
    estop: false, estopRepeat: 0, friction: false,
    vx: 0, vy: 0, wz: 0, yawT: 0, pitchT: 0,
    shoot: 0, flags: 0, src: '键鼠',
    // 反馈
    car: null, carT: 0, link: null, linkT: 0, rtt: null,
    pos: { x: 0, y: 0 }, odo: 0, trail: [],
    headPred: 0, gyawDisp: 0,
    bullets: [], lastShot: 0,
    // 统计
    txCount: 0, rxCount: 0, txWin: [], rxWin: [],
    hist: [],
  };

  /* ===================== 传输 ===================== */
  let transport = null;
  const enc = new L.Encoder();
  const parser = new L.Parser(onFrame);
  const frameLog = [];
  const eventLog = [];
  let logPaused = false;

  function logFrame(dir, f) {
    if (logPaused) return;
    frameLog.push({ t: performance.now(), dir, cmd: f.cmd, seq: f.seq, raw: f.raw });
    if (frameLog.length > 300) frameLog.splice(0, frameLog.length - 300);
  }
  function logEvent(msg, lvl) {
    const d = new Date();
    eventLog.push({ ts: d.toTimeString().slice(0, 8), msg, lvl: lvl || '' });
    if (eventLog.length > 200) eventLog.shift();
    renderEvents();
  }

  function tx(cmd, obj) {
    if (!transport || !transport.isOpen) return null;
    const seq = enc.seq;
    const raw = enc.encode(cmd, obj);
    transport.write(raw);
    st.txCount++;
    st.txWin.push(performance.now());
    logFrame('tx', { cmd, seq, raw });
    return raw;
  }

  function onFrame(f) {
    st.rxCount++;
    st.rxWin.push(performance.now());
    logFrame('rx', f);
    const p = f.payload;
    if (!p) return;
    const now = performance.now();
    switch (f.cmd) {
      case L.CMD.CAR_STATUS: {
        const first = !st.car || now - st.carT > 1000;
        st.car = p; st.carT = now;
        st.headPred = p.heading / 100;
        if (first) { st.gyawDisp = p.gimbal_yaw / 100; logEvent('车辆上线', 'ev-ok'); }
        break;
      }
      case L.CMD.LINK_STATUS: st.link = p; st.linkT = now; break;
      case L.CMD.HEARTBEAT:
        if (p.src === 2) {
          const rtt = ((now >>> 0) - p.timestamp) >>> 0;
          if (rtt < 5000) st.rtt = st.rtt == null ? rtt : st.rtt * 0.7 + rtt * 0.3;
        }
        break;
      case L.CMD.ACK:
        logEvent(`ACK ${L.CMD_NAME[p.cmd_id] || p.cmd_id} seq=${p.seq} → ${['OK', '未知参数', '越界'][p.result] || p.result}`, p.result ? 'ev-warn' : 'ev-ok');
        break;
      default: break;
    }
  }

  async function connect() {
    if (transport && transport.isOpen) return disconnect();
    const kind = $('sel-transport').value;
    const t = kind === 'serial' ? new SerialTransport(parseInt($('sel-baud').value, 10)) : new SimTransport();
    t.onData((u8) => parser.push(u8));
    t.onClose((why) => { logEvent(why, 'ev-bad'); afterDisconnect(); });
    try {
      const desc = await t.connect();
      transport = t;
      $('btn-connect').textContent = '断开';
      $('btn-connect').classList.add('danger');
      $('sel-transport').disabled = $('sel-baud').disabled = true;
      logEvent(`已连接: ${desc}`, 'ev-ok');
      setTimeout(pushParams, 150);
      window.addEventListener('beforeunload', beforeUnload);
    } catch (e) {
      if (e && e.name === 'NotFoundError') logEvent('未选择串口', 'ev-warn');
      else { logEvent('连接失败: ' + (e.message || e), 'ev-bad'); toast('连接失败: ' + (e.message || e)); }
    }
  }
  async function disconnect() {
    if (!transport) return;
    // 断开前发送停车
    st.vx = st.vy = st.wz = 0;
    tx(L.CMD.CHASSIS_CMD, { mode: L.MODE.RELAX, flags: 0, yaw: wrap180(st.yawT) * 100, pitch: st.pitchT * 100 });
    await new Promise((r) => setTimeout(r, 30));
    await transport.disconnect();
    logEvent('已断开');
    afterDisconnect();
  }
  function afterDisconnect() {
    transport = null;
    st.car = null; st.link = null; st.rtt = null;
    $('btn-connect').textContent = '连接';
    $('btn-connect').classList.remove('danger');
    $('sel-transport').disabled = $('sel-baud').disabled = false;
    window.removeEventListener('beforeunload', beforeUnload);
  }
  function beforeUnload(e) { e.preventDefault(); e.returnValue = ''; }

  function pushParams() {
    if (!transport) return;
    [[L.PARAM.MAX_SPEED, cfg.maxV], [L.PARAM.MAX_WZ, cfg.maxW], [L.PARAM.SPIN_WZ, cfg.spin], [L.PARAM.ACCEL, cfg.acc], [L.PARAM.FAILSAFE_MS, cfg.fs]]
      .forEach(([id, v], i) => setTimeout(() => tx(L.CMD.PARAM_SET, { param_id: id, value: v }), i * 15));
  }

  /* ===================== 模式 / 动作 ===================== */
  function setMode(id, quiet) {
    if (st.mode === id) return;
    st.mode = id;
    if (id !== L.MODE.RELAX && id !== L.MODE.SPIN) st.lastActiveMode = id;
    renderModes();
    if (!quiet) logEvent(`模式 → ${modeById(id).name} (${modeById(id).en})`);
  }
  function toggleSpin() { setMode(st.mode === L.MODE.SPIN ? st.lastActiveMode : L.MODE.SPIN); }
  function cycleMode() {
    const order = [L.MODE.FOLLOW, L.MODE.SPIN, L.MODE.INDEPENDENT, L.MODE.PRECISE];
    const i = order.indexOf(st.mode);
    setMode(order[(i + 1) % order.length]);
  }
  function setEstop(on, reason) {
    if (st.estop === on) return;
    st.estop = on;
    st.estopRepeat = 3;
    st.estopReason = reason || 0;
    $('btn-estop').classList.toggle('active', on);
    logEvent(on ? '⚠ 急停触发' : '急停解除', on ? 'ev-bad' : 'ev-ok');
  }
  function toggleFriction() {
    st.friction = !st.friction;
    $('tgl-fric').classList.toggle('on', st.friction);
    logEvent(`摩擦轮 ${st.friction ? '开启' : '关闭'}`);
  }
  function recenter() {
    const heading = st.car ? st.car.heading / 100 : 0;
    st.yawT = heading; st.pitchT = 0;
    st.pos = { x: 0, y: 0 }; st.odo = 0; st.trail = [];
    logEvent('云台回中 / 里程复位');
  }
  function setLevel(v) {
    cfg.level = clamp(Math.round(v / 10) * 10, 10, 100);
    saveCfg();
    $('v-level').textContent = cfg.level + '%';
    Array.from($('level-bar').children).forEach((el, i) => el.classList.toggle('on', i < cfg.level / 10));
  }

  /* ===================== 输入 ===================== */
  const stage = $('stage');
  const input = new InputManager(stage);
  const joyState = input.joy;
  const stick = new VirtualStick($('joy'), joyState);

  input.on('press', (k) => {
    switch (k) {
      case 'R': toggleFriction(); break;
      case 'F': toggleSpin(); break;
      case 'G': cycleMode(); break;
      case 'Z': setMode(L.MODE.FOLLOW); break;
      case 'X': setMode(L.MODE.INDEPENDENT); break;
      case 'C': setMode(L.MODE.PRECISE); break;
      case 'V': setMode(L.MODE.RELAX); break;
      case 'B': recenter(); break;
      case 'SPACE': setEstop(!st.estop, 0); break;
      case '`': toggleHelp(); break;
      default:
        if (/^[1-6]$/.test(k)) setMode(MODES[parseInt(k, 10) - 1].id);
    }
  });
  input.on('wheel', (d) => setLevel(cfg.level - d * 10));
  input.on('lock', (locked) => stage.classList.toggle('locked', locked));
  input.on('blur', () => { if (input.locked) input.exitLock(); });

  let padPrev = {};
  function padEdges(p) {
    if (!p) { padPrev = {}; return; }
    const edge = (k) => p[k] && !padPrev[k];
    if (edge('a')) toggleFriction();
    if (edge('y')) toggleSpin();
    if (edge('x')) cycleMode();
    if (edge('back')) setEstop(!st.estop, 0);
    if (edge('start') && st.mode === L.MODE.RELAX) setMode(st.lastActiveMode);
    padPrev = Object.assign({}, p);
  }

  /* ===================== 控制循环 ===================== */
  let lastTick = performance.now();
  let lastHb = 0;
  let fireHint = 0;
  function controlTick() {
    const now = performance.now();
    const dt = clamp((now - lastTick) / 1000, 0.001, 0.1);
    lastTick = now;
    const keys = cfg.kb ? input.keys : new Set();
    const mouse = input.consumeMouse();
    const pad = cfg.pad ? input.pollGamepad(0.12) : null;
    padEdges(pad);

    // ---- 平移输入 ----
    let fx = (keys.has('W') ? 1 : 0) - (keys.has('S') ? 1 : 0);
    let fy = (keys.has('A') ? 1 : 0) - (keys.has('D') ? 1 : 0);
    const m = Math.hypot(fx, fy); if (m > 1) { fx /= m; fy /= m; }
    let src = '键鼠';
    let analog = 1;
    if (joyState.active) { fx = -joyState.y; fy = -joyState.x; src = '虚拟摇杆'; }
    else if (pad && (Math.abs(pad.lx) + Math.abs(pad.ly) > 0)) { fx = -pad.ly; fy = -pad.lx; src = '手柄'; }
    if (src !== '键鼠') analog = 1;
    let rot = (keys.has('Q') ? 1 : 0) - (keys.has('E') ? 1 : 0);
    if (pad) rot += (pad.lb ? 1 : 0) - (pad.rb ? 1 : 0);

    const boost = (keys.has('SHIFT') ? 1.5 : 1) * (keys.has('CTRL') ? 0.3 : 1);
    const scale = (cfg.level / 100) * boost * analog;
    const tvx = clamp(fx * cfg.maxV * scale, -cfg.maxV, cfg.maxV);
    const tvy = clamp(fy * cfg.maxV * scale, -cfg.maxV, cfg.maxV);
    const twz = clamp(rot * cfg.maxW * Math.max(0.4, cfg.level / 100), -cfg.maxW, cfg.maxW);

    const active = st.mode !== L.MODE.RELAX && !st.estop;
    if (active) {
      // RM 风格斜坡: 加速按 acc, 反向/松手按 2*acc 制动
      const rampV = (cur, tgt) => approach(cur, tgt, cfg.acc * dt * ((Math.sign(tgt) !== Math.sign(cur) || Math.abs(tgt) < Math.abs(cur)) ? 2 : 1));
      st.vx = rampV(st.vx, tvx);
      st.vy = rampV(st.vy, tvy);
      st.wz = approach(st.wz, twz, cfg.maxW * 4 * dt);
    } else {
      st.vx = st.vy = st.wz = 0;
    }

    // ---- 云台 ----
    if (active) {
      st.yawT -= mouse.dx * cfg.sens;
      st.pitchT -= mouse.dy * cfg.sens * 0.7;
      if (pad) { st.yawT -= pad.rx * 240 * dt; st.pitchT -= pad.ry * 120 * dt; if (Math.abs(pad.rx) + Math.abs(pad.ry) > 0 && src === '键鼠') src = '手柄'; }
      st.pitchT = clamp(st.pitchT, -20, 35);
    } else if (st.car) {
      // 无力/急停时云台目标跟随实际角度, 使能瞬间不跳变
      st.yawT = st.car.gimbal_yaw / 100;
      st.pitchT = st.car.gimbal_pitch / 100;
    }
    if (st.yawT > 1e5 || st.yawT < -1e5) st.yawT = wrap180(st.yawT);

    // ---- 发射 ----
    const fireBtn = (input.mouse.l && input.locked) || (pad && pad.rt > 0.5);
    const aim = (input.mouse.r && input.locked) || (pad && pad.lt > 0.5);
    let fire = false;
    st.shoot = 0;
    if (fireBtn && active) {
      if (st.friction) { fire = true; st.shoot = (input.locked && now - input.mouse.lDown > 250) || (pad && pad.rt > 0.5) ? 2 : 1; }
      else if (now - fireHint > 2000) { fireHint = now; toast('请先开启摩擦轮 (R)'); }
    }
    st.flags = (active ? L.FLAG.ENABLE : 0) | (st.friction ? L.FLAG.FRICTION : 0) | (fire ? L.FLAG.FIRE : 0) | (aim ? L.FLAG.AIM : 0) | (st.estop ? L.FLAG.ESTOP : 0);
    st.src = src;

    // ---- 发送 ----
    if (transport && transport.isOpen) {
      if (st.estopRepeat > 0) { st.estopRepeat--; tx(L.CMD.ESTOP, { active: st.estop ? 1 : 0, reason: st.estopReason || 0 }); }
      tx(L.CMD.CHASSIS_CMD, {
        mode: st.mode, flags: st.flags, vx: st.vx, vy: st.vy, wz: st.wz,
        yaw: wrap180(st.yawT) * 100, pitch: st.pitchT * 100, speed_level: cfg.level, shoot: st.shoot,
      });
      if (cfg.rcRaw) {
        tx(L.CMD.RC_INPUT, {
          mouse_x: mouse.dx, mouse_y: mouse.dy, mouse_z: mouse.wheel,
          press_l: input.mouse.l ? 1 : 0, press_r: input.mouse.r ? 1 : 0, keys: L.keysToMask(keys),
        });
      }
      if (now - lastHb >= 200) { lastHb = now; tx(L.CMD.HEARTBEAT, { timestamp: now >>> 0, src: 0, state: st.estop ? 2 : 0 }); }
    }
    mouseViz.dx = mouseViz.dx * 0.6 + mouse.dx; mouseViz.dy = mouseViz.dy * 0.6 + mouse.dy;
    if (mouse.wheel) { mouseViz.wheel = mouse.wheel; mouseViz.wheelT = now; }
  }
  const mouseViz = { dx: 0, dy: 0, wheel: 0, wheelT: 0 };
  let ctrlTimer = null;
  function restartControl() {
    clearInterval(ctrlTimer);
    ctrlTimer = setInterval(controlTick, 1000 / cfg.rate);
  }

  /* ===================== UI 构建 ===================== */
  function buildModes() {
    $('modes').innerHTML = MODES.map((m) => `
      <button class="mode ${m.cls || ''}" data-mode="${m.id}">
        <kbd>${m.key}</kbd>
        <div class="m-ico">${m.ico}</div>
        <div class="m-name">${m.name}</div>
        <div class="m-en">${m.en}</div>
      </button>`).join('');
    $('modes').addEventListener('click', (e) => {
      const b = e.target.closest('.mode');
      if (b) setMode(parseInt(b.dataset.mode, 10));
    });
    renderModes();
  }
  function renderModes() {
    document.querySelectorAll('.mode').forEach((b) => b.classList.toggle('on', parseInt(b.dataset.mode, 10) === st.mode));
  }

  const KEY_LAYOUT = [
    // [key, label, col, span, row]
    ['Q', '左旋', 3, 2, 1], ['W', '前进', 5, 2, 1], ['E', '右旋', 7, 2, 1], ['R', '摩擦轮', 9, 2, 1],
    ['1', '无力', 13, 2, 1], ['2', '跟随', 15, 2, 1], ['3', '陀螺', 17, 2, 1], ['4', '独立', 19, 2, 1], ['5', '精准', 21, 2, 1], ['6', '自主', 23, 2, 1],
    ['A', '左移', 4, 2, 2], ['S', '后退', 6, 2, 2], ['D', '右移', 8, 2, 2], ['F', '小陀螺', 10, 2, 2], ['G', '切模式', 12, 2, 2],
    ['SHIFT', '加速', 1, 4, 3], ['Z', '跟随', 5, 2, 3], ['X', '独立', 7, 2, 3], ['C', '精准', 9, 2, 3], ['V', '无力', 11, 2, 3], ['B', '回中', 13, 2, 3],
    ['CTRL', '减速', 1, 3, 4], ['SPACE', '急停', 7, 12, 4],
  ];
  function buildKeys() {
    const el = $('keys');
    el.style.gridTemplateColumns = 'repeat(24, 1fr)';
    el.innerHTML = KEY_LAYOUT.map(([k, lab, c, s, r]) =>
      `<div class="key" data-k="${k}" style="grid-column:${c}/span ${s};grid-row:${r}">${k === 'SPACE' ? 'Space' : k === 'SHIFT' ? 'Shift' : k === 'CTRL' ? 'Ctrl' : k}<small>${lab}</small></div>`).join('');
  }
  const keyEls = {};
  function renderKeys() {
    if (!keyEls.W) document.querySelectorAll('.key').forEach((e) => { keyEls[e.dataset.k] = e; });
    for (const k in keyEls) keyEls[k].classList.toggle('down', input.keys.has(k));
    keyEls.R.classList.toggle('latched', st.friction);
    keyEls.SPACE.classList.toggle('latched', st.estop);
    keyEls.F.classList.toggle('latched', st.mode === L.MODE.SPIN);
    MODES.forEach((m) => keyEls[m.num].classList.toggle('latched', st.mode === m.id));
  }

  function bindParams() {
    const P = [
      ['maxv', 'maxV', (v) => v + ' mm/s'], ['maxw', 'maxW', (v) => (v / 1000).toFixed(2) + ' rad/s'],
      ['spin', 'spin', (v) => (v / 1000).toFixed(2) + ' rad/s'], ['acc', 'acc', (v) => (v / 1000).toFixed(1) + ' m/s²'],
      ['sens', 'sens', (v) => (+v).toFixed(2) + ' °/px'], ['rate', 'rate', (v) => v + ' Hz'], ['fs', 'fs', (v) => v + ' ms'],
    ];
    P.forEach(([id, key, fmt]) => {
      const inp = $('p-' + id);
      inp.value = cfg[key];
      const upd = () => {
        const v = parseFloat(inp.value);
        cfg[key] = v;
        $('pv-' + id).textContent = fmt(v);
        inp.style.setProperty('--p', ((v - inp.min) / (inp.max - inp.min)) * 100 + '%');
      };
      inp.addEventListener('input', () => { upd(); saveCfg(); if (key === 'rate') restartControl(); });
      inp.addEventListener('change', () => { if (key !== 'sens' && key !== 'rate') pushParams(); });
      upd();
    });
    $('btn-push-params').onclick = () => { if (!transport) return toast('请先连接'); pushParams(); logEvent('参数已下发'); };
  }

  function bindToggles() {
    const T = [['tgl-rcraw', 'rcRaw'], ['tgl-kb', 'kb'], ['tgl-pad', 'pad']];
    T.forEach(([id, key]) => {
      const el = $(id);
      el.classList.toggle('on', !!cfg[key]);
      el.onclick = () => { cfg[key] = !cfg[key]; el.classList.toggle('on', cfg[key]); saveCfg(); };
    });
    $('tgl-fric').onclick = toggleFriction;
  }

  function toggleHelp() { $('help').classList.toggle('hidden'); }
  let toastEl = null, toastT = 0;
  function toast(msg) {
    if (!toastEl) { toastEl = document.createElement('div'); toastEl.className = 'toast'; document.body.appendChild(toastEl); }
    toastEl.textContent = msg; toastEl.style.opacity = 1;
    clearTimeout(toastT); toastT = setTimeout(() => { toastEl.style.opacity = 0; }, 1800);
  }

  function setTeam(t) {
    cfg.team = t; saveCfg();
    document.documentElement.dataset.team = t;
    colors = null;
  }

  /* ===================== 渲染: 场地 ===================== */
  const field = $('field');
  const fg = field.getContext('2d');
  let colors = null;
  const getColors = () => colors || (colors = { accent: css('--accent'), rgb: css('--accent-rgb'), ok: css('--ok'), warn: css('--warn'), bad: css('--bad'), dim: css('--dim') });
  const OBSTACLES = [
    { x: 2.2, y: 1.6, w: 0.8, h: 0.8 }, { x: -2.6, y: 1.2, w: 0.4, h: 1.8 }, { x: -1.5, y: -2.4, w: 2.0, h: 0.35 },
    { x: 3.4, y: -1.8, w: 0.6, h: 1.4 }, { x: 0, y: 4.2, w: 3, h: 0.3 }, { x: -4.5, y: -0.5, w: 0.8, h: 0.8 },
  ];
  // 世界系: X 右, Y 上, 角度 θ 从"上"逆时针; 前向 = (-sinθ, cosθ)
  const fwd = (t) => ({ x: -Math.sin(t), y: Math.cos(t) });

  function drawField(dtS) {
    const dpr = window.devicePixelRatio || 1;
    const W = field.clientWidth, H = field.clientHeight;
    if (field.width !== Math.round(W * dpr) || field.height !== Math.round(H * dpr)) { field.width = Math.round(W * dpr); field.height = Math.round(H * dpr); }
    const g = fg;
    const C = getColors();
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);

    const online = st.car && performance.now() - st.carT < 500;
    const car = st.car;
    // ---- 位姿预测/航位推算 ----
    let vxs = 0, vys = 0, wzs = 0;
    if (online) {
      vxs = car.vx / 1000; vys = car.vy / 1000; wzs = car.wz / 1000;
      st.headPred += (wzs / DEG) * dtS;
      const gTarget = car.gimbal_yaw / 100;
      st.gyawDisp += wrap180(gTarget - st.gyawDisp) * Math.min(1, dtS * 18);
      const gy = st.gyawDisp * DEG;
      const f = fwd(gy), l = fwd(gy + Math.PI / 2);
      const wx = vxs * f.x + vys * l.x, wy = vxs * f.y + vys * l.y;
      st.pos.x += wx * dtS; st.pos.y += wy * dtS;
      st.odo += Math.hypot(wx, wy) * dtS;
      const lt = st.trail[st.trail.length - 1];
      if (!lt || Math.hypot(lt.x - st.pos.x, lt.y - st.pos.y) > 0.04) { st.trail.push({ x: st.pos.x, y: st.pos.y }); if (st.trail.length > 600) st.trail.shift(); }
    }
    const heading = st.headPred * DEG;
    const gyaw = st.gyawDisp * DEG;

    const S = Math.max(40, Math.min(W, H) / 7.5); // px / m
    if (!st.cam) st.cam = { x: 0, y: 0 };
    const camT = cfg.follow ? st.pos : { x: 0, y: 0 };
    st.cam.x += (camT.x - st.cam.x) * Math.min(1, dtS * 6);
    st.cam.y += (camT.y - st.cam.y) * Math.min(1, dtS * 6);
    const cx = W / 2, cy = H / 2;
    const sx = (x) => cx + (x - st.cam.x) * S;
    const sy = (y) => cy - (y - st.cam.y) * S;

    // ---- 网格 ----
    const x0 = st.cam.x - W / 2 / S, x1 = st.cam.x + W / 2 / S, y0 = st.cam.y - H / 2 / S, y1 = st.cam.y + H / 2 / S;
    g.lineWidth = 1;
    for (let gx = Math.floor(x0 * 2) / 2; gx <= x1; gx += 0.5) {
      const major = Math.abs(gx - Math.round(gx)) < 1e-6;
      g.strokeStyle = major ? 'rgba(110,150,200,.13)' : 'rgba(110,150,200,.05)';
      g.beginPath(); g.moveTo(Math.round(sx(gx)) + 0.5, 0); g.lineTo(Math.round(sx(gx)) + 0.5, H); g.stroke();
    }
    for (let gy2 = Math.floor(y0 * 2) / 2; gy2 <= y1; gy2 += 0.5) {
      const major = Math.abs(gy2 - Math.round(gy2)) < 1e-6;
      g.strokeStyle = major ? 'rgba(110,150,200,.13)' : 'rgba(110,150,200,.05)';
      g.beginPath(); g.moveTo(0, Math.round(sy(gy2)) + 0.5); g.lineTo(W, Math.round(sy(gy2)) + 0.5); g.stroke();
    }
    // 原点 / 基地
    g.save(); g.translate(sx(0), sy(0));
    g.strokeStyle = `rgba(${C.rgb},.35)`; g.lineWidth = 2;
    g.beginPath(); for (let i = 0; i < 6; i++) { const a = (i / 6) * Math.PI * 2 + Math.PI / 6; g.lineTo(Math.cos(a) * 0.75 * S, Math.sin(a) * 0.75 * S); } g.closePath(); g.stroke();
    g.fillStyle = `rgba(${C.rgb},.05)`; g.fill();
    g.fillStyle = `rgba(${C.rgb},.5)`; g.font = '600 11px ' + css('--mono'); g.textAlign = 'center'; g.fillText('BASE', 0, 4);
    g.restore();
    // 障碍
    OBSTACLES.forEach((o) => {
      const px = sx(o.x - o.w / 2), py = sy(o.y + o.h / 2);
      g.fillStyle = 'rgba(70,90,120,.22)'; g.strokeStyle = 'rgba(140,170,210,.35)'; g.lineWidth = 1.2;
      g.fillRect(px, py, o.w * S, o.h * S); g.strokeRect(px + 0.5, py + 0.5, o.w * S, o.h * S);
      g.save(); g.beginPath(); g.rect(px, py, o.w * S, o.h * S); g.clip();
      g.strokeStyle = 'rgba(140,170,210,.08)';
      for (let d = -o.h * S; d < o.w * S; d += 8) { g.beginPath(); g.moveTo(px + d, py + o.h * S); g.lineTo(px + d + o.h * S, py); g.stroke(); }
      g.restore();
    });

    // ---- 轨迹 ----
    if (st.trail.length > 1) {
      for (let i = 1; i < st.trail.length; i++) {
        const a = i / st.trail.length;
        g.strokeStyle = `rgba(${C.rgb},${(a * 0.55).toFixed(3)})`; g.lineWidth = 1 + a * 2;
        g.beginPath(); g.moveTo(sx(st.trail[i - 1].x), sy(st.trail[i - 1].y)); g.lineTo(sx(st.trail[i].x), sy(st.trail[i].y)); g.stroke();
      }
    }

    // ---- 弹丸 ----
    const now = performance.now();
    if (online && (car.flags & L.FLAG.FIRE) && (car.flags & L.FLAG.FRICTION)) {
      const interval = st.shoot === 2 ? 80 : 300;
      if (now - st.lastShot > interval) {
        st.lastShot = now;
        const pitchF = Math.cos((car.gimbal_pitch / 100) * DEG);
        const f = fwd(gyaw);
        st.bullets.push({ x: st.pos.x + f.x * 0.42, y: st.pos.y + f.y * 0.42, vx: f.x * 16 * pitchF, vy: f.y * 16 * pitchF, life: 0.7, flash: 1 });
      }
    }
    st.bullets = st.bullets.filter((b) => (b.life -= dtS) > 0);
    st.bullets.forEach((b) => {
      b.x += b.vx * dtS; b.y += b.vy * dtS;
      g.fillStyle = '#d8ff6a'; g.shadowColor = '#b8ff3a'; g.shadowBlur = 10;
      g.beginPath(); g.arc(sx(b.x), sy(b.y), 3, 0, Math.PI * 2); g.fill();
      g.shadowBlur = 0;
    });

    // ---- 车 ----
    const px = sx(st.pos.x), py = sy(st.pos.y);
    const aimOn = online && (car.flags & L.FLAG.AIM);
    // 视野锥
    g.save(); g.translate(px, py); g.rotate(-gyaw);
    const fovR = 3.2 * S, fov = 22 * DEG;
    const grd = g.createRadialGradient(0, 0, 10, 0, 0, fovR);
    grd.addColorStop(0, `rgba(${C.rgb},${aimOn ? 0.32 : 0.18})`); grd.addColorStop(1, `rgba(${C.rgb},0)`);
    g.fillStyle = grd;
    g.beginPath(); g.moveTo(0, 0); g.arc(0, 0, fovR, -Math.PI / 2 - fov, -Math.PI / 2 + fov); g.closePath(); g.fill();
    g.restore();

    // 速度矢量 (世界系)
    if (online) {
      const f = fwd(gyaw), l = fwd(gyaw + Math.PI / 2);
      const wx = vxs * f.x + vys * l.x, wy = vxs * f.y + vys * l.y;
      const mag = Math.hypot(wx, wy);
      if (mag > 0.05) {
        const ex = px + wx * S * 0.6, ey = py - wy * S * 0.6;
        g.strokeStyle = C.ok; g.lineWidth = 2.5; g.shadowColor = C.ok; g.shadowBlur = 8;
        g.beginPath(); g.moveTo(px, py); g.lineTo(ex, ey); g.stroke();
        const a = Math.atan2(ey - py, ex - px);
        g.fillStyle = C.ok; g.beginPath(); g.moveTo(ex, ey); g.lineTo(ex - 9 * Math.cos(a - 0.4), ey - 9 * Math.sin(a - 0.4)); g.lineTo(ex - 9 * Math.cos(a + 0.4), ey - 9 * Math.sin(a + 0.4)); g.closePath(); g.fill();
        g.shadowBlur = 0;
      }
    }

    // 底盘
    g.save(); g.translate(px, py); g.rotate(-heading);
    const cw = 0.46 * S, ch = 0.52 * S;
    if (online && Math.abs(wzs) > 2.5) {
      g.strokeStyle = `rgba(${C.rgb},.5)`; g.lineWidth = 2;
      for (let i = 0; i < 3; i++) { const a0 = i * (Math.PI * 2 / 3) + now / 120 * Math.sign(-wzs); g.beginPath(); g.arc(0, 0, 0.42 * S, a0, a0 + 1.1); g.stroke(); }
    }
    g.shadowColor = `rgba(${C.rgb},.6)`; g.shadowBlur = 16;
    g.fillStyle = '#13213a'; g.strokeStyle = `rgba(${C.rgb},.95)`; g.lineWidth = 2;
    roundRect(g, -cw / 2, -ch / 2, cw, ch, 6); g.fill(); g.stroke();
    g.shadowBlur = 0;
    // 装甲板
    g.fillStyle = `rgba(${C.rgb},.9)`;
    [[0, -ch / 2, cw * 0.42, 3], [0, ch / 2, cw * 0.42, 3], [-cw / 2, 0, 3, ch * 0.4], [cw / 2, 0, 3, ch * 0.4]].forEach(([x, y, w2, h2]) => g.fillRect(x - w2 / 2, y - h2 / 2, w2, h2));
    // 麦轮
    const wW = 0.1 * S, wH = 0.17 * S;
    [[-1, -1], [1, -1], [-1, 1], [1, 1]].forEach(([ix, iy]) => {
      const wx2 = ix * (cw / 2 + wW / 2 + 1), wy2 = iy * (ch / 2 - wH / 2 - 2);
      g.fillStyle = '#1b2333'; g.strokeStyle = '#5c6b85'; g.lineWidth = 1;
      roundRect(g, wx2 - wW / 2, wy2 - wH / 2, wW, wH, 2); g.fill(); g.stroke();
      g.save(); g.beginPath(); g.rect(wx2 - wW / 2, wy2 - wH / 2, wW, wH); g.clip();
      g.strokeStyle = '#8a9ab3';
      const dir = ix * iy;
      const ph = (now / 40) % 6;
      for (let k = -3; k < 5; k++) { const yy = wy2 - wH / 2 + k * 5 + (online && Math.abs(vxs) > 0.05 ? ph * Math.sign(vxs) : 0); g.beginPath(); g.moveTo(wx2 - wW / 2, yy); g.lineTo(wx2 + wW / 2, yy + dir * 4); g.stroke(); }
      g.restore();
    });
    // 前向标识
    g.fillStyle = 'rgba(255,255,255,.75)'; g.beginPath(); g.moveTo(0, -ch / 2 + 4); g.lineTo(-5, -ch / 2 + 12); g.lineTo(5, -ch / 2 + 12); g.closePath(); g.fill();
    g.restore();

    // 云台
    g.save(); g.translate(px, py); g.rotate(-gyaw);
    g.fillStyle = '#1c2d4a'; g.strokeStyle = '#e6f2ff'; g.lineWidth = 1.5;
    g.beginPath(); g.arc(0, 0, 0.14 * S, 0, Math.PI * 2); g.fill(); g.stroke();
    g.fillStyle = '#e6f2ff'; roundRect(g, -3, -0.42 * S, 6, 0.3 * S, 2); g.fill();
    const recentShot = now - st.lastShot < 60;
    if (recentShot) { g.fillStyle = '#fff6b0'; g.shadowColor = '#ffd04a'; g.shadowBlur = 20; g.beginPath(); g.arc(0, -0.45 * S, 6, 0, Math.PI * 2); g.fill(); g.shadowBlur = 0; }
    g.restore();

    if (!online) {
      g.fillStyle = 'rgba(6,10,16,.35)'; g.fillRect(0, 0, W, H);
    }
    drawHud(g, W, H, C, online, gyaw, heading);
  }

  function roundRect(g, x, y, w, h, r) {
    g.beginPath(); g.moveTo(x + r, y); g.arcTo(x + w, y, x + w, y + h, r); g.arcTo(x + w, y + h, x, y + h, r); g.arcTo(x, y + h, x, y, r); g.arcTo(x, y, x + w, y, r); g.closePath();
  }

  function drawHud(g, W, H, C, online, gyaw, heading) {
    const mono = css('--mono');
    // ---- 顶部航向带 (云台 yaw) ----
    const tapeW = Math.min(520, W - 260), tx0 = W / 2 - tapeW / 2, ty = 14;
    g.fillStyle = 'rgba(6,10,16,.6)'; roundRect(g, tx0, ty, tapeW, 34, 6); g.fill();
    g.save(); g.beginPath(); g.rect(tx0, ty, tapeW, 34); g.clip();
    const yawDeg = gyaw / DEG; // 逆时针为正 → 罗盘显示用顺时针 0-360
    const comp = ((-yawDeg % 360) + 360) % 360;
    const ppd = tapeW / 120;
    g.font = '10px ' + mono; g.textAlign = 'center';
    for (let d = Math.floor(comp - 62); d <= comp + 62; d++) {
      if (d % 5) continue;
      const x = W / 2 + (d - comp) * ppd;
      const dd = ((d % 360) + 360) % 360;
      g.strokeStyle = 'rgba(200,220,245,.5)';
      g.beginPath(); g.moveTo(x, ty + 34); g.lineTo(x, ty + 34 - (dd % 15 === 0 ? 10 : 5)); g.stroke();
      if (dd % 15 === 0) {
        const lab = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[dd];
        g.fillStyle = lab ? C.accent : 'rgba(200,220,245,.7)';
        g.fillText(lab || String(dd), x, ty + 14);
      }
    }
    // 底盘航向标记
    const hcomp = (((-heading / DEG) % 360) + 360) % 360;
    let hd = hcomp - comp; if (hd > 180) hd -= 360; if (hd < -180) hd += 360;
    if (Math.abs(hd) < 60) { const x = W / 2 + hd * ppd; g.fillStyle = C.warn; g.beginPath(); g.moveTo(x, ty + 22); g.lineTo(x - 5, ty + 32); g.lineTo(x + 5, ty + 32); g.closePath(); g.fill(); }
    g.restore();
    g.fillStyle = C.accent; g.beginPath(); g.moveTo(W / 2, ty + 36); g.lineTo(W / 2 - 6, ty + 44); g.lineTo(W / 2 + 6, ty + 44); g.closePath(); g.fill();
    g.font = '600 12px ' + mono; g.fillStyle = '#fff'; g.textAlign = 'center';
    g.fillText(comp.toFixed(1) + '°', W / 2, ty + 58);

    // ---- 右侧 pitch 梯 ----
    const pitch = online ? st.car.gimbal_pitch / 100 : 0;
    const lx = W - 46, lcy = H / 2, lh = Math.min(220, H * 0.45);
    g.fillStyle = 'rgba(6,10,16,.55)'; roundRect(g, lx - 20, lcy - lh / 2, 52, lh, 6); g.fill();
    g.save(); g.beginPath(); g.rect(lx - 20, lcy - lh / 2, 52, lh); g.clip();
    g.font = '10px ' + mono; g.textAlign = 'left';
    for (let d = -40; d <= 40; d += 5) {
      const y = lcy - (d - pitch) * (lh / 60);
      g.strokeStyle = d === 0 ? C.accent : 'rgba(200,220,245,.45)';
      g.beginPath(); g.moveTo(lx - 12, y); g.lineTo(lx - (d % 10 ? 6 : 0), y); g.stroke();
      if (d % 10 === 0) { g.fillStyle = 'rgba(200,220,245,.7)'; g.fillText((d > 0 ? '+' : '') + d, lx + 3, y + 3); }
    }
    g.restore();
    g.fillStyle = C.accent; g.beginPath(); g.moveTo(lx - 22, lcy); g.lineTo(lx - 30, lcy - 5); g.lineTo(lx - 30, lcy + 5); g.closePath(); g.fill();
    g.font = '600 11px ' + mono; g.textAlign = 'center'; g.fillStyle = '#fff'; g.fillText('P ' + pitch.toFixed(1) + '°', lx + 6, lcy + lh / 2 + 16);

    // ---- 准星 (鼠标锁定时) ----
    if (input.locked) {
      const sp = 8 + Math.min(22, (Math.abs(st.vx) + Math.abs(st.vy)) / 220);
      const aim = input.mouse.r;
      g.strokeStyle = aim ? C.bad : '#ffffff'; g.lineWidth = 2; g.shadowColor = aim ? C.bad : `rgba(${C.rgb},1)`; g.shadowBlur = 6;
      const cx = W / 2, cy = H / 2;
      [[1, 0], [-1, 0], [0, 1], [0, -1]].forEach(([dx, dy]) => { g.beginPath(); g.moveTo(cx + dx * sp, cy + dy * sp); g.lineTo(cx + dx * (sp + 10), cy + dy * (sp + 10)); g.stroke(); });
      g.beginPath(); g.arc(cx, cy, 1.8, 0, Math.PI * 2); g.fillStyle = g.strokeStyle; g.fill();
      if (aim) { g.strokeRect(cx - 34, cy - 24, 68, 48); g.font = '600 10px ' + mono; g.fillText('AIM', cx, cy - 30); }
      g.shadowBlur = 0;
    }

    // ---- 左下模式 ----
    const m = modeById(st.mode);
    g.textAlign = 'left';
    g.fillStyle = 'rgba(6,10,16,.6)'; roundRect(g, 14, H - 76, 230, 62, 8); g.fill();
    g.fillStyle = st.mode === L.MODE.RELAX ? C.warn : C.accent;
    g.fillRect(14, H - 76, 4, 62);
    g.font = '700 22px ' + css('--sans'); g.fillText(m.name, 28, H - 46);
    const nameW = g.measureText(m.name).width;
    g.font = '600 11px ' + mono; g.fillStyle = 'rgba(200,220,245,.6)'; g.fillText(m.en, 28 + nameW + 12, H - 47);
    g.fillStyle = 'rgba(200,220,245,.85)'; g.font = '11px ' + mono;
    const fl = [];
    if (st.friction) fl.push('FRIC'); if (st.flags & L.FLAG.FIRE) fl.push('FIRE'); if (st.flags & L.FLAG.AIM) fl.push('AIM');
    g.fillText(`LV ${cfg.level}%  ${fl.join(' ') || '—'}`, 28, H - 26);

    // ---- 右下速度 ----
    const car = st.car;
    g.textAlign = 'right';
    g.fillStyle = 'rgba(6,10,16,.6)'; roundRect(g, W - 214, H - 76, 200, 62, 8); g.fill();
    g.fillStyle = '#fff'; g.font = '700 24px ' + mono;
    const spd = online ? Math.hypot(car.vx, car.vy) / 1000 : 0;
    g.fillText(spd.toFixed(2), W - 70, H - 42);
    g.font = '11px ' + mono; g.fillStyle = 'rgba(200,220,245,.6)'; g.fillText('m/s', W - 26, H - 42);
    g.fillStyle = 'rgba(200,220,245,.85)';
    g.fillText(`ω ${online ? (car.wz / 1000).toFixed(2) : '0.00'} rad/s`, W - 26, H - 24);

    // ---- 左上坐标 ----
    g.textAlign = 'left'; g.font = '11px ' + mono; g.fillStyle = 'rgba(200,220,245,.55)';
    g.fillText(`X ${st.pos.x.toFixed(2)}  Y ${st.pos.y.toFixed(2)} m`, 14, 24);
    g.fillText(`${fps.toFixed(0)} FPS  ·  ${cfg.rate} Hz TX`, 14, 40);
  }

  /* ===================== 渲染: 仪表 / 曲线 ===================== */
  function prepCanvas(c) {
    const dpr = window.devicePixelRatio || 1, w = c.clientWidth, h = c.clientHeight;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
    return { g, w, h };
  }
  function drawGauge(c, label, val, cmd, max, unit, digits) {
    const { g, w, h } = prepCanvas(c);
    const C = getColors(), mono = css('--mono');
    const cx = w / 2, cy = h * 0.6, r = Math.min(w / 2 - 8, h * 0.5);
    const a0 = Math.PI * 0.8, a1 = Math.PI * 2.2, mid = Math.PI * 1.5;
    const ang = (v) => mid + clamp(v / max, -1, 1) * (a1 - mid);
    g.lineCap = 'round';
    g.strokeStyle = '#1b2638'; g.lineWidth = 7; g.beginPath(); g.arc(cx, cy, r, a0, a1); g.stroke();
    for (let i = 0; i <= 10; i++) { const a = a0 + (a1 - a0) * (i / 10); g.strokeStyle = i === 5 ? 'rgba(200,220,245,.6)' : 'rgba(200,220,245,.2)'; g.lineWidth = 1; g.beginPath(); g.moveTo(cx + Math.cos(a) * (r - 9), cy + Math.sin(a) * (r - 9)); g.lineTo(cx + Math.cos(a) * (r - 13), cy + Math.sin(a) * (r - 13)); g.stroke(); }
    const av = ang(val);
    g.strokeStyle = C.accent; g.shadowColor = C.accent; g.shadowBlur = 10; g.lineWidth = 7;
    g.beginPath(); if (av >= mid) g.arc(cx, cy, r, mid, av); else g.arc(cx, cy, r, av, mid); g.stroke();
    g.shadowBlur = 0;
    // 指令标记
    const ac = ang(cmd);
    g.fillStyle = C.warn; g.beginPath(); g.arc(cx + Math.cos(ac) * (r + 0.5), cy + Math.sin(ac) * (r + 0.5), 3.2, 0, Math.PI * 2); g.fill();
    g.textAlign = 'center'; g.fillStyle = '#fff'; g.font = '700 15px ' + mono;
    g.fillText(val.toFixed(digits), cx, cy + 3);
    g.font = '10px ' + mono; g.fillStyle = C.dim; g.fillText(unit, cx, cy + 16);
    g.font = '600 11px ' + css('--sans'); g.fillStyle = '#b9c8dc'; g.fillText(label, cx, h - 2);
  }
  function drawChart() {
    const { g, w, h } = prepCanvas($('chart'));
    const C = getColors(), mono = css('--mono');
    g.strokeStyle = 'rgba(110,150,200,.12)'; g.lineWidth = 1;
    for (let i = 0; i <= 4; i++) { const y = Math.round((h - 1) * i / 4) + 0.5; g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }
    for (let i = 0; i <= 10; i++) { const x = Math.round((w - 1) * i / 10) + 0.5; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h); g.stroke(); }
    const now = performance.now(), span = 10000;
    const H2 = h / 2 - 4;
    const line = (key, color, norm, width) => {
      g.strokeStyle = color; g.lineWidth = width; g.beginPath();
      let started = false;
      st.hist.forEach((p) => {
        const x = w - ((now - p.t) / span) * w, y = h / 2 - clamp(p[key] / norm, -1, 1) * H2;
        if (!started) { g.moveTo(x, y); started = true; } else g.lineTo(x, y);
      });
      g.stroke();
    };
    line('wz', C.warn, cfg.maxW, 1.2);
    line('vxc', C.accent, cfg.maxV, 1.5);
    line('vx', C.ok, cfg.maxV, 2);
    g.font = '9px ' + mono; g.fillStyle = C.dim; g.textAlign = 'left';
    g.fillText('+' + (cfg.maxV / 1000).toFixed(1) + ' m/s', 4, 11); g.fillText('-' + (cfg.maxV / 1000).toFixed(1), 4, h - 4);
  }

  /* ===================== 渲染: 文本面板 ===================== */
  const hz = (win, now) => { while (win.length && now - win[0] > 1000) win.shift(); return win.length; };
  let lastPanel = 0, lastLog = 0;
  function renderPanels(now) {
    const C = getColors();
    // 指令区 (每帧)
    $('o-vx').textContent = Math.round(st.vx);
    $('o-vy').textContent = Math.round(st.vy);
    $('o-wz').textContent = Math.round(st.wz);
    $('o-yaw').textContent = wrap180(st.yawT).toFixed(1);
    $('o-pitch').textContent = st.pitchT.toFixed(1);
    $('o-flags').textContent = st.flags.toString(16).padStart(2, '0').toUpperCase();
    renderKeys();
    $('m-l').classList.toggle('down', input.mouse.l && input.locked);
    $('m-r').classList.toggle('down', input.mouse.r && input.locked);
    $('m-wheel').className = 'wheel' + (now - mouseViz.wheelT < 150 ? (mouseViz.wheel < 0 ? ' up' : ' dn') : '');
    $('m-dot').style.transform = `translate(${clamp(mouseViz.dx, -40, 40)}px, ${clamp(mouseViz.dy, -26, 26)}px)`;
    stick.draw(C.accent);

    const online = st.car && now - st.carT < 500;
    const car = st.car;
    drawGauge($('g-vx'), 'Vx', online ? car.vx / 1000 : 0, st.vx / 1000, cfg.maxV / 1000, 'm/s', 2);
    drawGauge($('g-vy'), 'Vy', online ? car.vy / 1000 : 0, st.vy / 1000, cfg.maxV / 1000, 'm/s', 2);
    drawGauge($('g-wz'), 'ωz', online ? car.wz / 1000 : 0, st.wz / 1000, Math.max(cfg.maxW, cfg.spin) / 1000, 'rad/s', 2);
    drawChart();

    if (now - lastPanel < 100) return;
    lastPanel = now;
    $('o-src').textContent = '输入源: ' + st.src + (input.pad ? '  ·  🎮 ' + input.pad.id.slice(0, 22) : '');
    $('v-seq').textContent = 'seq ' + enc.seq;

    // 链路
    const pill = $('pill-link');
    pill.classList.remove('on', 'warn', 'bad');
    if (!transport) { $('v-link').textContent = '未连接'; }
    else if (online) { pill.classList.add('on'); $('v-link').textContent = transport.name === 'sim' ? '模拟在线' : '在线'; }
    else { pill.classList.add('warn'); $('v-link').textContent = '车辆离线'; }
    const linkOk = st.link && now - st.linkT < 1000;
    $('v-rssi').textContent = linkOk ? st.link.rssi : '--';
    $('v-loss').textContent = linkOk ? (st.link.loss_permille / 10).toFixed(1) : '--';
    $('v-rtt').textContent = st.rtt != null && transport ? st.rtt.toFixed(0) : '--';
    $('v-txhz').textContent = hz(st.txWin, now);
    $('v-rxhz').textContent = hz(st.rxWin, now);
    if (online) {
      const v = car.battery_mv / 1000;
      const pct = clamp((v - 21) / (25.2 - 21), 0, 1);
      $('v-batt').textContent = v.toFixed(1);
      $('batt-fill').style.width = pct * 100 + '%';
      $('batt-fill').style.background = pct > 0.4 ? C.ok : pct > 0.2 ? C.warn : C.bad;
    } else { $('v-batt').textContent = '--'; $('batt-fill').style.width = '0'; }

    const tag = $('car-online');
    tag.className = 'tag' + (online ? ' on' : transport ? ' warn' : '');
    tag.textContent = online ? '在线' : transport ? '等待数据' : '离线';
    $('s-mode').textContent = online ? modeById(car.mode).name : '--';
    $('s-head').textContent = online ? (car.heading / 100).toFixed(1) + '°' : '--';
    $('s-gimbal').textContent = online ? `${(car.gimbal_yaw / 100).toFixed(0)}° / ${(car.gimbal_pitch / 100).toFixed(0)}°` : '--';
    $('s-temp').textContent = online ? car.temp + ' ℃' : '--';
    $('s-cpu').textContent = online ? car.cpu_load + ' %' : '--';
    $('s-odo').textContent = st.odo.toFixed(2) + ' m';

    const chips = [];
    if (online) {
      const e = car.err_code;
      chips.push(e & 1 ? ['bad', '电机离线'] : ['ok', '电机正常']);
      if (e & 2) chips.push(['warn', '欠压']);
      if (e & 4) chips.push(['bad', '过温']);
      if (e & 8) chips.push(['bad', '失控保护']);
      if (car.flags & L.FLAG.ESTOP) chips.push(['bad', '急停锁存']);
      chips.push(car.flags & L.FLAG.ENABLE ? ['ok', '已使能'] : ['warn', '未使能']);
      if (car.flags & L.FLAG.FRICTION) chips.push(['ok', '摩擦轮']);
    } else chips.push(['', '无数据']);
    $('err-chips').innerHTML = chips.map(([c, t]) => `<span class="chip ${c}">${t}</span>`).join('');

    // 横幅
    const ban = $('banner');
    let txt = '', cls = '';
    if (st.estop) txt = '紧急停止';
    else if (online && car.err_code & 8) { txt = '失控保护'; }
    else if (transport && !online) { txt = '车辆离线'; cls = 'warn'; }
    ban.textContent = txt;
    ban.className = 'banner' + (txt ? ' show ' + cls : '');

    $('c-tx').textContent = st.txCount;
    $('c-rx').textContent = st.rxCount;
    $('c-crc8').textContent = parser.stats.crc8Err;
    $('c-crc16').textContent = parser.stats.crc16Err;
    $('c-drop').textContent = parser.stats.dropped;

    if (now - lastLog > 200 && !logPaused) { lastLog = now; renderFrames(); }
  }

  function renderFrames() {
    const el = $('log-frames');
    if (el.classList.contains('hidden')) return;
    const rows = frameLog.slice(-80);
    const t0 = performance.now();
    el.innerHTML = rows.map((f) => {
      const nm = L.CMD_NAME[f.cmd] || ('0x' + f.cmd.toString(16).padStart(4, '0'));
      return `<div class="row"><span class="t">${(((f.t - t0) / 1000)).toFixed(2).padStart(6)}</span> <span class="${f.dir}">${f.dir === 'tx' ? '▲TX' : '▼RX'}</span> <span class="nm">${nm}</span> <span class="hx">${L.toHex(f.raw)}</span></div>`;
    }).join('');
    el.scrollTop = el.scrollHeight;
  }
  function renderEvents() {
    const el = $('log-events');
    el.innerHTML = eventLog.map((e) => `<div class="row"><span class="t">${e.ts}</span> <span class="${e.lvl}">${e.msg}</span></div>`).join('');
    el.scrollTop = el.scrollHeight;
  }

  /* ===================== 主循环 ===================== */
  let lastFrame = performance.now(), fps = 60, lastHist = 0;
  function frame(now) {
    const dt = clamp((now - lastFrame) / 1000, 0, 0.1);
    lastFrame = now;
    fps = fps * 0.95 + (dt > 0 ? 1 / dt : 60) * 0.05;
    if (now - lastHist > 50) {
      lastHist = now;
      const online = st.car && now - st.carT < 500;
      st.hist.push({ t: now, vxc: st.vx, vx: online ? st.car.vx : 0, wz: online ? st.car.wz : 0 });
      while (st.hist.length && now - st.hist[0].t > 10200) st.hist.shift();
    }
    drawField(dt);
    renderPanels(now);
    requestAnimationFrame(frame);
  }

  /* ===================== 启动 ===================== */
  function init() {
    buildModes();
    buildKeys();
    $('level-bar').innerHTML = '<i></i>'.repeat(10);
    setLevel(cfg.level);
    bindParams();
    bindToggles();
    setTeam(cfg.team);
    $('sel-transport').value = cfg.transport;
    $('sel-baud').value = String(cfg.baud);
    $('sel-transport').onchange = (e) => { cfg.transport = e.target.value; saveCfg(); };
    $('sel-baud').onchange = (e) => { cfg.baud = parseInt(e.target.value, 10); saveCfg(); };
    $('btn-connect').onclick = connect;
    $('btn-estop').onclick = () => setEstop(!st.estop, 0);
    $('btn-team').onclick = () => setTeam(cfg.team === 'blue' ? 'red' : 'blue');
    $('btn-full').onclick = () => input.fullscreen().catch((e) => toast('全屏失败: ' + e.message));
    $('btn-help').onclick = toggleHelp;
    $('btn-help-close').onclick = toggleHelp;
    $('help').onclick = (e) => { if (e.target.id === 'help') toggleHelp(); };
    $('btn-follow').onclick = () => { cfg.follow = !cfg.follow; saveCfg(); $('btn-follow').textContent = '视角: ' + (cfg.follow ? '跟随' : '固定'); };
    $('btn-follow').textContent = '视角: ' + (cfg.follow ? '跟随' : '固定');
    $('btn-reset').onclick = recenter;
    $('btn-pause').onclick = () => { logPaused = !logPaused; $('btn-pause').textContent = logPaused ? '继续' : '暂停'; };
    $('btn-clear').onclick = () => { frameLog.length = 0; eventLog.length = 0; renderFrames(); renderEvents(); };
    document.querySelectorAll('.tab').forEach((t) => {
      t.onclick = () => {
        document.querySelectorAll('.tab').forEach((x) => x.classList.toggle('on', x === t));
        $('log-frames').classList.toggle('hidden', t.dataset.tab !== 'frames');
        $('log-events').classList.toggle('hidden', t.dataset.tab !== 'events');
        renderFrames(); renderEvents();
      };
    });
    if (!SerialTransport.supported()) {
      const o = $('sel-transport').querySelector('option[value=serial]');
      o.textContent += ' (浏览器不支持)';
    }
    window.addEventListener('gamepadconnected', (e) => logEvent('手柄已连接: ' + e.gamepad.id, 'ev-ok'));
    window.addEventListener('gamepaddisconnected', () => logEvent('手柄已断开', 'ev-warn'));
    logEvent('RM-Link 上位机启动, 按 ` 查看键位');
    restartControl();
    requestAnimationFrame(frame);
  }

  // 调试/自动化测试入口
  window.RMApp = { st, cfg, input, parser, get transport() { return transport; }, connect, setMode, setEstop, toggleFriction, frameLog };
  init();
})();
