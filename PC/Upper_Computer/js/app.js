/*
 * RM-Link 上位机主程序: 控制解算 / 收发调度 / 渲染
 */
(function () {
  'use strict';
  const L = window.RMLink;
  const { SerialTransport, UdpTransport, SimTransport } = window.Transports;
  const Pad = window.RMPad;
  const $ = (id) => document.getElementById(id);
  const DEG = Math.PI / 180;
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const approach = (cur, tgt, step) => (cur < tgt ? Math.min(tgt, cur + step) : Math.max(tgt, cur - step));
  const wrap180 = (d) => { d = ((d + 180) % 360 + 360) % 360 - 180; return d; };
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  /* ===================== 配置 ===================== */
  // 最大速度对应档位 100%: 底盘板轮速上限 15 rad/s, 直走约 1.6 m/s 就封顶 (超了 4 个轮子等比例缩小, 方向不变)
  // host / port: UDP 传输用, 树莓派的主机名和 pi_bridge 的端口
  const DEFAULT_CFG = { maxV: 1600, acc: 3000, sens: 0.08, rate: 50, level: 60, team: 'blue', transport: 'sim', baud: 921600, host: 'ywt-desktop', port: 9000, kb: true, pad: true,
    // 操控方案: kbm = 键鼠 (手柄只做辅助, 和原来一样), pad = 手柄方案 (墨将 彩虹2 PRO 全功能映射, 见 js/gamepad.js)
    scheme: 'kbm', padYaw: 240, padPitch: 120, padDz: Pad.PROFILE.deadzone, padExpo: Pad.PROFILE.expo, padInvY: false, rumble: true };
  let cfg = Object.assign({}, DEFAULT_CFG);
  try {
    const saved = JSON.parse(localStorage.getItem('rmlink.cfg') || '{}');
    for (const k in saved) if (k in DEFAULT_CFG) cfg[k] = saved[k];
  } catch (e) { /* ignore */ }
  // index.html?scheme=pad 直接打开手柄版
  try { const q = new URLSearchParams(location.search).get('scheme'); if (q === 'pad' || q === 'kbm') cfg.scheme = q; } catch (e) { /* ignore */ }
  const saveCfg = () => { try { localStorage.setItem('rmlink.cfg', JSON.stringify(cfg)); } catch (e) { /* ignore */ } };

  // pitch 限位只在 C 板上 (云台工程的 gimbal_config.h), 这里不抄一份。下面两个是目标相对车实际角的最大超前量 (度)。
  // pitch: 推过限位以后目标不会越攒越多, 往回拉最多空走这么多
  const PITCH_LEAD_MAX = 10;
  // yaw: 防止猛甩鼠标累积过大滞后, 也避免超前超过 180° 后走最短路径反转
  const YAW_LEAD_MAX = 60;
  // 输入只能把目标 t 推到超前车实际角不超过 lead; 输入之前 (prev) 就更远的 (刚按了回中) 不往回拽
  const limitLead = (t, prev, actual, lead) => clamp(t, Math.min(prev, actual - lead), Math.max(prev, actual + lead));

  // 相机画面: UDP 传输连上后从同一台树莓派取 (gige_live.py 的 /video)
  const VIDEO_PORT = 8080;
  const VIDEO_STALL_MS = 500; // 这么久没有新画面: 压暗, 标出停了多久
  const VIDEO_LOST_MS = 3000; // 再久就换回场地图
  const video = new window.VideoStream();

  const MODES = [
    { id: L.MODE.RELAX, name: '无力', en: 'RELAX', ico: '⏻', key: 'V', num: '1', cls: 'relax' },
    { id: L.MODE.FOLLOW, name: '跟随', en: 'FOLLOW', ico: '⇧', key: 'Z', num: '2' },
    { id: L.MODE.SPIN, name: '小陀螺', en: 'SPIN', ico: '⟳', key: 'F', num: '3' },
    { id: L.MODE.INDEPENDENT, name: '不跟随', en: 'NO FOLLOW', ico: '✥', key: 'X', num: '4' },
  ];
  const modeById = (id) => MODES.find((m) => m.id === id) || MODES[0];

  /* ===================== 状态 ===================== */
  const st = {
    mode: L.MODE.RELAX, lastActiveMode: L.MODE.FOLLOW,
    estop: false, estopRepeat: 0, friction: false,
    estopSync: false,       // 这次连接里按过急停 / 解除: 车回的急停位和这边对不上就补发急停帧
    estopSeqs: new Set(),   // 当前急停状态下发出去的急停帧的 seq, 用来认应答
    estopAcked: false,
    vx: 0, vy: 0, yawT: 0, pitchT: 0,
    fire: false, flags: 0, src: '键鼠',
    mismatchT: 0,           // 选的模式和车回的对不上是从什么时候开始的
    // 反馈
    car: null, carT: 0, link: null, linkT: 0, rtt: null,
    headDisp: 0, gyawDisp: 0,
    // 统计
    txCount: 0, rxCount: 0, txWin: [], rxWin: [],
    hist: [],
  };
  const carOnline = (now) => !!st.car && now - st.carT < 500;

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

  // 发一帧, 返回它的 seq (没连接返回 null)
  function tx(cmd, obj) {
    if (!transport || !transport.isOpen) return null;
    const seq = enc.seq;
    const raw = enc.encode(cmd, obj);
    transport.write(raw);
    st.txCount++;
    st.txWin.push(performance.now());
    logFrame('tx', { cmd, seq, raw });
    return seq;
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
        const first = !carOnline(now);
        st.car = p; st.carT = now;
        // 曲线: yaw 实际角展开到目标附近, 过 ±180° 不跳
        st.hist.push({ t: now, yT: st.yawT, y: st.yawT + wrap180(p.gimbal_yaw / 100 - st.yawT), pT: st.pitchT, p: p.gimbal_pitch / 100 });
        while (st.hist.length && now - st.hist[0].t > 10200) st.hist.shift();
        if (first) {
          st.headDisp = p.heading / 100; st.gyawDisp = p.gimbal_yaw / 100;
          logEvent('车辆上线', 'ev-ok');
          // 车上急停还锁着 (上次留下的): 这边也进急停, 按一次 Space 就能解
          if ((p.flags & L.FLAG.ESTOP) && !st.estop) { setEstop(true); logEvent('车上急停还锁着, 按 Space 解除', 'ev-warn'); }
        }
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
        // C 板只应答急停帧; 每个状态只记第一次应答
        if (p.cmd_id === L.CMD.ESTOP && st.estopSeqs.has(p.seq) && !st.estopAcked) {
          st.estopAcked = true;
          logEvent(`车已应答${st.estop ? '急停' : '解除急停'}`, 'ev-ok');
        }
        break;
      default: break;
    }
  }

  // 连接中 / 已连接时不让改传输方式和连接参数
  function lockConn(on) {
    for (const id of ['sel-transport', 'sel-baud', 'inp-host', 'inp-port']) $(id).disabled = on;
  }
  // 串口要选波特率, UDP 要填主机名和端口。经树莓派没有 LINK_STATUS, RSSI、丢包两格收起来 (顶栏放不下)
  function showConnFields() {
    const udp = $('sel-transport').value === 'udp';
    $('sel-baud').hidden = udp;
    $('inp-host').hidden = $('inp-port').hidden = !udp;
    $('v-rssi').parentElement.hidden = $('v-loss').parentElement.hidden = udp;
  }

  // 经 Wi-Fi 连树莓派时, 主进程让无线网卡进流媒体模式, 免得它扫别的信道时链路一停一停。s 的取值见 electron/wlan.js 的 hold
  function showWlan(s) {
    $('pill-wlan').hidden = !s;
    if (!s) return;
    const on = s === 'on';
    $('pill-wlan').className = 'pill ' + (on ? 'on' : 'warn');
    $('v-wlan').textContent = on ? '低延迟' : '普通';
    logEvent(on ? 'Wi-Fi 低延迟已开' : 'Wi-Fi 低延迟没开 (Wi-Fi 断了, 或者网卡不支持), 隔几分钟可能会卡几秒', on ? 'ev-ok' : 'ev-warn');
  }

  async function connect() {
    if (transport && transport.isOpen) return disconnect();
    const kind = $('sel-transport').value;
    const t = kind === 'serial' ? new SerialTransport(parseInt($('sel-baud').value, 10))
      : kind === 'udp' ? new UdpTransport(cfg.host, cfg.port) : new SimTransport();
    t.onData((u8) => parser.push(u8));
    t.onClose((why) => { logEvent(why, 'ev-bad'); afterDisconnect(); });
    // 解析主机名可能要几秒: 连上之前按钮也锁住, 免得再点出第二个连接
    lockConn(true);
    $('btn-connect').disabled = true;
    if (kind === 'udp') { $('btn-connect').textContent = '解析中…'; logEvent(`解析主机名 ${cfg.host}`); }
    try {
      const desc = await t.connect();
      transport = t;
      $('btn-connect').textContent = '断开';
      $('btn-connect').classList.add('danger');
      st.estopSync = false;
      logEvent(`已连接: ${desc}`, 'ev-ok');
      window.addEventListener('beforeunload', beforeUnload);
      if (kind === 'udp') video.start(`http://${t.ip}:${VIDEO_PORT}/video`);
    } catch (e) {
      lockConn(false);
      $('btn-connect').textContent = '连接';
      if (e && e.name === 'NotFoundError') logEvent('未选择串口', 'ev-warn');
      else { logEvent('连接失败: ' + (e.message || e), 'ev-bad'); toast('连接失败: ' + (e.message || e)); }
    }
    $('btn-connect').disabled = false;
  }
  async function disconnect() {
    if (!transport) return;
    // 断开前发送停车
    st.vx = st.vy = 0;
    tx(L.CMD.CHASSIS_CMD, { mode: L.MODE.RELAX, flags: 0, yaw: wrap180(st.yawT) * 100, pitch: st.pitchT * 100 });
    await new Promise((r) => setTimeout(r, 30));
    await transport.disconnect();
    logEvent('已断开');
    afterDisconnect();
  }
  function afterDisconnect() {
    transport = null;
    video.stop();
    st.car = null; st.link = null; st.rtt = null;
    $('btn-connect').textContent = '连接';
    $('btn-connect').classList.remove('danger');
    lockConn(false);
    window.removeEventListener('beforeunload', beforeUnload);
  }
  function beforeUnload(e) { e.preventDefault(); e.returnValue = ''; }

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
    const order = [L.MODE.FOLLOW, L.MODE.SPIN, L.MODE.INDEPENDENT];
    const i = order.indexOf(st.mode);
    setMode(order[(i + 1) % order.length]);
  }
  // 车上的急停是锁存的, 只有急停帧 active=0 能解。状态一变先连发 3 帧, 之后车回的急停位还对不上就每周期补发 (见 controlTick)。
  // 进急停时模式切回无力: 解除以后车不会自己动, 要重新选模式
  function setEstop(on) {
    if (st.estop === on) return;
    st.estop = on;
    st.estopRepeat = 3;
    st.estopSync = true;
    st.estopSeqs.clear();
    st.estopAcked = false;
    if (on) setMode(L.MODE.RELAX, true);
    $('btn-estop').classList.toggle('active', on);
    logEvent(on ? '⚠ 急停触发' : '急停解除 (现在是无力, 选模式才动)', on ? 'ev-bad' : 'ev-ok');
  }
  function toggleFriction() {
    st.friction = !st.friction;
    $('tgl-fric').classList.toggle('on', st.friction);
    logEvent(`摩擦轮 ${st.friction ? '开启' : '关闭'}`);
  }
  // 云台转到底盘正前方、pitch 回 0 (编码器中值)。车没在控制时目标跟着实际角走, 这一下不起作用
  function recenter() {
    if (!st.car) return;
    st.yawT += wrap180(st.car.heading / 100 - st.yawT);
    st.pitchT = 0;
    logEvent('云台回中');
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
      case 'V': setMode(L.MODE.RELAX); break;
      case 'B': recenter(); break;
      case 'SPACE': setEstop(!st.estop); break;
      case '`': toggleHelp(); break;
      default:
        if (/^[1-4]$/.test(k)) setMode(MODES[parseInt(k, 10) - 1].id);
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
    if (edge('back')) setEstop(!st.estop);
    if (edge('start') && st.mode === L.MODE.RELAX) setMode(st.lastActiveMode);
    padPrev = Object.assign({}, p);
  }

  /* ---------- 手柄方案 (墨将 彩虹2 PRO, XInput) ----------
   * RB (背键 M2) 开火, LB (背键 M1) 瞄准微调 (云台速率减半; C 板没有自瞄), L3 / R3 (背键 M3 / M4) 加速 / 减速,
   * A 摩擦轮, Y 小陀螺, X 无力, B 云台回中, 十字 ↑↓ 档位、← 跟随、→ 不跟随,
   * View 急停 (急停中长按解除), Menu 使能 (无力 → 上次的模式; 长按切无力),
   * LT / RT 左转 / 右转: 转云台 yaw (模拟量, 扳得越深越快); 跟随模式下底盘跟着云台, 整车就转过去。
   * C 板不收 wz (robot_cmd.c 第 5 步), 所以不走底盘旋转, wz 照旧发 0。 */
  const padCtl = new Pad.PadController({ deadzone: cfg.padDz, expo: cfg.padExpo });
  const padCtx = {}; // 按下那一刻的状态, 给长按用 (防止"按下触发 → 继续按住又被长按撤销")
  const buzz = (ms, strong, weak) => { if (cfg.rumble) padCtl.rumble(ms, strong, weak); };

  function padPress(b) {
    switch (b) {
      case 'a': toggleFriction(); buzz(st.friction ? 160 : 60, 0.35, 0.6); break;
      case 'b': recenter(); buzz(60, 0.2); break;
      case 'x': setMode(L.MODE.RELAX); buzz(200, 0.5); break;
      case 'y': toggleSpin(); buzz(90, 0.4); break;
      case 'up': setLevel(cfg.level + 10); break;
      case 'down': setLevel(cfg.level - 10); break;
      case 'left': setMode(L.MODE.FOLLOW); buzz(60, 0.25); break;
      case 'right': setMode(L.MODE.INDEPENDENT); buzz(60, 0.25); break;
      case 'back':
        padCtx.backWasEstop = st.estop;
        if (!st.estop) { setEstop(true); buzz(450, 1, 1); } else toast('急停中: 长按 View 约 1 秒解除');
        break;
      case 'start':
        padCtx.startWasActive = st.mode !== L.MODE.RELAX;
        if (st.estop) toast('急停中: 先长按 View 解除');
        else if (st.mode === L.MODE.RELAX) { setMode(st.lastActiveMode); buzz(120, 0.5); }
        break;
      default: break;
    }
  }
  function padHold(b) {
    if (b === 'back' && padCtx.backWasEstop && st.estop) { setEstop(false); buzz(150, 0.4); toast('急停已解除, 按 Menu 使能'); }
    if (b === 'start' && padCtx.startWasActive && st.mode !== L.MODE.RELAX) { setMode(L.MODE.RELAX); buzz(250, 0.6); }
  }
  function onPadEvent(e) {
    switch (e.type) {
      case 'connect': logEvent('手柄已接入: ' + e.id, 'ev-ok'); buzz(120, 0.3); break;
      case 'disconnect':
        logEvent('手柄断开', 'ev-bad');
        if (st.mode !== L.MODE.RELAX) { setMode(L.MODE.RELAX, true); logEvent('手柄断开 → 自动切到无力', 'ev-bad'); }
        toast('手柄断开, 已切到无力模式');
        break;
      case 'unsupported':
        logEvent(`手柄 "${e.id}" 不是标准映射 (mapping="${e.mapping}"), 未启用。彩虹2 PRO 请切到 XInput 模式`, 'ev-warn');
        toast('手柄不是 XInput 标准映射, 请把彩虹2 PRO 切到 XInput 模式');
        break;
      case 'press': padPress(e.btn); break;
      case 'hold': padHold(e.btn); break;
      default: break;
    }
  }
  function padSchemeTick(now) {
    // 页面不可见时浏览器不再刷新手柄数据, 旧快照不能当作输入 (否则车会按最后的摇杆值一直走)
    if (document.hidden) return null;
    const gp = Pad.pickPad(navigator.getGamepads ? navigator.getGamepads() : []);
    const r = padCtl.update(gp, now);
    r.events.forEach(onPadEvent);
    return r.state;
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
    const padScheme = cfg.scheme === 'pad';
    const pp = padScheme ? padSchemeTick(now) : null;                   // 手柄方案
    const pad = !padScheme && cfg.pad ? input.pollGamepad(0.12) : null; // 键鼠方案下的辅助手柄 (原来的)
    padEdges(pad);

    // ---- 平移输入 ----
    let fx = (keys.has('W') ? 1 : 0) - (keys.has('S') ? 1 : 0);
    let fy = (keys.has('A') ? 1 : 0) - (keys.has('D') ? 1 : 0);
    const m = Math.hypot(fx, fy); if (m > 1) { fx /= m; fy /= m; }
    let src = '键鼠';
    if (joyState.active) { fx = -joyState.y; fy = -joyState.x; src = '虚拟摇杆'; }
    else if (pad && (Math.abs(pad.lx) + Math.abs(pad.ly) > 0)) { fx = -pad.ly; fy = -pad.lx; src = '手柄'; }
    else if (pp && (pp.lx || pp.ly)) { fx = -pp.ly; fy = -pp.lx; src = '手柄'; }

    const boost = (keys.has('SHIFT') || (pp && pp.btn.l3) ? 1.5 : 1) * (keys.has('CTRL') || (pp && pp.btn.r3) ? 0.3 : 1);
    const scale = (cfg.level / 100) * boost;
    const tvx = clamp(fx * cfg.maxV * scale, -cfg.maxV, cfg.maxV);
    const tvy = clamp(fy * cfg.maxV * scale, -cfg.maxV, cfg.maxV);

    // want: 这边要车动 (控制帧带 ENABLE)。control: 车也回了“已使能”。
    // 车上 IMU 没好 (升温、标定)、云台锁着、急停锁着时车是无力的: 这时速度给 0, 云台目标跟着车回的实际角走,
    // 车一进闭环就从当前位置开始, 不会转去这段时间攒下来的目标
    const online = carOnline(now);
    const want = st.mode !== L.MODE.RELAX && !st.estop;
    const control = want && online && (st.car.flags & L.FLAG.ENABLE) !== 0;
    if (control) {
      // RM 风格斜坡: 加速按 acc, 反向/松手按 2*acc 制动 (底盘板自己还限 3 m/s²)
      const rampV = (cur, tgt) => approach(cur, tgt, cfg.acc * dt * ((Math.sign(tgt) !== Math.sign(cur) || Math.abs(tgt) < Math.abs(cur)) ? 2 : 1));
      st.vx = rampV(st.vx, tvx);
      st.vy = rampV(st.vy, tvy);
    } else {
      st.vx = st.vy = 0;
    }

    // ---- 云台 ----
    // yaw 是对地角 (IMU), pitch 是编码器角, 和车回的 gimbal_yaw / gimbal_pitch 一样
    if (control) {
      const carYaw = st.yawT + wrap180(st.car.gimbal_yaw / 100 - st.yawT); // 展开到目标附近, 能直接相减
      const yawPrev = st.yawT, pitchPrev = st.pitchT;
      st.yawT -= mouse.dx * cfg.sens;
      st.pitchT -= mouse.dy * cfg.sens * 0.7;
      if (pad) { st.yawT -= pad.rx * 240 * dt; st.pitchT -= pad.ry * 120 * dt; if (Math.abs(pad.rx) + Math.abs(pad.ry) > 0 && src === '键鼠') src = '手柄'; }
      if (pp) {
        const fine = pp.btn.lb ? 0.5 : 1; // 按住 LB (M1) 瞄准: 云台速率减半, 便于微调
        const on = Pad.PROFILE.triggerOn, trig = (v) => (v > on ? (v - on) / (1 - on) : 0);
        const turn = trig(pp.rt) - trig(pp.lt); // LT 左转 / RT 右转, 和右摇杆左右同向叠加
        st.yawT -= clamp(pp.rx + turn, -1, 1) * cfg.padYaw * fine * dt;
        st.pitchT -= (cfg.padInvY ? -1 : 1) * pp.ry * cfg.padPitch * fine * dt;
        if ((pp.rx || pp.ry || turn) && src === '键鼠') src = '手柄';
      }
      st.yawT = limitLead(st.yawT, yawPrev, carYaw, YAW_LEAD_MAX);
      st.pitchT = limitLead(st.pitchT, pitchPrev, st.car.gimbal_pitch / 100, PITCH_LEAD_MAX);
    } else if (online) {
      st.yawT += wrap180(st.car.gimbal_yaw / 100 - st.yawT);
      st.pitchT = st.car.gimbal_pitch / 100;
    }
    if (st.yawT > 1e5 || st.yawT < -1e5) st.yawT = wrap180(st.yawT);

    // ---- 发射 ----
    // C 板: 摩擦轮位开着就转 (转速在 robot_cmd_config.h), 再加开火位就拨弹, 按住一直拨; shoot 字段不看
    const fireBtn = (input.mouse.l && input.locked) || (pad && pad.rt > 0.5) || (pp && pp.btn.rb); // 手柄方案: RB (M2) 按住开火
    st.fire = false;
    if (fireBtn && control) {
      if (st.friction) st.fire = true;
      else if (now - fireHint > 2000) { fireHint = now; toast(padScheme ? '请先开启摩擦轮 (A)' : '请先开启摩擦轮 (R)'); }
    }
    st.flags = (want ? L.FLAG.ENABLE : 0) | (st.friction ? L.FLAG.FRICTION : 0) | (st.fire ? L.FLAG.FIRE : 0) | (st.estop ? L.FLAG.ESTOP : 0);
    st.src = src;

    // ---- 发送 ----
    if (transport && transport.isOpen) {
      const carEstop = online && (st.car.flags & L.FLAG.ESTOP) !== 0;
      if (st.estopRepeat > 0 || (st.estopSync && online && carEstop !== st.estop)) {
        if (st.estopRepeat > 0) st.estopRepeat--;
        const seq = tx(L.CMD.ESTOP, { active: st.estop ? 1 : 0, reason: 0 });
        if (seq !== null) st.estopSeqs.add(seq);
      }
      tx(L.CMD.CHASSIS_CMD, {
        mode: st.mode, flags: st.flags, vx: st.vx, vy: st.vy, wz: 0,
        yaw: wrap180(st.yawT) * 100, pitch: st.pitchT * 100, speed_level: cfg.level, shoot: st.fire ? 2 : 0,
      });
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
    ['W', '前进', 5, 2, 1], ['R', '摩擦轮', 9, 2, 1],
    ['1', '无力', 13, 2, 1], ['2', '跟随', 15, 2, 1], ['3', '陀螺', 17, 2, 1], ['4', '不跟随', 19, 2, 1],
    ['A', '左移', 4, 2, 2], ['S', '后退', 6, 2, 2], ['D', '右移', 8, 2, 2], ['F', '小陀螺', 10, 2, 2], ['G', '切模式', 12, 2, 2],
    ['SHIFT', '加速', 1, 4, 3], ['Z', '跟随', 5, 2, 3], ['X', '不跟随', 7, 2, 3], ['V', '无力', 11, 2, 3], ['B', '回中', 13, 2, 3],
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
      ['maxv', 'maxV', (v) => v + ' mm/s'], ['acc', 'acc', (v) => (v / 1000).toFixed(2) + ' m/s²'],
      ['sens', 'sens', (v) => (+v).toFixed(2) + ' °/px'], ['rate', 'rate', (v) => v + ' Hz'],
      ['pyaw', 'padYaw', (v) => v + ' °/s'], ['ppitch', 'padPitch', (v) => v + ' °/s'],
      ['pdz', 'padDz', (v) => (v * 100).toFixed(0) + ' %'], ['pexpo', 'padExpo', (v) => (+v).toFixed(2)],
    ];
    P.forEach(([id, key, fmt]) => {
      const inp = $('p-' + id);
      inp.value = cfg[key];
      const upd = () => {
        const v = parseFloat(inp.value);   // 存过的值超出滑条范围时, 浏览器已经把它限到范围里
        cfg[key] = v;
        $('pv-' + id).textContent = fmt(v);
        inp.style.setProperty('--p', ((v - inp.min) / (inp.max - inp.min)) * 100 + '%');
      };
      inp.addEventListener('input', () => {
        upd(); saveCfg();
        if (key === 'rate') restartControl();
        if (key === 'padDz' || key === 'padExpo') padCtl.setOptions({ deadzone: cfg.padDz, expo: cfg.padExpo });
      });
      upd();
    });
  }

  function bindToggles() {
    const T = [['tgl-kb', 'kb'], ['tgl-pad', 'pad'], ['tgl-padinv', 'padInvY'], ['tgl-rumble', 'rumble']];
    T.forEach(([id, key]) => {
      const el = $(id);
      el.classList.toggle('on', !!cfg[key]);
      el.onclick = () => { cfg[key] = !cfg[key]; el.classList.toggle('on', cfg[key]); saveCfg(); };
    });
    $('tgl-fric').onclick = toggleFriction;
  }

  function setScheme(s) {
    cfg.scheme = s === 'pad' ? 'pad' : 'kbm';
    saveCfg();
    document.documentElement.dataset.scheme = cfg.scheme;
    $('sel-scheme').value = cfg.scheme;
    if (cfg.scheme === 'pad') input.exitLock();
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

  /* ===================== 渲染: 画面 / 场地 ===================== */
  const field = $('field');
  const fg = field.getContext('2d');
  let colors = null;
  const getColors = () => colors || (colors = { accent: css('--accent'), rgb: css('--accent-rgb'), ok: css('--ok'), warn: css('--warn'), bad: css('--bad'), dim: css('--dim') });
  const ladderHeight = (H) => Math.min(220, H * 0.45); // 右侧 pitch 刻度尺

  // 有相机画面时铺画面、场地图缩到右下角; 没有时整块是场地图
  function drawField(dtS) {
    const dpr = window.devicePixelRatio || 1;
    const W = field.clientWidth, H = field.clientHeight;
    if (field.width !== Math.round(W * dpr) || field.height !== Math.round(H * dpr)) { field.width = Math.round(W * dpr); field.height = Math.round(H * dpr); }
    const g = fg;
    const C = getColors();
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);

    // C 板只回底盘航向和云台角, 不知道底盘速度: 车画在中间不动, 只转航向和云台; 20 Hz 的角度在这里插值显示
    const now = performance.now();
    const online = carOnline(now);
    const car = st.car;
    if (online) {
      st.headDisp += wrap180(car.heading / 100 - st.headDisp) * Math.min(1, dtS * 18);
      st.gyawDisp += wrap180(car.gimbal_yaw / 100 - st.gyawDisp) * Math.min(1, dtS * 18);
    }
    const heading = st.headDisp * DEG;
    const gyaw = st.gyawDisp * DEG;

    if (video.age() < VIDEO_LOST_MS) drawVideo(g, W, H, C, online);
    else drawScene(g, 0, 0, W, H, Math.max(40, Math.min(W, H) / 7.5), C, online);
    drawHud(g, W, H, C, online, gyaw, heading);
  }

  // 画面等比铺满 (多出来的边留黑)
  function drawVideo(g, W, H, C, online) {
    const f = video.frame;
    const k = Math.min(W / f.width, H / f.height), w = f.width * k, h = f.height * k;
    g.fillStyle = '#04070b'; g.fillRect(0, 0, W, H);
    g.drawImage(f, (W - w) / 2, (H - h) / 2, w, h);
    const age = video.age();
    if (age > VIDEO_STALL_MS) {
      g.fillStyle = 'rgba(6,10,16,.55)'; g.fillRect(0, 0, W, H);
      g.font = '700 18px ' + css('--sans'); g.textAlign = 'center'; g.fillStyle = C.warn;
      g.fillText(`画面停了 ${(age / 1000).toFixed(1)} s`, W / 2, H / 2 - 40);
    }

    // 右下角的场地小图, 高度让开 pitch 刻度尺
    const mh = Math.min(150, H / 2 - ladderHeight(H) / 2 - 34), mw = mh * 4 / 3;
    if (mh < 60) return;
    const mx = W - 12 - mw, my = H - 12 - mh;
    g.save();
    roundRect(g, mx, my, mw, mh, 8); g.clip();
    g.fillStyle = 'rgba(8,13,22,.92)'; g.fillRect(mx, my, mw, mh);
    drawScene(g, mx, my, mw, mh, mh / 1.6, C, online);
    g.restore();
    g.strokeStyle = `rgba(${C.rgb},.5)`; g.lineWidth = 1; roundRect(g, mx, my, mw, mh, 8); g.stroke();
    g.font = '11px ' + css('--sans'); g.textAlign = 'left'; g.fillStyle = 'rgba(200,220,245,.55)';
    g.fillText('场地', mx + 8, my + 16);
  }

  // 俯视场地图, 画在 (left, top) 起宽 W 高 H 的区域里, 车在正中, S 是每米像素数。
  // 世界系: X 右, Y 上, 角度从"上"逆时针为正 (和车回的 heading、gimbal_yaw 一样)
  function drawScene(g, left, top, W, H, S, C, online) {
    const now = performance.now();
    const car = st.car;
    const heading = st.headDisp * DEG;
    const gyaw = st.gyawDisp * DEG;
    const px = left + W / 2, py = top + H / 2;
    const sx = (x) => px + x * S;
    const sy = (y) => py - y * S;

    // ---- 网格 (0.5 m 一格, 北朝上) ----
    const x0 = -W / 2 / S, x1 = W / 2 / S, y0 = -H / 2 / S, y1 = H / 2 / S;
    g.lineWidth = 1;
    for (let gx = Math.floor(x0 * 2) / 2; gx <= x1; gx += 0.5) {
      const major = Math.abs(gx - Math.round(gx)) < 1e-6;
      g.strokeStyle = major ? 'rgba(110,150,200,.13)' : 'rgba(110,150,200,.05)';
      g.beginPath(); g.moveTo(Math.round(sx(gx)) + 0.5, top); g.lineTo(Math.round(sx(gx)) + 0.5, top + H); g.stroke();
    }
    for (let gy2 = Math.floor(y0 * 2) / 2; gy2 <= y1; gy2 += 0.5) {
      const major = Math.abs(gy2 - Math.round(gy2)) < 1e-6;
      g.strokeStyle = major ? 'rgba(110,150,200,.13)' : 'rgba(110,150,200,.05)';
      g.beginPath(); g.moveTo(left, Math.round(sy(gy2)) + 0.5); g.lineTo(left + W, Math.round(sy(gy2)) + 0.5); g.stroke();
    }

    // ---- 车 ----
    // 视野锥 (云台朝向)
    g.save(); g.translate(px, py); g.rotate(-gyaw);
    const fovR = 3.2 * S, fov = 22 * DEG;
    const grd = g.createRadialGradient(0, 0, 10, 0, 0, fovR);
    grd.addColorStop(0, `rgba(${C.rgb},0.18)`); grd.addColorStop(1, `rgba(${C.rgb},0)`);
    g.fillStyle = grd;
    g.beginPath(); g.moveTo(0, 0); g.arc(0, 0, fovR, -Math.PI / 2 - fov, -Math.PI / 2 + fov); g.closePath(); g.fill();
    g.restore();

    // 底盘
    g.save(); g.translate(px, py); g.rotate(-heading);
    const cw = 0.46 * S, ch = 0.52 * S;
    // 车回的是使能的小陀螺: 画转动的弧 (底盘板上小陀螺逆时针转)
    if (online && car.mode === L.MODE.SPIN && (car.flags & L.FLAG.ENABLE)) {
      g.strokeStyle = `rgba(${C.rgb},.5)`; g.lineWidth = 2;
      for (let i = 0; i < 3; i++) { const a0 = i * (Math.PI * 2 / 3) - now / 120; g.beginPath(); g.arc(0, 0, 0.42 * S, a0, a0 + 1.1); g.stroke(); }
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
      for (let k = -3; k < 5; k++) { const yy = wy2 - wH / 2 + k * 5; g.beginPath(); g.moveTo(wx2 - wW / 2, yy); g.lineTo(wx2 + wW / 2, yy + dir * 4); g.stroke(); }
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
    g.restore();

    if (!online) {
      g.fillStyle = 'rgba(6,10,16,.35)'; g.fillRect(left, top, W, H);
    }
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

    // ---- 右侧 pitch 梯 (编码器角): 空心三角是目标 ----
    const pitch = online ? st.car.gimbal_pitch / 100 : 0;
    const lx = W - 46, lcy = H / 2, lh = ladderHeight(H);
    const ly = (d) => lcy - (d - pitch) * (lh / 60);
    g.fillStyle = 'rgba(6,10,16,.55)'; roundRect(g, lx - 20, lcy - lh / 2, 52, lh, 6); g.fill();
    g.save(); g.beginPath(); g.rect(lx - 20, lcy - lh / 2, 52, lh); g.clip();
    g.font = '10px ' + mono; g.textAlign = 'left';
    for (let d = -40; d <= 40; d += 5) {
      const y = ly(d);
      g.strokeStyle = d === 0 ? C.accent : 'rgba(200,220,245,.45)';
      g.beginPath(); g.moveTo(lx - 12, y); g.lineTo(lx - (d % 10 ? 6 : 0), y); g.stroke();
      if (d % 10 === 0) { g.fillStyle = 'rgba(200,220,245,.7)'; g.fillText((d > 0 ? '+' : '') + d, lx + 3, y + 3); }
    }
    if (online) {
      const yt = ly(st.pitchT);
      g.strokeStyle = C.accent; g.lineWidth = 1.5;
      g.beginPath(); g.moveTo(lx + 16, yt); g.lineTo(lx + 26, yt - 5); g.lineTo(lx + 26, yt + 5); g.closePath(); g.stroke();
    }
    g.lineWidth = 1;
    g.restore();
    g.fillStyle = C.accent; g.beginPath(); g.moveTo(lx - 22, lcy); g.lineTo(lx - 30, lcy - 5); g.lineTo(lx - 30, lcy + 5); g.closePath(); g.fill();
    g.font = '600 11px ' + mono; g.textAlign = 'center'; g.fillStyle = '#fff'; g.fillText('P ' + pitch.toFixed(1) + '°', lx + 6, lcy + lh / 2 + 16);

    // ---- 准星 (鼠标锁定 / 手柄方案已接手柄) ----
    if (input.locked || (cfg.scheme === 'pad' && padCtl.state)) {
      const sp = 8 + Math.min(22, (Math.abs(st.vx) + Math.abs(st.vy)) / 220);
      g.strokeStyle = '#ffffff'; g.lineWidth = 2; g.shadowColor = `rgba(${C.rgb},1)`; g.shadowBlur = 6;
      const cx = W / 2, cy = H / 2;
      [[1, 0], [-1, 0], [0, 1], [0, -1]].forEach(([dx, dy]) => { g.beginPath(); g.moveTo(cx + dx * sp, cy + dy * sp); g.lineTo(cx + dx * (sp + 10), cy + dy * (sp + 10)); g.stroke(); });
      g.beginPath(); g.arc(cx, cy, 1.8, 0, Math.PI * 2); g.fillStyle = g.strokeStyle; g.fill();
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
    if (st.friction) fl.push('FRIC'); if (st.fire) fl.push('FIRE');
    g.fillText(`LV ${cfg.level}%  ${fl.join(' ') || '—'}`, 28, H - 26);

    // ---- 左上 (垫一层底, 亮的画面上也看得清) ----
    const lines = [`${fps.toFixed(0)} FPS  ·  ${cfg.rate} Hz TX`];
    if (transport && transport.name === 'udp') lines.push(video.age() < VIDEO_STALL_MS ? `图传 ${video.fps} 帧` : '无图传');
    g.textAlign = 'left'; g.font = '11px ' + mono;
    g.fillStyle = 'rgba(6,10,16,.55)';
    roundRect(g, 8, 10, Math.max(...lines.map((t) => g.measureText(t).width)) + 12, 6 + lines.length * 15, 5); g.fill();
    g.fillStyle = 'rgba(200,220,245,.75)';
    lines.forEach((t, i) => g.fillText(t, 14, 24 + i * 15));
  }

  /* ===================== 渲染: 手柄示意 (彩虹2 PRO, Xbox 布局: 左摇杆在上, 右摇杆在下) ===================== */
  // 右侧映射表: [按键 (可多个), 键名, 功能]; 按下时整行高亮
  const PAD_MAP = [
    [['lx'], 'LS', '平移'], [['rx'], 'RS', '云台'],
    [['rb'], 'RB / M2', '开火 (按住一直拨)'], [['lb'], 'LB / M1', '瞄准 · 云台减速'],
    [['lt', 'rt'], 'LT / RT', '左转 / 右转'], [['l3', 'r3'], 'L3 / R3', '加速 / 减速'],
    [['a'], 'A', '摩擦轮'], [['y'], 'Y', '小陀螺'],
    [['x'], 'X', '无力'], [['b'], 'B', '云台回中'],
    [['up', 'down'], '↑ / ↓', '速度档位'], [['left', 'right'], '← / →', '跟随 / 不跟随'],
    [['back'], 'View', '急停 (长按解除)'], [['start'], 'Menu', '使能 (长按无力)'],
  ];
  function buildPadMap() {
    $('pad-map').innerHTML = PAD_MAP.map(([, k, t], i) => `<div data-i="${i}"><kbd>${k}</kbd><span>${t}</span></div>`).join('');
  }
  let padMapEls = null;
  function drawPadViz() {
    const p = padCtl.state;
    const B = p ? p.btn : {};
    if (!padMapEls) padMapEls = Array.from($('pad-map').children);
    PAD_MAP.forEach(([bs], i) => {
      const d = !!p && bs.some((n) => (n === 'lx' ? (p.lx || p.ly) : n === 'rx' ? (p.rx || p.ry) : B[n]));
      padMapEls[i].classList.toggle('down', d);
    });
    padMapEls[12].classList.toggle('latched', st.estop);
    padMapEls[6].classList.toggle('latched', st.friction);
    padMapEls[7].classList.toggle('latched', st.mode === L.MODE.SPIN);

    const c = $('padviz');
    if (!c || c.clientWidth < 40 || c.clientHeight < 40) return;
    const { g, w, h } = prepCanvas(c);
    const C = getColors(), mono = css('--mono');
    // 虚拟坐标 300 x 190, 等比缩放居中
    const k = Math.min(w / 300, h / 190);
    g.save(); g.translate((w - 300 * k) / 2, (h - 190 * k) / 2); g.scale(k, k);
    const txt = (t, x, y, col, size) => { g.font = `700 ${size || 9}px ${mono}`; g.fillStyle = col; g.textAlign = 'center'; g.fillText(t, x, y); };
    const btn = (x, y, r, down, t) => {
      g.beginPath(); g.arc(x, y, r, 0, Math.PI * 2);
      g.fillStyle = down ? C.accent : '#141f31';
      if (down) { g.shadowColor = C.accent; g.shadowBlur = 10; }
      g.fill(); g.shadowBlur = 0;
      g.strokeStyle = down ? C.accent : 'rgba(140,170,210,.5)'; g.lineWidth = 1.2; g.stroke();
      if (t) txt(t, x, y + 3.5, down ? '#04121b' : '#a9b8cc');
    };
    const bar = (x, y, ww, hh, v, down, t) => {
      g.fillStyle = '#141f31'; roundRect(g, x, y, ww, hh, hh / 2); g.fill();
      if (v > 0) { g.fillStyle = down ? C.accent : 'rgba(140,170,210,.5)'; roundRect(g, x, y, Math.max(hh, ww * v), hh, hh / 2); g.fill(); }
      g.strokeStyle = 'rgba(140,170,210,.45)'; g.lineWidth = 1; roundRect(g, x, y, ww, hh, hh / 2); g.stroke();
      txt(t, x + ww / 2, y + hh - 3, v > 0.5 ? '#04121b' : '#a9b8cc', 8);
    };
    // 扳机 (左转 / 右转, 模拟量) + 肩键
    bar(40, 4, 70, 13, p ? p.lt : 0, B.lt, 'LT'); bar(190, 4, 70, 13, p ? p.rt : 0, B.rt, 'RT');
    bar(40, 21, 70, 12, B.lb ? 1 : 0, B.lb, 'LB'); bar(190, 21, 70, 12, B.rb ? 1 : 0, B.rb, 'RB');
    // 机身
    g.fillStyle = '#0e1624'; g.strokeStyle = 'rgba(140,170,210,.4)'; g.lineWidth = 1.5;
    g.beginPath();
    g.moveTo(70, 40); g.lineTo(230, 40);
    g.bezierCurveTo(268, 40, 290, 110, 292, 172); g.quadraticCurveTo(262, 190, 236, 150);
    g.lineTo(64, 150); g.quadraticCurveTo(38, 190, 8, 172);
    g.bezierCurveTo(10, 110, 32, 40, 70, 40); g.closePath(); g.fill(); g.stroke();
    // 摇杆: 左上 / 右下
    const stickViz = (x, y, sx, sy, down, t) => {
      g.beginPath(); g.arc(x, y, 20, 0, Math.PI * 2); g.fillStyle = '#0a111c'; g.fill();
      g.strokeStyle = down ? C.accent : 'rgba(140,170,210,.5)'; g.lineWidth = down ? 2.2 : 1.2; g.stroke();
      const moving = sx || sy;
      g.beginPath(); g.arc(x + sx * 11, y + sy * 11, 9, 0, Math.PI * 2);
      g.fillStyle = moving ? C.accent : '#5c6b85'; if (moving) { g.shadowColor = C.accent; g.shadowBlur = 10; } g.fill(); g.shadowBlur = 0;
      txt(t, x, y + 33, 'rgba(200,220,245,.55)', 8);
    };
    stickViz(75, 72, p ? p.lx : 0, p ? p.ly : 0, B.l3, 'LS');
    stickViz(195, 116, p ? p.rx : 0, p ? p.ry : 0, B.r3, 'RS');
    // 十字键
    const dx = 108, dy = 116, a = 9;
    [['up', 0, -1], ['down', 0, 1], ['left', -1, 0], ['right', 1, 0]].forEach(([n, ix, iy]) => {
      const x0 = dx + ix * a - a / 2, y0 = dy + iy * a - a / 2;
      g.fillStyle = B[n] ? C.accent : '#141f31'; g.fillRect(x0, y0, a, a);
      g.strokeStyle = 'rgba(140,170,210,.5)'; g.lineWidth = 1; g.strokeRect(x0, y0, a, a);
    });
    // ABXY
    const bx = 228, by = 72;
    btn(bx, by - 16, 8, B.y, 'Y'); btn(bx - 16, by, 8, B.x, 'X'); btn(bx + 16, by, 8, B.b, 'B'); btn(bx, by + 16, 8, B.a, 'A');
    // View / HOME / Menu
    btn(128, 64, 5.5, B.back); btn(172, 64, 5.5, B.start); btn(150, 52, 7, B.home);
    txt('View', 128, 80, st.estop ? C.bad : 'rgba(200,220,245,.55)', 7); txt('Menu', 172, 80, 'rgba(200,220,245,.55)', 7);
    g.restore();
  }

  /* ===================== 渲染: 仪表 / 曲线 ===================== */
  function prepCanvas(c) {
    const dpr = window.devicePixelRatio || 1, w = c.clientWidth, h = c.clientHeight;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
    return { g, w, h };
  }
  // 云台曲线: 上 yaw、下 pitch, 每收到一帧 CAR_STATUS 记一个点 (st.hist), 各自按 10 s 里的最小、最大值缩放
  function drawChart() {
    const { g, w, h } = prepCanvas($('chart'));
    const C = getColors(), mono = css('--mono');
    const now = performance.now(), span = 10000;
    const panel = (y0, ph, kT, kA, minSpan, label) => {
      let lo = Infinity, hi = -Infinity;
      st.hist.forEach((p) => { lo = Math.min(lo, p[kT], p[kA]); hi = Math.max(hi, p[kT], p[kA]); });
      if (lo > hi) { lo = -minSpan / 2; hi = minSpan / 2; }
      const mid = (lo + hi) / 2, half = (Math.max(minSpan, hi - lo) / 2) * 1.15;
      lo = mid - half; hi = mid + half;
      const Y = (v) => y0 + ph - ((v - lo) / (hi - lo)) * ph;
      g.strokeStyle = 'rgba(110,150,200,.12)'; g.lineWidth = 1;
      for (let i = 0; i <= 2; i++) { const y = Math.round(y0 + (ph - 1) * i / 2) + 0.5; g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }
      for (let i = 0; i <= 10; i++) { const x = Math.round((w - 1) * i / 10) + 0.5; g.beginPath(); g.moveTo(x, y0); g.lineTo(x, y0 + ph); g.stroke(); }
      const line = (key, color, width) => {
        g.strokeStyle = color; g.lineWidth = width; g.beginPath();
        st.hist.forEach((p, i) => {
          const x = w - ((now - p.t) / span) * w;
          if (i === 0) g.moveTo(x, Y(p[key])); else g.lineTo(x, Y(p[key]));
        });
        g.stroke();
      };
      line(kT, C.accent, 1.5);
      line(kA, C.ok, 2);
      g.font = '9px ' + mono; g.fillStyle = C.dim; g.textAlign = 'left';
      g.fillText(`${label} ${hi.toFixed(1)}°`, 4, y0 + 10);
      g.fillText(`${lo.toFixed(1)}°`, 4, y0 + ph - 3);
    };
    const ph = h / 2 - 3;
    panel(0, ph, 'yT', 'y', 4, 'yaw');
    panel(h - ph, ph, 'pT', 'p', 2, 'pitch');
  }

  /* ===================== 渲染: 文本面板 ===================== */
  const hz = (win, now) => { while (win.length && now - win[0] > 1000) win.shift(); return win.length; };
  let lastPanel = 0, lastLog = 0;
  function renderPanels(now) {
    const C = getColors();
    // 指令区 (每帧)
    $('o-vx').textContent = Math.round(st.vx);
    $('o-vy').textContent = Math.round(st.vy);
    $('o-level').textContent = cfg.level;
    $('o-yaw').textContent = wrap180(st.yawT).toFixed(1);
    $('o-pitch').textContent = st.pitchT.toFixed(1);
    $('o-flags').textContent = st.flags.toString(16).padStart(2, '0').toUpperCase();
    if (cfg.scheme === 'pad') drawPadViz(); else renderKeys();
    $('m-l').classList.toggle('down', input.mouse.l && input.locked);
    $('m-r').classList.toggle('down', input.mouse.r && input.locked);
    $('m-wheel').className = 'wheel' + (now - mouseViz.wheelT < 150 ? (mouseViz.wheel < 0 ? ' up' : ' dn') : '');
    $('m-dot').style.transform = `translate(${clamp(mouseViz.dx, -40, 40)}px, ${clamp(mouseViz.dy, -26, 26)}px)`;
    if (cfg.scheme !== 'pad') stick.draw(C.accent); // 手柄方案下虚拟摇杆卡片隐藏

    const online = carOnline(now);
    const car = st.car;
    drawChart();

    if (now - lastPanel < 100) return;
    lastPanel = now;
    const padId = cfg.scheme === 'pad' ? (padCtl.state && padCtl.state.id) : (input.pad && input.pad.id);
    $('o-src').textContent = '输入源: ' + st.src + (padId ? '  ·  🎮 ' + padId.slice(0, 22) : '');
    if (cfg.scheme === 'pad') {
      $('pad-hint').classList.toggle('ok', !!padCtl.state);
      $('pad-status').textContent = padCtl.state ? padCtl.state.id : padCtl.badId ? '不是 XInput 标准映射: ' + padCtl.badId : '未检测到手柄';
      $('pad-status').className = padCtl.state ? 'ok' : padCtl.badId ? 'bad' : '';
    }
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

    // C 板回的: 模式、使能 / 急停位、底盘航向、云台 yaw (对地) 和 pitch (编码器角)、err_code bit0;
    // 电池、速度、温度、CPU 它没有, 都填 0, 这里不显示
    const tag = $('car-online');
    tag.className = 'tag' + (online ? ' on' : transport ? ' warn' : '');
    tag.textContent = online ? '在线' : transport ? '等待数据' : '离线';
    $('s-mode').textContent = online ? modeById(car.mode).name : '--';
    $('s-head').textContent = online ? (car.heading / 100).toFixed(1) + '°' : '--';
    $('s-gimbal').textContent = online ? `${(car.gimbal_yaw / 100).toFixed(1)}° / ${(car.gimbal_pitch / 100).toFixed(1)}°` : '--';
    $('s-rel').textContent = online ? wrap180((car.gimbal_yaw - car.heading) / 100).toFixed(1) + '°' : '--';

    const chips = [];
    if (online) {
      // bit0: 云台 2 台、发射 3 台里有一台不在线 (底盘电机在底盘板上, C 板不知道)
      chips.push(car.err_code & 1 ? ['bad', '电机离线 (云台/发射)'] : ['ok', '云台/发射电机在线']);
      if (car.flags & L.FLAG.ESTOP) chips.push(['bad', '急停锁存']);
      chips.push(car.flags & L.FLAG.ENABLE ? ['ok', '已使能'] : ['warn', '未使能']);
    } else chips.push(['', '无数据']);
    $('err-chips').innerHTML = chips.map(([c, t]) => `<span class="chip ${c}">${t}</span>`).join('');

    // 选了模式, 车回的模式对不上超过 0.3 s (车上任何一条不满足就整车无力, 回的是无力)
    const want = st.mode !== L.MODE.RELAX && !st.estop;
    if (want && online && car.mode !== st.mode) { if (!st.mismatchT) st.mismatchT = now; } else st.mismatchT = 0;

    // 横幅
    const ban = $('banner');
    let txt = '', sub = '', cls = '';
    if (st.estop) txt = '紧急停止';
    else if (transport && !online) {
      txt = '车辆离线'; cls = 'warn';
      // 经树莓派没有 LINK_STATUS, pi_bridge 没开、网不通也不报错, 只能列出要查的
      if (transport.name === 'udp') sub = '没收到 C 板状态: pi_bridge 开着吗、C 板上电了吗、电脑和树莓派在同一个网吗';
      // LINK_STATUS 是桥端 ESP32 发的: peer_online 说的是车端 ESP32, 和 C 板在不在无关
      else if (linkOk) sub = st.link.peer_online ? '车端 ESP32 在线, C 板没回状态 (没上电 / 串口没接 / 固件不对)' : '桥端收不到车端 ESP32 的包';
    } else if (st.mismatchT && now - st.mismatchT > 300) {
      txt = `车没进「${modeById(st.mode).name}」`; cls = 'warn';
      if (car.flags & L.FLAG.ESTOP) sub = '车上急停锁着';
      else sub = 'IMU 还在升温 / 标定, 或云台电机掉过线被锁住 (按 V 再选模式)' + (car.err_code & 1 ? ' · 有电机离线' : '');
    }
    ban.innerHTML = txt + (sub ? `<small>${sub}</small>` : '');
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
  let lastFrame = performance.now(), fps = 60;
  function frame(now) {
    const dt = clamp((now - lastFrame) / 1000, 0, 0.1);
    lastFrame = now;
    fps = fps * 0.95 + (dt > 0 ? 1 / dt : 60) * 0.05;
    while (st.hist.length && now - st.hist[0].t > 10200) st.hist.shift();
    drawField(dt);
    renderPanels(now);
    requestAnimationFrame(frame);
  }

  /* ===================== 启动 ===================== */
  function init() {
    buildModes();
    buildKeys();
    buildPadMap();
    $('level-bar').innerHTML = '<i></i>'.repeat(10);
    setLevel(cfg.level);
    bindParams();
    bindToggles();
    setTeam(cfg.team);
    setScheme(cfg.scheme);
    $('sel-scheme').onchange = (e) => setScheme(e.target.value);
    $('sel-transport').value = cfg.transport;
    $('sel-baud').value = String(cfg.baud);
    $('inp-host').value = cfg.host;
    $('inp-port').value = cfg.port;
    showConnFields();
    $('sel-transport').onchange = (e) => { cfg.transport = e.target.value; saveCfg(); showConnFields(); };
    $('sel-baud').onchange = (e) => { cfg.baud = parseInt(e.target.value, 10); saveCfg(); };
    $('inp-host').onchange = (e) => { cfg.host = e.target.value.trim() || DEFAULT_CFG.host; e.target.value = cfg.host; saveCfg(); };
    $('inp-port').onchange = (e) => { cfg.port = clamp(parseInt(e.target.value, 10) || DEFAULT_CFG.port, 1, 65535); e.target.value = cfg.port; saveCfg(); };
    $('btn-connect').onclick = connect;
    $('btn-estop').onclick = () => setEstop(!st.estop);
    $('btn-team').onclick = () => setTeam(cfg.team === 'blue' ? 'red' : 'blue');
    $('btn-full').onclick = () => input.fullscreen().catch((e) => toast('全屏失败: ' + e.message));
    $('btn-help').onclick = toggleHelp;
    $('btn-help-close').onclick = toggleHelp;
    $('help').onclick = (e) => { if (e.target.id === 'help') toggleHelp(); };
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
    if (!UdpTransport.supported()) {
      const o = $('sel-transport').querySelector('option[value=udp]');
      o.textContent += ' (只有桌面版)';
      o.disabled = true;
    } else window.rmUdp.onWlan(showWlan);
    window.addEventListener('gamepadconnected', (e) => logEvent('手柄已连接: ' + e.gamepad.id, 'ev-ok'));
    window.addEventListener('gamepaddisconnected', () => logEvent('手柄已断开', 'ev-warn'));
    logEvent('RM-Link 上位机启动, 按 ` 查看键位' + (cfg.scheme === 'pad' ? ' (手柄方案: 墨将 彩虹2 PRO)' : ''));
    restartControl();
    requestAnimationFrame(frame);
  }

  // 调试/自动化测试入口
  window.RMApp = { st, cfg, input, parser, padCtl, setScheme, get transport() { return transport; }, connect, setMode, setEstop, toggleFriction, frameLog };
  init();
})();
