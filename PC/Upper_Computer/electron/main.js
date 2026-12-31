/*
 * RM-Link 桌面版 (Electron) 主进程
 *  - 加载同目录上一级的 index.html (与网页版共用同一套前端代码)
 *  - Web Serial: 由主进程弹出串口选择框
 *  - UDP (树莓派上的 pi_bridge): 主进程收发, 经 preload.js 给页面; 走 Wi-Fi 时让网卡进流媒体模式 (wlan.js)
 *  - 去掉菜单栏 → Ctrl+W 等快捷键不会误关窗口
 *  - 已连接时关闭窗口会弹窗确认
 */
'use strict';
const { app, BrowserWindow, Menu, dialog, session, ipcMain } = require('electron');
const dgram = require('dgram');
const dns = require('dns');
const path = require('path');
const wlan = require('./wlan.js');

app.setAppUserModelId('com.jjjg.rmlink');
if (!app.requestSingleInstanceLock()) app.quit();

let win = null;

function createWindow() {
  win = new BrowserWindow({
    width: 1600,
    height: 920,
    minWidth: 1200,
    minHeight: 720,
    backgroundColor: '#070b12',
    title: 'RM-Link 上位机',
    icon: path.join(__dirname, 'build', 'icon.png'),
    show: false,
    autoHideMenuBar: true,
    webPreferences: {
      contextIsolation: true,
      nodeIntegration: false,
      sandbox: true,
      preload: path.join(__dirname, 'preload.js'),
      backgroundThrottling: false, // 窗口在后台时控制循环不降频
    },
  });
  Menu.setApplicationMenu(null);

  win.once('ready-to-show', () => { win.maximize(); win.show(); });
  win.loadFile(path.join(__dirname, '..', 'index.html'));

  // 开发者工具: F12
  win.webContents.on('before-input-event', (e, input) => {
    if (input.type === 'keyDown' && input.key === 'F12') win.webContents.toggleDevTools();
    if (input.type === 'keyDown' && input.key === 'F11') win.setFullScreen(!win.isFullScreen());
  });

  // 页面在已连接状态下阻止关闭 (beforeunload) → 弹原生确认框
  win.webContents.on('will-prevent-unload', (e) => {
    const r = dialog.showMessageBoxSync(win, {
      type: 'warning',
      buttons: ['退出', '取消'],
      defaultId: 1,
      cancelId: 1,
      title: 'RM-Link',
      message: '设备仍处于连接状态，确定退出吗？',
      detail: '退出后车辆将在失控保护时间后自动停车。',
    });
    if (r === 0) e.preventDefault(); // preventDefault = 忽略 beforeunload, 允许关闭
  });

  // 外部链接不在应用内打开
  win.webContents.setWindowOpenHandler(() => ({ action: 'deny' }));
}

function setupSerial() {
  const ses = session.defaultSession;

  ses.on('select-serial-port', (event, portList, webContents, callback) => {
    event.preventDefault();
    if (!portList || portList.length === 0) {
      dialog.showMessageBox(win, {
        type: 'info', title: '串口', buttons: ['确定'],
        message: '未发现串口设备',
        detail: '请检查 ESP32 发射端是否已插入，以及 CP210x / CH340 驱动是否已安装。',
      }).then(() => callback(''));
      return;
    }
    const labels = portList.map((p) => {
      const name = p.displayName || p.portName || p.portId;
      const vidpid = p.vendorId ? `  [${(+p.vendorId).toString(16).padStart(4, '0')}:${(+p.productId || 0).toString(16).padStart(4, '0')}]` : '';
      return p.portName && p.displayName ? `${p.portName} — ${p.displayName}${vidpid}` : name + vidpid;
    });
    dialog.showMessageBox(win, {
      type: 'question',
      title: '选择串口',
      message: '选择 ESP32 发射端所在的串口',
      buttons: [...labels, '取消'],
      cancelId: labels.length,
      noLink: true,
    }).then(({ response }) => {
      callback(response < portList.length ? portList[response].portId : '');
    });
  });

  ses.setPermissionCheckHandler((wc, permission) => permission === 'serial' || permission === 'pointerLock' || permission === 'fullscreen' || permission === 'keyboardLock');
  ses.setDevicePermissionHandler((details) => details.deviceType === 'serial');
}

/* UDP 只有一个对端, 一个包就是一整帧, 原样转, 不拆不拼。
 * 收发出错不断开: pi_bridge 没开、网络断了都只表现为收不到数据, 恢复以后接着收发。 */
let udp = null;

function closeUdp() {
  if (udp) udp.close();
  udp = null;
  wlan.release();
}

function showWlan(state) {
  if (!win.isDestroyed()) win.webContents.send('wlan:state', state);
}

function setupUdp() {
  ipcMain.handle('udp:open', async (event, host, port) => {
    // 主机名只在这里解析一次, 之后直接发 IP; pi_bridge 只收 IPv4
    const { address } = await dns.promises.lookup(host, { family: 4 });
    closeUdp();
    udp = dgram.createSocket('udp4');
    udp.on('error', (e) => console.warn('udp', e.message)); // 没人接 error 事件主进程会崩
    udp.on('message', (msg) => { if (!event.sender.isDestroyed()) event.sender.send('udp:data', msg); });
    // connect 以后只收这个对端的包, send 不用再带地址
    await new Promise((resolve, reject) => udp.connect(port, address, (err) => (err ? reject(err) : resolve())));
    wlan.hold(udp.address().address, showWlan); // connect 以后本机地址就是走的那块网卡的
    return address;
  });
  ipcMain.on('udp:send', (event, data) => { if (udp) udp.send(data); });
  ipcMain.handle('udp:close', closeUdp);
}

app.whenReady().then(() => {
  setupSerial();
  setupUdp();
  createWindow();
});

app.on('second-instance', () => {
  if (win) { if (win.isMinimized()) win.restore(); win.focus(); }
});

app.on('window-all-closed', () => app.quit());
