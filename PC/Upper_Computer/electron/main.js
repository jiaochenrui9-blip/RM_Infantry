/*
 * RM-Link 桌面版 (Electron) 主进程
 *  - 加载同目录上一级的 index.html (与网页版共用同一套前端代码)
 *  - Web Serial: 由主进程弹出串口选择框
 *  - 去掉菜单栏 → Ctrl+W 等快捷键不会误关窗口
 *  - 已连接时关闭窗口会弹窗确认
 */
'use strict';
const { app, BrowserWindow, Menu, dialog, session } = require('electron');
const path = require('path');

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

app.whenReady().then(() => {
  setupSerial();
  createWindow();
});

app.on('second-instance', () => {
  if (win) { if (win.isMinimized()) win.restore(); win.focus(); }
});

app.on('window-all-closed', () => app.quit());
