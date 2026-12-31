/*
 * 给页面用的 UDP。窗口开着 sandbox, preload 拿不到 dgram, 收发在主进程 main.js 里, 这里只转一下。
 * 页面里是 window.rmUdp; 网页版没有它, js/transport.js 靠这个判断能不能用 UDP。
 */
'use strict';
const { contextBridge, ipcRenderer } = require('electron');

let onData = () => {};
let onWlan = () => {};
ipcRenderer.on('udp:data', (event, data) => onData(data));
ipcRenderer.on('wlan:state', (event, state) => onWlan(state));

contextBridge.exposeInMainWorld('rmUdp', {
  open: (host, port) => ipcRenderer.invoke('udp:open', host, port), // 返回解析出的 IP
  send: (data) => ipcRenderer.send('udp:send', data),
  close: () => ipcRenderer.invoke('udp:close'),
  onData: (cb) => { onData = cb; },
  onWlan: (cb) => { onWlan = cb; }, // 无线网卡进没进流媒体模式, 取值见 wlan.js 的 hold
});
