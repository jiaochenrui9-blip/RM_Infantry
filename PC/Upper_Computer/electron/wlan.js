/*
 * 经 Wi-Fi 连树莓派时, 让无线网卡进流媒体模式, 断开或退出 RM-Link 就恢复。
 *
 * 网卡隔一阵会扫一遍别的信道, 平时每次离开热点约 0.12 s, 连着几秒。控制帧间隔超过 C 板的 100 ms 就整车无力一下,
 * 开车时一卡一卡。流媒体模式下每次只离开约 0.05 s, 够不着 100 ms。普通权限就能开, 不改系统设置。
 * 实测见 Wireless/Pi_Bridge/notes.md「扫描怎么压住」。
 *
 * 这个模式跟着打开它的进程走。Node 调不了 wlanapi.dll, 所以另起一个 wlan_stream.ps1 去开着。
 */
'use strict';
const path = require('path');
const { spawn } = require('child_process');

const SCRIPT = path.join(__dirname, 'wlan_stream.ps1').replace('app.asar', 'app.asar.unpacked'); // asar 里的文件 powershell 读不到

let helper = null;

// 连上树莓派调一次。onState: on 开着 | off 没开 (Wi-Fi 断了, 或者网卡不支持) | null 不走 Wi-Fi, 或者已经断开
function hold(localAddress, onState) {
  const p = spawn('powershell.exe', ['-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', SCRIPT, '-Local', localAddress, '-Parent', process.pid],
    { windowsHide: true, stdio: ['ignore', 'pipe', 'ignore'] });
  p.stdout.on('data', (d) => onState(d.toString().trim()));
  p.on('error', () => {}); // 起不来: 后面跟着 close
  p.on('close', (code) => onState(p.killed || code === 3 ? null : 'off')); // 退出码 3: 不是无线网卡
  helper = p;
}

function release() {
  if (helper) helper.kill();
}

module.exports = { hold, release };
