/*
 * 无线网卡流媒体模式的主进程半边 (electron/wlan.js) 自测: node tests/wlan.test.js
 * 只有 [0] 起真助手, 它认出回环不是无线网卡就退, 不碰网卡; 后面用假助手。
 * 真的开这个模式、断网重连、退出恢复要在真机上试, 见 notes.md「Wi-Fi 低延迟」。
 */
'use strict';
const cp = require('child_process');
const { EventEmitter } = require('events');

let pass = 0, fail = 0;
function ok(cond, name) {
  if (cond) { pass++; console.log('  \x1b[32m✓\x1b[0m ' + name); }
  else { fail++; console.log('  \x1b[31m✗ ' + name + '\x1b[0m'); }
}

const realSpawn = cp.spawn;
let fake = null, args = [];
cp.spawn = (file, a, opt) => {
  args = a;
  if (!fake) return realSpawn(file, a, opt);
  fake = Object.assign(new EventEmitter(), { stdout: new EventEmitter(), killed: false });
  fake.kill = () => { fake.killed = true; fake.emit('close', null); };
  return fake;
};
const wlan = require('../electron/wlan.js');

let seen = [];
const hold = (ip) => { seen = []; wlan.hold(ip, (s) => seen.push(s)); };
const is = (...want) => JSON.stringify(seen) === JSON.stringify(want);

(async () => {
  if (process.platform === 'win32') {
    console.log('\n[0] 真助手');
    await new Promise((r) => wlan.hold('127.0.0.1', (s) => { seen.push(s); r(); }));
    ok(is(null), '不走 Wi-Fi: 助手自己退, 那格不显示');
  }

  console.log('\n[1] 假助手');
  fake = {};
  hold('10.44.0.231');
  ok(args[args.indexOf('-Local') + 1] === '10.44.0.231' && args[args.indexOf('-Parent') + 1] === process.pid, '把本机地址和自己的 pid 交给助手');
  fake.stdout.emit('data', Buffer.from('on\r\n'));
  ok(is('on'), '开上了');
  fake.stdout.emit('data', Buffer.from('off\r\n')); fake.stdout.emit('data', Buffer.from('on\r\n'));
  ok(is('on', 'off', 'on'), 'Wi-Fi 断了又连回来');
  wlan.release();
  ok(fake.killed && is('on', 'off', 'on', null), '断开: 结束助手, 那格收起来');

  hold('10.44.0.231'); fake.stdout.emit('data', Buffer.from('on\r\n')); fake.emit('close', 1);
  ok(is('on', 'off'), '助手自己没了: 报没开');
  hold('10.44.0.231'); fake.emit('error', new Error('ENOENT')); fake.emit('close', -4058);
  ok(is('off'), '助手起不来: 报没开, 主进程不崩');

  console.log(`\n${pass} 通过, ${fail} 失败`);
  process.exit(fail ? 1 : 0);
})();
