/*
 * 手柄层自测: node tests/gamepad.test.js
 *  1. 摇杆整形: 圆形死区 / expo / 模长不超过 1
 *  2. 选手柄: 优先 standard 映射
 *  3. 按键事件: press / release / hold 只触发一次
 *  4. 非 standard 映射 (D-Input) 拒绝使用
 *  5. 断开: 报 disconnect, 按住的键补 release
 */
'use strict';
const P = require('../js/gamepad.js');

let pass = 0, fail = 0;
function ok(cond, name) {
  if (cond) { pass++; console.log('  \x1b[32m✓\x1b[0m ' + name); }
  else { fail++; console.log('  \x1b[31m✗ ' + name + '\x1b[0m'); }
}
const near = (a, b, e) => Math.abs(a - b) < (e || 1e-9);

// 假手柄: standard 映射, 17 个键, 4 个轴
function fakePad(o) {
  o = o || {};
  const buttons = Array.from({ length: 17 }, () => ({ pressed: false, value: 0 }));
  (o.down || []).forEach((n) => { buttons[P.BTN[n]] = { pressed: true, value: 1 }; });
  if (o.lt != null) buttons[6] = { pressed: o.lt > 0, value: o.lt };
  if (o.rt != null) buttons[7] = { pressed: o.rt > 0, value: o.rt };
  return { id: o.id || 'Xbox 360 Controller (XInput STANDARD GAMEPAD)', connected: true, mapping: o.mapping == null ? 'standard' : o.mapping, axes: o.axes || [0, 0, 0, 0], buttons };
}
const types = (ev) => ev.map((e) => e.type + (e.btn ? ':' + e.btn : ''));

console.log('\n[1] 摇杆整形');
let s = P.shapeStick(0.05, 0.05, 0.08, 0.35);
ok(s.x === 0 && s.y === 0, '死区内输出 0 (圆形死区, 0.05/0.05 模长 0.071)');
s = P.shapeStick(1, 0, 0.08, 0.35);
ok(near(s.x, 1) && s.y === 0, '推满输出 1');
s = P.shapeStick(1, 1, 0.08, 0);
ok(near(Math.hypot(s.x, s.y), 1) && near(s.x, s.y), '斜推满: 模长归一到 1, 方向不变');
s = P.shapeStick(0.0801, 0, 0.08, 0);
ok(s.x > 0 && s.x < 0.001, '刚出死区从 0 平滑起步');
const lin = P.shapeStick(0.5, 0, 0.08, 0).x, ex = P.shapeStick(0.5, 0, 0.08, 0.5).x;
ok(ex < lin, 'expo > 0 时半推量输出更小 (中段更细)');
s = P.shapeStick(-0.6, 0.3, 0.08, 0.35);
ok(s.x < 0 && s.y > 0, '符号保持');

console.log('\n[2] 选手柄');
const dpad = fakePad({ id: 'DInput', mapping: '' });
const xpad = fakePad();
ok(P.pickPad([null, dpad, xpad]) === xpad, '优先 standard 映射');
ok(P.pickPad([null, dpad]) === dpad, '没有 standard 时返回第一个 (之后由 update 拒绝)');
ok(P.pickPad([]) === null && P.pickPad(null) === null, '没有手柄返回 null');

console.log('\n[3] 按键事件');
let c = new P.PadController({ holdMs: 800 });
let r = c.update(fakePad(), 0);
ok(eq(types(r.events), ['connect']), '首次接入报 connect');
r = c.update(fakePad({ down: ['a', 'back'] }), 10);
ok(eq(types(r.events), ['press:a', 'press:back']), '按下报 press');
r = c.update(fakePad({ down: ['a', 'back'] }), 500);
ok(r.events.length === 0, '按住未到 800 ms 无事件');
r = c.update(fakePad({ down: ['a', 'back'] }), 820);
ok(eq(types(r.events), ['hold:a', 'hold:back']), '按住 800 ms 报 hold');
r = c.update(fakePad({ down: ['a', 'back'] }), 2000);
ok(r.events.length === 0, 'hold 只报一次');
ok(c.heldFor('back', 2000) === 1990, 'heldFor 计时');
r = c.update(fakePad({ down: ['back'] }), 2010);
ok(eq(types(r.events), ['release:a']), '松开报 release');
r = c.update(fakePad({ rt: 0.1 }), 2020);
ok(!r.state.btn.rt && types(r.events).join() === 'release:back', 'RT 0.1 低于阈值不算按下');
r = c.update(fakePad({ rt: 1, lt: 0.6 }), 2030);
ok(r.state.btn.rt && r.state.rt === 1 && r.state.btn.lt && r.state.lt === 0.6, 'RT / LT 模拟量 (底盘旋转用)');
r = c.update(fakePad({ down: ['rb', 'lb'] }), 2032);
ok(r.state.btn.rb && r.state.btn.lb && types(r.events).join() === 'press:lb,press:rb,release:lt,release:rt', 'RB (M2 开火) / LB (M1 自瞄) 电平与边沿');
ok(c.heldFor('rb', 2300) === 268, 'RB 按住计时 (> 250 ms 连发)');
r = c.update(fakePad({ axes: [0.5, -1, 0, 0.04] }), 2040);
ok(r.state.lx > 0 && r.state.ly < 0 && r.state.ry === 0, '轴整形接入 (左摇杆移动, 右摇杆死区)');

console.log('\n[4] 非 standard 映射');
c = new P.PadController();
r = c.update(fakePad({ id: 'BIGBIG WON DInput', mapping: '', rt: 0.5, axes: [1, 1, 1, 1] }), 0);
ok(r.state === null && eq(types(r.events), ['unsupported']), 'D-Input 不启用, 报 unsupported');
r = c.update(fakePad({ id: 'BIGBIG WON DInput', mapping: '' }), 10);
ok(r.events.length === 0, 'unsupported 同一个手柄只报一次');

console.log('\n[5] 断开');
c = new P.PadController();
c.update(fakePad(), 0);
c.update(fakePad({ down: ['lb'], rt: 1 }), 10);
r = c.update(null, 20);
ok(r.state === null, '断开后无状态');
const t = types(r.events);
ok(t[0] === 'disconnect' && t.includes('release:lb') && t.includes('release:rt'), '断开报 disconnect, 按住的键补 release');
r = c.update(null, 30);
ok(r.events.length === 0, '断开只报一次');
r = c.update(fakePad(), 40);
ok(eq(types(r.events), ['connect']), '重新接入报 connect');

function eq(a, b) { return JSON.stringify(a) === JSON.stringify(b); }

console.log(`\n${pass} 过, ${fail} 失败\n`);
process.exit(fail ? 1 : 0);
