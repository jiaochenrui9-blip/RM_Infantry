/*
 * 协议自测: node tests/protocol.test.js   (第 4 项要 gcc: 不在 PATH 里就设环境变量 CC 指向它)
 *  1. CRC 标准校验值 (check value of "123456789")
 *  2. 各命令编解码往返
 *  3. 流式解析: 粘包 / 半包 / 噪声 / 损坏帧
 *  4. 和 C 板的 Shared/Link/pc_link.c 字节级比对: 编译 tests/c_vectors.c, C 打的帧和 JS 一样、C 板能解 JS 打的帧
 *  5. firmware/ 下三份 rm_link_protocol.h 拷贝一致 (旧的 Arduino 版, 已被 Wireless/ESP-NOW 取代)
 */
'use strict';
const path = require('path');
const fs = require('fs');
const { execFileSync } = require('child_process');
const L = require('../js/protocol.js');

let pass = 0, fail = 0;
function ok(cond, name) {
  if (cond) { pass++; console.log('  \x1b[32m✓\x1b[0m ' + name); }
  else { fail++; console.log('  \x1b[31m✗ ' + name + '\x1b[0m'); }
}
const eq = (a, b) => JSON.stringify(a) === JSON.stringify(b);

console.log('\n[1] CRC');
const check = Buffer.from('123456789');
ok(L.crc8(check, 0, 9, 0x00) === 0xA1, 'CRC-8/MAXIM("123456789", init 0) = 0xA1');
ok(L.crc16(check, 0, 9) === 0x6F91, 'CRC-16/MCRF4XX("123456789") = 0x6F91');

console.log('\n[2] 编解码往返');
const samples = {
  [L.CMD.HEARTBEAT]: { timestamp: 0x12345678, src: 0, state: 0 },
  [L.CMD.ESTOP]: { active: 1, reason: 2 },
  [L.CMD.CHASSIS_CMD]: { mode: 1, flags: 0x03, vx: 1500, vy: -800, wz: 3000, yaw: -17999, pitch: 1250, speed_level: 60, shoot: 2, reserved: 0 },
  [L.CMD.CAR_STATUS]: { mode: 2, flags: 0x11, battery_mv: 24350, vx: -32768, vy: 32767, wz: 8000, heading: 9000, gimbal_yaw: -4500, gimbal_pitch: 300, err_code: 8, temp: -5, cpu_load: 23 },
  [L.CMD.LINK_STATUS]: { rssi: -55, channel: 1, peer_online: 1, reserved: 0, tx_ok: 65535, tx_fail: 12, rx_count: 999, loss_permille: 15 },
  [L.CMD.ACK]: { cmd_id: L.CMD.ESTOP, seq: 7, result: 0 },
};
const enc = new L.Encoder();
const frames = [];
const frameOf = {};   // cmd -> 这里打的那一帧
for (const cmd in samples) {
  const c = +cmd;
  const f = enc.encode(c, samples[c]);
  frames.push(f);
  frameOf[c] = f;
  ok(f.length === L.SCHEMA_LEN[c] + 9, `${L.CMD_NAME[c]} 帧长 ${f.length}`);
  const got = [];
  new L.Parser((fr) => got.push(fr)).push(f);
  ok(got.length === 1 && got[0].cmd === c && eq(got[0].payload, samples[c]), `${L.CMD_NAME[c]} 往返一致`);
}
// 和 pc_link.h 的结构体大小一样
ok(L.SCHEMA_LEN[L.CMD.CHASSIS_CMD] === 16 && L.SCHEMA_LEN[L.CMD.CAR_STATUS] === 20 && L.SCHEMA_LEN[L.CMD.HEARTBEAT] === 6 && L.SCHEMA_LEN[L.CMD.ACK] === 4,
  '负载长度 控制帧 16 / 状态 20 / 心跳 6 / 应答 4 B');
// 越界钳位
const clampF = L.encodePayload(L.CMD.CHASSIS_CMD, { vx: 99999, vy: -99999, mode: 300 });
const dc = L.decodePayload(L.CMD.CHASSIS_CMD, clampF);
ok(dc.vx === 32767 && dc.vy === -32768 && dc.mode === 255, '越界值钳位');

console.log('\n[3] 流式解析鲁棒性');
const all = Buffer.concat(frames.map((f) => Buffer.from(f)));
{
  const got = []; const p = new L.Parser((f) => got.push(f));
  for (const b of all) p.push([b]);
  ok(got.length === frames.length, '逐字节喂入 (半包)');
}
{
  const got = []; const p = new L.Parser((f) => got.push(f));
  p.push(all);
  ok(got.length === frames.length, '一次性喂入 (粘包)');
}
{
  const got = []; const p = new L.Parser((f) => got.push(f));
  const noise = Buffer.from([0x00, 0xA5, 0xFF, 0xA5, 0x13, 0x37, 0xA5, 0x02]);
  const mixed = Buffer.concat([noise, Buffer.from(frameOf[L.CMD.CHASSIS_CMD]), noise, Buffer.from(frameOf[L.CMD.CAR_STATUS]), noise]);
  p.push(mixed);
  ok(got.length === 2 && got[0].cmd === L.CMD.CHASSIS_CMD && got[1].cmd === L.CMD.CAR_STATUS, '噪声中提取帧 (含伪 SOF)');
}
{
  const got = []; const p = new L.Parser((f) => got.push(f));
  const bad = Buffer.from(frameOf[L.CMD.CHASSIS_CMD]); bad[10] ^= 0x40;
  p.push(Buffer.concat([bad, Buffer.from(frameOf[L.CMD.CHASSIS_CMD])]));
  ok(got.length === 1 && p.stats.crc16Err === 1, '数据损坏 → CRC16 拒绝, 后续帧正常');
}
{
  const got = []; const p = new L.Parser((f) => got.push(f));
  // 帧头损坏, 但损坏帧内部恰好含另一个完整帧 → 重同步应能找到
  const inner = Buffer.from(frameOf[L.CMD.ESTOP]);
  const fake = Buffer.from([0xA5, 0x20, 0x00, 0x00, 0x00]);
  p.push(Buffer.concat([fake, inner]));
  ok(got.length === 1 && got[0].cmd === L.CMD.ESTOP && p.stats.crc8Err >= 1, '帧头 CRC8 错误 → 重同步');
}
{
  // 随机模糊测试: 随机切分 + 随机噪声
  let seed = 12345; const rnd = () => ((seed = (seed * 1103515245 + 12345) & 0x7fffffff) / 0x7fffffff);
  let expect = 0; const chunks = [];
  for (let i = 0; i < 2000; i++) {
    if (rnd() < 0.2) chunks.push(Buffer.from([Math.floor(rnd() * 256), 0xA5, Math.floor(rnd() * 256)].slice(0, 1 + Math.floor(rnd() * 3))));
    const f = frames[Math.floor(rnd() * frames.length)];
    chunks.push(Buffer.from(f)); expect++;
  }
  const stream = Buffer.concat(chunks);
  const got = []; const p = new L.Parser((f) => got.push(f));
  let i = 0; while (i < stream.length) { const n = 1 + Math.floor(rnd() * 40); p.push(stream.subarray(i, i + n)); i += n; }
  // 噪声字节可能恰好把 SOF 放在帧前导致吞掉少量帧; 要求 ≥ 99%
  ok(got.length >= expect * 0.99 && got.length <= expect, `模糊测试 2000 帧 + 噪声: 解析 ${got.length}/${expect}`);
}

console.log('\n[4] JS ⇄ C 板 pc_link.c 字节级一致');
const linkDir = path.join(__dirname, '../../../Shared/Link');
const exe = path.join(require('os').tmpdir(), 'rml_c_vectors_' + process.pid + (process.platform === 'win32' ? '.exe' : ''));
const cc = process.env.CC || 'gcc';
// CC 给的是完整路径时, 把它的目录放进 PATH: MinGW 的 cc1 要从 PATH 找同目录的 DLL, 找不到就一声不吭地失败
const ccEnv = Object.assign({}, process.env, path.isAbsolute(cc) ? { PATH: path.dirname(cc) + path.delimiter + process.env.PATH } : {});
try {
  execFileSync(cc, ['-std=c11', '-Wall', '-Wextra', '-Werror', '-O2', '-I', path.join(__dirname, 'stubs'), '-I', linkDir,
    path.join(__dirname, 'c_vectors.c'), path.join(linkDir, 'pc_link.c'), '-o', exe], { env: ccEnv });
  // C 打包: C 板 PcLink_Pack 的序号从 0 起, JS 这边按同样顺序重新打一遍
  const order = [L.CMD.HEARTBEAT, L.CMD.ESTOP, L.CMD.CHASSIS_CMD, L.CMD.CAR_STATUS, L.CMD.ACK];
  const enc2 = new L.Encoder();
  const js = order.map((c) => L.toHex(enc2.encode(c, samples[c])));
  const out = execFileSync(exe).toString().trim().split(/\r?\n/);
  ok(out.length === order.length, `C 打了 ${out.length} 帧`);
  order.forEach((c, i) => ok((out[i] || '').trim() === js[i], `C 打包 ${L.CMD_NAME[c]} 与 JS 一致`));

  // C 板解 JS 打的流: 噪声 + 控制帧 + 一帧改坏的控制帧 (CRC16 不对, 不能覆盖前一帧) + 心跳 + 急停
  const enc3 = new L.Encoder();
  const good = enc3.encode(L.CMD.CHASSIS_CMD, samples[L.CMD.CHASSIS_CMD]);
  const bad = enc3.encode(L.CMD.CHASSIS_CMD, Object.assign({}, samples[L.CMD.CHASSIS_CMD], { vx: -1 }));
  bad[bad.length - 1] ^= 0x01;
  const hb = enc3.encode(L.CMD.HEARTBEAT, samples[L.CMD.HEARTBEAT]);
  const estopSeq = enc3.seq;
  const es = enc3.encode(L.CMD.ESTOP, samples[L.CMD.ESTOP]);
  const noise = Buffer.from([0x00, 0xA5, 0xFF, 0xA5, 0x13]);
  const stream = Buffer.concat([noise, Buffer.from(good), Buffer.from(bad), noise, Buffer.from(hb), Buffer.from(es)]);
  const res = execFileSync(exe, ['parse', L.toHex(stream)]).toString().trim().split(/\r?\n/);
  const s = samples[L.CMD.CHASSIS_CMD];
  // 急停锁着时 PcLink_GetRobotCmd 返回 0 (online=0), 帧内容照样给
  ok(res[0] === `robot mode=${s.mode} flags=${s.flags} vx=${s.vx} vy=${s.vy} wz=${s.wz} yaw=${s.yaw} pitch=${s.pitch} level=${s.speed_level} shoot=${s.shoot} online=0`,
    'C 板解控制帧 (坏帧被丢掉): ' + res[0]);
  ok(res[1] === `estop=1 ack=1 seq=${estopSeq} heartbeat=1 ts=${samples[L.CMD.HEARTBEAT].timestamp}`, 'C 板解急停、心跳: ' + res[1]);
  fs.unlinkSync(exe);
} catch (e) {
  ok(false, `${cc} 编译/运行失败 (gcc 不在 PATH 里就设环境变量 CC): ` + (e.stderr ? e.stderr.toString() : e.message));
}

console.log('\n[5] 头文件拷贝一致');
const h = (p) => fs.readFileSync(path.join(__dirname, '..', p), 'utf8');
const base = h('firmware/common/rm_link_protocol.h');
ok(h('firmware/esp32_bridge/rm_link_protocol.h') === base, 'esp32_bridge/rm_link_protocol.h');
ok(h('firmware/esp32_car/rm_link_protocol.h') === base, 'esp32_car/rm_link_protocol.h');

console.log('\n示例帧 (文档用):');
frames.forEach((f, i) => console.log('  ' + L.CMD_NAME[+Object.keys(samples)[i]].padEnd(12) + L.toHex(f)));

console.log(`\n结果: ${pass} 通过, ${fail} 失败\n`);
process.exit(fail ? 1 : 0);
