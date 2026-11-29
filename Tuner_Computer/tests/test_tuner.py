# -*- coding: utf-8 -*-
"""
RM-Tuner 上位机测试：协议和固件头文件对照、拆帧、config 头读写、链路重发、仿真车、本地服务。
在 Tuner_Computer 目录或任意目录运行：python tests/test_tuner.py
"""

import base64
import json
import math
import os
import re
import socket
import struct
import sys
import threading
import time
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from tuner import params, protocol as P  # noqa: E402
from tuner.link import Link  # noqa: E402
from tuner.sim import Pid, SimCar, SimTransport  # noqa: E402

HEADER = os.path.join(ROOT, "firmware", "common", "rm_tuner_protocol.h")


def header_text() -> str:
    with open(HEADER, encoding="utf-8") as f:
        return f.read()


def crc8_ref(data, c=0xFF):
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
    return c


def crc16_ref(data, c=0xFFFF):
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


class TestProtocol(unittest.TestCase):
    def test_header_copies_identical(self):
        texts = []
        for sub in ("common", "esp32_tuner_bridge", "esp32_tuner_car"):
            with open(os.path.join(ROOT, "firmware", sub, "rm_tuner_protocol.h"), "rb") as f:
                texts.append(f.read())
        self.assertEqual(texts[0], texts[1])
        self.assertEqual(texts[0], texts[2])

    def test_constants_match_header(self):
        text = header_text()
        cmds = {m[0]: int(m[1], 16) for m in re.findall(r"RMT_CMD_(\w+)\s*=\s*(0x[0-9A-Fa-f]+)U", text)}
        for name, value in cmds.items():
            self.assertEqual(getattr(P, f"CMD_{name}"), value, name)
        ids = {int(v, 16) for v in re.findall(r"RMT_P_\w+\s*=\s*(0x[0-9A-Fa-f]+)U", text)}
        self.assertEqual(ids, {p.pid for p in params.PARAMS})
        sizes = dict(re.findall(r"sizeof\((rmt_\w+_t)\) == (\d+)", text))
        self.assertEqual(int(sizes["rmt_heartbeat_t"]), P.HEARTBEAT.size)
        self.assertEqual(int(sizes["rmt_estop_t"]), P.ESTOP.size)
        self.assertEqual(int(sizes["rmt_link_status_t"]), P.LINK_STATUS.size)
        self.assertEqual(int(sizes["rmt_param_set_t"]), P.PARAM_SET.size)
        self.assertEqual(int(sizes["rmt_param_get_t"]), P.PARAM_GET.size)
        self.assertEqual(int(sizes["rmt_param_value_t"]), P.PARAM_VALUE.size)
        self.assertEqual(int(sizes["rmt_step_test_t"]), P.STEP_TEST.size)
        self.assertEqual(int(sizes["rmt_sys_ctrl_t"]), P.SYS_CTRL.size)
        self.assertEqual(int(sizes["rmt_ack_t"]), P.ACK.size)

    def test_shared_cmds_match_rm_link(self):
        """心跳、急停、链路状态和 RM-Link 共用命令码和长度，两边的头文件要对得上"""
        path = os.path.join(os.path.dirname(ROOT), "Upper_Computer", "firmware", "common", "rm_link_protocol.h")
        if not os.path.exists(path):
            self.skipTest("没有 Upper_Computer")
        with open(path, encoding="utf-8") as f:
            text = f.read()
        cmds = {m[0]: int(m[1], 16) for m in re.findall(r"RML_CMD_(\w+)\s*=\s*(0x[0-9A-Fa-f]+)", text)}
        sizes = dict(re.findall(r"sizeof\((rml_\w+_t)\) == (\d+)", text))
        self.assertEqual(cmds["HEARTBEAT"], P.CMD_HEARTBEAT)
        self.assertEqual(cmds["ESTOP"], P.CMD_ESTOP)
        self.assertEqual(cmds["LINK_STATUS"], P.CMD_LINK_STATUS)
        self.assertEqual(int(sizes["rml_heartbeat_t"]), P.HEARTBEAT.size)
        self.assertEqual(int(sizes["rml_estop_t"]), P.ESTOP.size)
        self.assertEqual(int(sizes["rml_link_status_t"]), P.LINK_STATUS.size)

    def test_crc_tables_match_bitwise(self):
        import random
        rnd = random.Random(1)
        for _ in range(200):
            data = bytes(rnd.randrange(256) for _ in range(rnd.randrange(1, 60)))
            self.assertEqual(P.crc8(data), crc8_ref(data))
            self.assertEqual(P.crc16(data), crc16_ref(data))

    def test_parser_noise_split_and_resync(self):
        f1 = P.pack(P.CMD_PARAM_SET, P.PARAM_SET.pack(0x0101, 12.5), 7)
        f2 = P.pack(P.CMD_WAVE_DATA, P.encode_wave(1234, 0, [1.0, -2.5, 3.25]), 8)
        bad = bytearray(f1)
        bad[-1] ^= 0xFF
        stream = b"\x00\x55\xA5" + bytes(bad) + b"\xA5" + f1 + b"\xA5\x00" + f2
        parser = P.StreamParser()
        got = []
        for b in stream:                    # 逐字节喂：半包
            got.extend(parser.feed(bytes([b])))
        self.assertEqual([f.cmd for f in got], [P.CMD_PARAM_SET, P.CMD_WAVE_DATA])
        self.assertEqual(got[0].seq, 7)
        self.assertEqual(P.PARAM_SET.unpack(got[0].data), (0x0101, 12.5))
        ts, group, ch = P.decode_wave(got[1].data)
        self.assertEqual((ts, group), (1234, 0))
        self.assertAlmostEqual(ch[1], -2.5)
        # 一次喂一大块：粘包
        got = P.StreamParser().feed(stream * 3)
        self.assertEqual(len(got), 6)


class TestConfig(unittest.TestCase):
    def test_all_macros_found_and_in_range(self):
        entries, source = params.read_config()
        self.assertIn("工程源码", source)
        for p in params.PARAMS:
            self.assertIn(p.macro, entries, p.macro)
            v = entries[p.macro].value
            self.assertTrue(p.lo <= v <= p.hi, f"{p.macro} = {v} 不在 {p.lo}~{p.hi}")
            self.assertGreater(p.step, 0)

    def test_define_line_keeps_format(self):
        e = params.parse_defines(
            "#define GIMBAL_PITCH_ZERO_RAD          (-1.1781f)   /* −67.5° */\n"
            "#define GIMBAL_YAW_SPEED_KP            0.013f\n"
            "#define SHOOT_JAM_DETECT_MS           100U\n"
            "#define SHOOT_JAM_CURRENT             2700\n"
            "#define CHASSIS_WHEEL_MAX_RPM      8000.0f\n", "x.h")
        self.assertEqual(params.define_line(e["GIMBAL_PITCH_ZERO_RAD"], -1.2),
                         "#define GIMBAL_PITCH_ZERO_RAD          (-1.2f)      /* −67.5° */")
        f32 = struct.unpack("<f", struct.pack("<f", 0.016))[0]
        self.assertEqual(params.define_line(e["GIMBAL_YAW_SPEED_KP"], f32),
                         "#define GIMBAL_YAW_SPEED_KP            0.016f")
        self.assertEqual(params.define_line(e["SHOOT_JAM_DETECT_MS"], 120.0),
                         "#define SHOOT_JAM_DETECT_MS           120U")
        self.assertEqual(params.define_line(e["SHOOT_JAM_CURRENT"], 2500.0),
                         "#define SHOOT_JAM_CURRENT             2500")
        self.assertEqual(params.define_line(e["CHASSIS_WHEEL_MAX_RPM"], 7000.0),
                         "#define CHASSIS_WHEEL_MAX_RPM      7000.0f")
        again = params.parse_defines(params.define_line(e["GIMBAL_PITCH_ZERO_RAD"], -1.25), "x.h")
        self.assertAlmostEqual(again["GIMBAL_PITCH_ZERO_RAD"].value, -1.25)


class FakeCar:
    """假的车端：收到 PARAM_SET 回 PARAM_VALUE + ACK，可以设前几帧丢掉、或者一直不回"""

    is_sim = False
    name = "fake"

    def __init__(self, drop_first=0, silent=False):
        self.drop = drop_first
        self.silent = silent
        self.sets = 0
        self._parser = P.StreamParser()
        self._out = bytearray()
        self._cv = threading.Condition()

    def write(self, data):
        for f in self._parser.feed(data):
            if f.cmd != P.CMD_PARAM_SET:
                continue
            self.sets += 1
            if self.silent or self.drop > 0:
                self.drop -= 1
                continue
            pid, value = P.PARAM_SET.unpack(f.data)
            with self._cv:
                self._out += P.pack(P.CMD_PARAM_VALUE, P.PARAM_VALUE.pack(pid, value, P.STATUS_OK))
                self._out += P.pack(P.CMD_ACK, P.ACK.pack(f.cmd, f.seq, P.STATUS_OK))
                self._cv.notify()

    def read(self, timeout=0.05):
        with self._cv:
            if not self._out:
                self._cv.wait(timeout)
            data = bytes(self._out)
            self._out.clear()
        return data

    def close(self):
        pass


class TestLink(unittest.TestCase):
    def _run(self, car, wait):
        events = []
        link = Link(car, lambda *a: None, events.append)
        link.param_set(0x0104, 0.016)
        time.sleep(wait)
        link.close()
        return [e for e in events if e["t"] == "param"]

    def test_retry_after_lost_frame(self):
        car = FakeCar(drop_first=1)
        ev = self._run(car, 0.6)
        self.assertEqual(car.sets, 2)
        self.assertEqual(ev[0]["state"], "ok")
        self.assertAlmostEqual(ev[0]["value"], 0.016, places=6)

    def test_gives_up_after_three_tries(self):
        car = FakeCar(silent=True)
        ev = self._run(car, 0.9)
        self.assertEqual(car.sets, 3)
        self.assertEqual(ev[-1]["state"], "fail")


class TestSim(unittest.TestCase):
    def test_pid_ki_change_keeps_i_term(self):
        pid = Pid()
        pid.gains(0.01, 0.2, 0.0)
        pid.limits(1.0, 1.0)
        for _ in range(500):
            pid.calc(10.0, 0.0, 0.001)
        before = pid.ki * pid.integral
        pid.gains(0.01, 0.5, 0.0)
        self.assertAlmostEqual(pid.ki * pid.integral, before, places=9)
        pid.gains(0.01, 0.0, 0.0)
        pid.gains(0.01, 0.3, 0.0)           # 从 0 改上来：积分清零，不会一下顶到限幅
        self.assertEqual(pid.integral, 0.0)

    def _step(self, speed_kp):
        car = SimCar()
        car.p[0x0104] = speed_kp
        for _ in range(300):
            car.step()
        base = car.imu[0]
        car.start_excite(0, P.EXCITE_STEP, 10.0, 0.0, 2000)
        peak, flips, last = -1e9, 0, 0
        for _ in range(2000):
            car.step()
            peak = max(peak, car.imu[0] - base)
            s = (car.imu[2] > 20) - (car.imu[2] < -20)
            if s and last and s != last:
                flips += 1
            if s:
                last = s
        return peak - 10.0, flips

    def test_yaw_config_gains_stable_high_gain_oscillates(self):
        overshoot, flips = self._step(0.013)
        self.assertLess(overshoot, 2.0)
        self.assertLess(flips, 5)
        _, flips = self._step(0.03)
        self.assertGreaterEqual(flips, 5)

    def test_transport_end_to_end(self):
        waves, events = [], []
        link = Link(SimTransport(), lambda *w: waves.append(w), events.append)
        link.wave_start(1)
        link.param_set(0x0205, 0.06)
        link.estop()
        time.sleep(1.2)
        link.estop(release=True)
        time.sleep(0.3)
        link.close()
        self.assertGreater(len(waves), 400)          # 500 Hz，丢 0.5%
        self.assertTrue(all(w[1] == 1 for w in waves[-100:]))
        params_ok = [e for e in events if e["t"] == "param" and e["id"] == 0x0205 and e["state"] == "ok"]
        self.assertTrue(params_ok)
        self.assertAlmostEqual(params_ok[-1]["value"], 0.06, places=6)
        self.assertTrue(any(e["t"] == "ack" and e["what"] == "estop" and e["ok"] for e in events))
        self.assertTrue(any(e["t"] == "ack" and e["what"] == "estop_release" and e["ok"] for e in events))
        link_ev = [e for e in events if e["t"] == "link"][-1]
        self.assertTrue(link_ev["car_alive"])
        self.assertGreater(link_ev["wave_hz"], 400)


def ws_connect(port):
    s = socket.create_connection(("127.0.0.1", port), timeout=3)
    key = base64.b64encode(os.urandom(16)).decode()
    s.sendall((f"GET /ws HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
               f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
    head = b""
    while b"\r\n\r\n" not in head:
        head += s.recv(1)
    assert b" 101 " in head.split(b"\r\n")[0]
    return s


def ws_send(s, obj):
    data = json.dumps(obj).encode()
    mask = os.urandom(4)
    s.sendall(bytes((0x81, 0x80 | len(data))) + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(data)))


def ws_recv(s):
    def exact(n):
        buf = b""
        while len(buf) < n:
            chunk = s.recv(n - len(buf))
            if not chunk:
                raise ConnectionError
            buf += chunk
        return buf
    b0, b1 = exact(2)
    n = b1 & 0x7F
    if n == 126:
        n = struct.unpack("!H", exact(2))[0]
    elif n == 127:
        n = struct.unpack("!Q", exact(8))[0]
    return b0 & 0x0F, exact(n)


class TestServer(unittest.TestCase):
    def test_websocket_hello_connect_wave(self):
        from tuner import server
        srv, hub, url = server.start(0)
        try:
            s = ws_connect(srv.server_address[1])
            ws_send(s, {"t": "hello"})
            kinds = {}
            while "ports" not in kinds:
                op, data = ws_recv(s)
                m = json.loads(data)
                kinds[m["t"]] = m
            hello = kinds["hello"]
            self.assertEqual(len(hello["params"]), len(params.PARAMS))
            self.assertIn("GIMBAL_YAW_SPEED_KP", hello["config"])
            ws_send(s, {"t": "connect", "port": "sim", "group": 0})
            deadline = time.time() + 3
            got_bin = False
            while time.time() < deadline and not got_bin:
                op, data = ws_recv(s)
                if op == 0x2:
                    kind, group, nch, _, n = struct.unpack_from("<BBBBI", data)
                    self.assertEqual((kind, group, nch), (1, 0, 8))
                    self.assertEqual(len(data), 8 + 4 * n + 4 * n * nch)
                    got_bin = True
            self.assertTrue(got_bin)
            s.close()
        finally:
            hub.close()
            srv.shutdown()


if __name__ == "__main__":
    unittest.main(verbosity=2)
