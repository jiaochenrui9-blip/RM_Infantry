# -*- coding: utf-8 -*-
"""
RM-Tuner 上位机测试：协议和 ESP32、RM-Link 的头文件对照、拆帧、config 头读写、链路、仿真车、本地服务。
和 C 板真代码的对照在 test_firmware.py。在任意目录运行：python tests/test_tuner.py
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
from tuner.link import Link, UdpTransport  # noqa: E402
from tuner.server import Guard  # noqa: E402
from tuner.sim import GIMBAL_PARAMS, Pid, SimCar, SimTransport  # noqa: E402

HEADER = os.path.join(ROOT, "firmware", "common", "rm_tuner_protocol.h")


def header_text() -> str:
    with open(HEADER, encoding="utf-8") as f:
        return f.read()


def wait_until(cond, timeout=2.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.005)
    return cond()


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


class FakePiBridge:
    """假的树莓派 pi_bridge：和真的一样按长度把关（一个包正好一帧），串口那头接仿真车，拆出的帧一帧一个包发回去"""

    def __init__(self, car, port=0) -> None:
        self.car = car
        self.bad = []                   # 不是正好一帧、真 pi_bridge 会丢掉的包
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.002)
        self.port = self.sock.getsockname()[1]
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        parser, peer = P.StreamParser(), None
        while not self._stop.is_set():
            try:
                pkt, peer = self.sock.recvfrom(2048)
                if 9 <= len(pkt) <= 189 and pkt[0] == P.SOF and len(pkt) == 9 + int.from_bytes(pkt[1:3], "little"):
                    self.car.write(pkt)
                else:
                    self.bad.append(pkt)
            except OSError:             # 超时；对面关了以后 Windows 报“连接被重置”
                pass
            for f in parser.feed(self.car.read(0.002)):
                if peer:
                    self.sock.sendto(P.pack(f.cmd, f.data, f.seq), peer)

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self.sock.close()


class TestUdp(unittest.TestCase):
    def test_through_pi_bridge(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
        s.close()
        with self.assertRaises(OSError):
            UdpTransport("127.0.0.1", 70000)

        events, waves = [], []
        link = Link(UdpTransport("127.0.0.1", port), lambda *w: waves.append(w), events.append,
                    [p.pid for p in params.PARAMS], 1)
        time.sleep(0.5)                 # pi_bridge 还没开：链路不能自己断
        self.assertFalse(link.closed)
        self.assertFalse(link.snapshot()["car_alive"])

        car = SimTransport()
        self.addCleanup(car.close)
        bridge = FakePiBridge(car, port)
        self.addCleanup(bridge.close)
        self.addCleanup(link.close)
        ids = {p.pid for p in GIMBAL_PARAMS}
        self.assertTrue(wait_until(lambda: waves and ids <= {e["id"] for e in list(events) if e["t"] == "param"}))
        link.param_set(0x0205, 0.3)
        self.assertTrue(wait_until(lambda: any(e["t"] == "param" and e["id"] == 0x0205 and e["state"] == "ok"
                                               for e in list(events))))
        self.assertEqual(bridge.bad, [])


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
        actions = {m[0]: int(m[1]) for m in re.findall(r"RMT_SYS_(\w+)\s*=\s*(\d+)U", text)}
        for name, value in actions.items():
            self.assertEqual(getattr(P, f"SYS_{name}"), value, name)
        sizes = dict(re.findall(r"sizeof\((rmt_\w+_t)\) == (\d+)", text))
        self.assertEqual(int(sizes["rmt_heartbeat_t"]), P.HEARTBEAT.size)
        self.assertEqual(int(sizes["rmt_estop_t"]), P.ESTOP.size)
        self.assertEqual(int(sizes["rmt_link_status_t"]), P.LINK_STATUS.size)
        self.assertEqual(int(sizes["rmt_param_set_t"]), P.PARAM_SET.size)
        self.assertEqual(int(sizes["rmt_param_get_t"]), P.PARAM_GET.size)
        self.assertEqual(int(sizes["rmt_param_value_t"]), P.PARAM_VALUE.size)
        self.assertEqual(int(sizes["rmt_wave_batch_t"]), P.WAVE_BATCH_HEAD.size)
        self.assertEqual(int(sizes["rmt_step_test_t"]), P.STEP_TEST.size)
        self.assertEqual(int(sizes["rmt_sys_ctrl_t"]), P.SYS_CTRL.size)
        self.assertEqual(int(sizes["rmt_ack_t"]), P.ACK.size)

    def test_shared_cmds_match_rm_link(self):
        """心跳、急停、车状态、链路状态和 RM-Link 共用命令码和长度，两边的头文件要对得上"""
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
        self.assertEqual(cmds["CAR_STATUS"], P.CMD_CAR_STATUS)
        self.assertEqual(int(sizes["rml_heartbeat_t"]), P.HEARTBEAT.size)
        self.assertEqual(int(sizes["rml_estop_t"]), P.ESTOP.size)
        self.assertEqual(int(sizes["rml_car_status_t"]), P.CAR_STATUS.size)
        self.assertEqual(1 << int(re.search(r"RML_FLAG_ESTOP\s+\(1u << (\d+)\)", text)[1]), P.CAR_FLAG_ESTOP)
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

    def test_wave_batch(self):
        samples = [tuple(float(10 * i + c) for c in range(8)) for i in range(5)]
        data = P.encode_wave_batch(0xFFFFFFFE, 1, 2, samples)
        self.assertEqual(len(data), 168)
        self.assertEqual(P.decode_wave_batch(data), (0xFFFFFFFE, 1, 2, samples))
        self.assertIsNone(P.decode_wave_batch(data[:-1]))       # 少一个字节
        self.assertIsNone(P.decode_wave_batch(data[:4]))
        self.assertIsNone(P.decode_wave_batch(data[:5] + b"\x09" + data[6:]))     # 9 个通道


class TestConfig(unittest.TestCase):
    def test_all_macros_found_and_in_range(self):
        entries, source = params.read_config()
        self.assertIn("工程源码", source)
        files, _ = params._header_files()
        for p in params.PARAMS:
            if p.header not in files:       # 底盘工程不在仓库里时没有底盘头
                continue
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
    """假的车端，规矩和 C 板一样：写参数回 PARAM_VALUE，读全部逐个报、报完回 ACK，激励和系统控制回 ACK。
    波形要测试自己发（emit）"""

    is_sim = False
    name = "fake"

    def __init__(self, values=None):
        self.values = dict(values or {})
        self.drop = 0               # 接下来几个请求当没收到（心跳不算）
        self.silent = False         # 只回心跳
        self.skip = set()           # 读全部时漏报的参数，单个问才给
        self.result = P.STATUS_OK   # 激励、系统控制的结果
        self.state = P.STATE_RELAX  # 心跳里报的
        self.hold = None            # 不是 None 时写参数的回应先攒着
        self.got = []               # 收到的帧，心跳不记
        self._parser = P.StreamParser()
        self._out = bytearray()
        self._cv = threading.Condition()

    def emit(self, cmd, payload):
        with self._cv:
            self._out += P.pack(cmd, payload)
            self._cv.notify()

    def emit_wave(self, first_ms, group=0):
        self.emit(P.CMD_WAVE_BATCH, P.encode_wave_batch(first_ms, group, 2, [(0.0,) * 8] * 5))

    def count(self, cmd, head=b""):
        return sum(1 for f in self.got if f.cmd == cmd and f.data.startswith(head))

    def _value(self, pid):
        ok = pid in self.values
        return P.PARAM_VALUE.pack(pid, self.values.get(pid, 0.0), P.STATUS_OK if ok else P.STATUS_UNKNOWN_ID)

    def write(self, data):
        for f in self._parser.feed(data):
            if f.cmd == P.CMD_HEARTBEAT:
                self.emit(f.cmd, P.HEARTBEAT.pack(P.HEARTBEAT.unpack(f.data)[0], P.SRC_CAR, self.state))
                continue
            self.got.append(f)
            if self.silent or self.drop > 0:
                self.drop -= 1
                continue
            if f.cmd == P.CMD_PARAM_SET:
                pid, value = P.PARAM_SET.unpack(f.data)
                self.values[pid] = value
                if self.hold is None:
                    self.emit(P.CMD_PARAM_VALUE, self._value(pid))
                else:
                    self.hold.append(self._value(pid))
            elif f.cmd == P.CMD_PARAM_GET and P.PARAM_GET.unpack(f.data)[0] != P.PARAM_ID_ALL:
                self.emit(P.CMD_PARAM_VALUE, self._value(P.PARAM_GET.unpack(f.data)[0]))
            else:
                if f.cmd == P.CMD_PARAM_GET:
                    for pid in self.values:
                        if pid not in self.skip:
                            self.emit(P.CMD_PARAM_VALUE, self._value(pid))
                self.emit(P.CMD_ACK, P.ACK.pack(f.cmd, f.seq, self.result))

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
    KP = 0x0104

    def open(self, car, **kw):
        self.events = []
        self.waves = []
        self.link = Link(car, lambda *w: self.waves.append(w), self.events.append, **kw)
        self.addCleanup(self.link.close)
        return self.link

    def of(self, t, **match):
        return [e for e in list(self.events) if e["t"] == t and all(e.get(k) == v for k, v in match.items())]

    def test_retry_after_lost_frame(self):
        car = FakeCar()
        car.drop = 1
        self.open(car).param_set(self.KP, 0.016)
        self.assertTrue(wait_until(lambda: self.of("param")))
        self.assertEqual(car.count(P.CMD_PARAM_SET), 2)
        ev, = self.of("param")
        self.assertEqual(ev["state"], "ok")
        self.assertAlmostEqual(ev["value"], 0.016, places=6)

    def test_gives_up_after_three_tries(self):
        car = FakeCar()
        car.silent = True
        self.open(car).param_set(self.KP, 0.016)
        self.assertTrue(wait_until(lambda: self.of("param")))
        self.assertEqual(car.count(P.CMD_PARAM_SET), 3)
        self.assertEqual(self.of("param")[0]["state"], "fail")

    def test_reply_to_older_write_does_not_finish_newer_one(self):
        """连着改两次，先到的是上一次的回应：它不能把后一次也算成写好了"""
        car = FakeCar()
        car.hold = []
        link = self.open(car)
        link.param_set(self.KP, 0.016)
        link.param_set(self.KP, 0.017)
        car.emit(P.CMD_PARAM_VALUE, car.hold[0])
        self.assertTrue(wait_until(lambda: self.of("param", state="value")))
        self.assertFalse(self.of("param", state="ok"))
        car.emit(P.CMD_PARAM_VALUE, car.hold[1])
        self.assertTrue(wait_until(lambda: self.of("param", state="ok")))
        self.assertAlmostEqual(self.of("param", state="ok")[0]["value"], 0.017, places=6)

    def test_get_all_asks_for_gaps(self):
        """读全部时丢了的逐个补问，车端说没有的才标没有"""
        car = FakeCar({0x0101: 10.0, 0x0102: 0.5})
        car.skip = {0x0102}
        self.open(car, param_ids=[0x0101, 0x0102, 0x0401]).get_all()
        self.assertTrue(wait_until(lambda: self.of("param", id=0x0401)))
        self.assertTrue(wait_until(lambda: self.of("param", id=0x0102)))
        self.assertEqual(self.of("param", id=0x0101)[0]["value"], 10.0)
        self.assertEqual(self.of("param", id=0x0102)[0]["value"], 0.5)
        self.assertEqual(self.of("param", id=0x0401)[0]["state"], "missing")
        self.assertTrue(self.of("ack", what="get_all", ok=True))

    def test_mode_follows_car(self):
        """使能以车端报的为准：应答成功才算使能，心跳说无力就退回，这边没使能车端却在闭环就让它退出"""
        car = FakeCar()
        link = self.open(car)
        car.result = P.STATUS_ERROR
        link.set_mode(P.MODE_IMU)
        self.assertTrue(wait_until(lambda: self.of("ack", what="mode", ok=False)))
        self.assertEqual(link.mode, P.MODE_RELAX)
        self.assertIn("IMU", self.of("ack", what="mode")[0]["reason"])

        car.result, car.state = P.STATUS_OK, P.STATE_NORMAL
        link.set_mode(P.MODE_IMU)
        self.assertTrue(wait_until(lambda: link.mode == P.MODE_IMU))
        time.sleep(0.25)            # 心跳说在闭环，一直保持
        self.assertEqual(link.mode, P.MODE_IMU)

        car.state = P.STATE_RELAX
        self.assertTrue(wait_until(lambda: link.mode == P.MODE_RELAX))
        self.assertTrue([e for e in self.of("car") if "text" in e])

        relax = P.SYS_CTRL.pack(P.SYS_GIMBAL_MODE, P.MODE_RELAX)
        self.assertEqual(car.count(P.CMD_SYS_CTRL, relax), 0)
        car.state = P.STATE_NORMAL
        self.assertTrue(wait_until(lambda: car.count(P.CMD_SYS_CTRL, relax) > 0))

    def test_spin_follows_car(self):
        """小陀螺以车端的应答为准；换模式、急停、心跳说无力，都算停了"""
        car = FakeCar()
        link = self.open(car)
        car.result = P.STATUS_READONLY
        link.set_spin(True)
        self.assertTrue(wait_until(lambda: self.of("ack", what="spin", ok=False)))
        self.assertIn("IMU", self.of("ack", what="spin")[0]["reason"])
        self.assertFalse(link.spin)

        for stop in (lambda: link.set_spin(False), lambda: link.set_mode(P.MODE_ENCODER), link.estop,
                     lambda: setattr(car, "state", P.STATE_RELAX)):
            car.result, car.state = P.STATUS_OK, P.STATE_NORMAL
            link.set_mode(P.MODE_IMU)
            self.assertTrue(wait_until(lambda: link.mode == P.MODE_IMU))
            link.set_spin(True)
            self.assertTrue(wait_until(lambda: link.spin))
            stop()
            self.assertTrue(wait_until(lambda: not link.spin))

    def test_unconfirmed_spin_is_stopped(self):
        """开小陀螺三次都没等到应答：车上可能已经在转，补发停。等重发时换了模式就不再发"""
        on, off = (P.SYS_CTRL.pack(P.SYS_CHASSIS_SPIN, arg) for arg in (1, 0))
        car = FakeCar()
        car.silent = True
        link = self.open(car)
        link.set_spin(True)
        self.assertTrue(wait_until(lambda: self.of("ack", what="spin", on=True, ok=False)))
        self.assertTrue(wait_until(lambda: car.count(P.CMD_SYS_CTRL, off) > 0))
        self.assertEqual(car.count(P.CMD_SYS_CTRL, on), 3)

        link.set_spin(True)
        link.set_mode(P.MODE_ENCODER)
        time.sleep(0.3)
        self.assertEqual(car.count(P.CMD_SYS_CTRL, on), 4)

    def test_estop_cancels_enable_and_reports_lock(self):
        car = FakeCar()
        link = self.open(car)
        car.drop = 1                # 使能的那一帧丢了，正等着重发
        link.set_mode(P.MODE_IMU)
        link.estop()
        self.assertTrue(wait_until(lambda: link.estopped))
        time.sleep(0.3)
        self.assertEqual(car.count(P.CMD_SYS_CTRL), 1)      # 没有重发
        car.emit(P.CMD_CAR_STATUS, P.CAR_STATUS.pack(*([0] * 12)))      # 车端说没锁：以它为准
        self.assertTrue(wait_until(lambda: not link.estopped))

    def test_wave_loss_and_reboot(self):
        car = FakeCar()
        link = self.open(car)
        for first in (100, 110, 120, 140, 151):     # 130 丢了；最后隔 11 ms 是 tick 走快一格，不算丢
            car.emit_wave(first)
        self.assertTrue(wait_until(lambda: len(self.waves) == 25))
        self.assertEqual(self.waves[6], (112, 0, (0.0,) * 8))       # 第二帧的第二个采样
        self.assertAlmostEqual(link.snapshot()["wave_loss"], 100.0 / 6, places=1)
        self.assertEqual(link.snapshot()["wave_hz"], 25)
        self.assertFalse(self.of("log"))
        car.emit_wave(5)
        self.assertTrue(wait_until(lambda: self.of("log")))
        self.assertIn("复位", self.of("log")[0]["text"])

    def test_syncs_when_car_has_no_wave(self):
        """连上就自己开波形、读参数；波形停了（主控复位、心跳断过）再来一遍。车端说没有这一组就不再要"""
        car = FakeCar({0x0101: 10.0})
        start = P.SYS_CTRL.pack(P.SYS_WAVE_START, 1)
        self.open(car, group=1)
        self.assertTrue(wait_until(lambda: car.count(P.CMD_SYS_CTRL, start) == 1 and car.count(P.CMD_PARAM_GET) == 1))
        for i in range(12):         # 有波形就不再要
            car.emit_wave(1000 + 10 * i, 1)
            time.sleep(0.1)
        self.assertEqual(car.count(P.CMD_SYS_CTRL, start), 1)
        self.assertFalse(self.of("ack"))        # 自动做的不报
        car.result = P.STATUS_UNKNOWN_ID
        self.assertTrue(wait_until(lambda: self.of("ack", what="wave", ok=False)))
        n = car.count(P.CMD_SYS_CTRL, start)
        time.sleep(1.2)
        self.assertEqual(car.count(P.CMD_SYS_CTRL, start), n)


class TestSim(unittest.TestCase):
    HEARTBEAT = P.Frame(P.CMD_HEARTBEAT, 0, P.HEARTBEAT.pack(0, P.SRC_PC, 0))

    def test_pid_ki_change_keeps_i_term(self):
        pid = Pid()
        pid.gains(0.01, 0.2, 0.0)
        pid.lim = 1.0
        for _ in range(500):
            pid.calc(10.0, 0.0)
        before = pid.ki * pid.integral
        self.assertGreater(before, 0.5)
        pid.gains(0.01, 0.5, 0.0)
        self.assertAlmostEqual(pid.ki * pid.integral, before, places=9)
        pid.gains(0.01, 0.0, 0.0)
        pid.gains(0.01, 0.3, 0.0)           # 从 0 改上来：积分清零，不会一下顶到限幅
        self.assertEqual(pid.integral, 0.0)

    def _step(self, speed_kp):
        """yaw 在 IMU 模式走 10°，返回（冲过头几度，转速换向几次）"""
        car = SimCar()
        run = lambda n: [car.step((self.HEARTBEAT,)) for _ in range(n)]     # noqa: E731
        run(10)
        self.assertEqual(car.set_param(0x0104, speed_kp), P.STATUS_OK)
        self.assertEqual(car.set_mode(P.MODE_IMU), P.STATUS_OK)
        run(500)
        base = car.hold[0]
        self.assertEqual(car.start_excite(0, P.EXCITE_STEP, 10.0, 0.0, 2000), P.STATUS_OK)
        peak, flips, last = -1e9, 0, 0
        for _ in range(1900):
            run(1)
            _, actual, _, _, rate = car.axes[0].wave(False)[:5]
            peak = max(peak, actual - base)
            sign = (rate > 20) - (rate < -20)
            flips += bool(sign and last and sign != last)
            last = sign or last
        return peak - 10.0, flips

    def test_yaw_config_and_high_gain_stable(self):
        """yaw 速度环的高频反馈是电机转速，和出力在 33 Hz 弹性的同一侧，增益加大也不振（只用 IMU 角速度时 0.06 就振）。
        仿真车的反馈没有延时，真车能加到多大要上车试"""
        for kp in (params.config_values()[0x0104], 0.06):
            overshoot, flips = self._step(kp)
            self.assertLess(overshoot, 2.0)
            self.assertLess(flips, 5)

    def test_transport_end_to_end(self):
        waves, events = [], []
        of = lambda t, **m: [e for e in list(events)                        # noqa: E731
                             if e["t"] == t and all(e.get(k) == v for k, v in m.items())]
        link = Link(SimTransport(), lambda *w: waves.append(w), events.append, [p.pid for p in params.PARAMS], 1)
        self.addCleanup(link.close)
        ids = {p.pid for p in GIMBAL_PARAMS}
        self.assertEqual(len(ids), 31)
        # 连上就自己读全部参数、开波形。底盘、发射、恒温的参数车上没有
        self.assertTrue(wait_until(lambda: {e["id"] for e in of("param", state="value")} == ids
                                   and {e["id"] for e in of("param", state="missing")}
                                   == {p.pid for p in params.PARAMS} - ids))
        link.param_set(0x0205, 0.3)
        self.assertTrue(wait_until(lambda: of("param", id=0x0205, state="ok")))

        link.excite(1, P.EXCITE_STEP, 2.0, 0.0, 500)
        self.assertTrue(wait_until(lambda: of("ack", what="excite", ok=False)))     # 还没使能
        link.set_mode(P.MODE_ENCODER)
        self.assertTrue(wait_until(lambda: link.mode == P.MODE_ENCODER))
        link.excite(1, P.EXCITE_STEP, 2.0, 0.0, 300)
        self.assertTrue(wait_until(lambda: of("ack", what="excite", ok=True)))
        time.sleep(0.5)
        cmd = [w[2][0] for w in waves]
        self.assertAlmostEqual(max(cmd) - cmd[-1], 2.0, places=3)

        link.estop()
        self.assertTrue(wait_until(lambda: of("ack", what="estop", ok=True)))
        self.assertTrue(link.estopped)
        self.assertEqual(link.mode, P.MODE_RELAX)
        link.set_mode(P.MODE_ENCODER)
        self.assertTrue(wait_until(lambda: of("ack", what="mode", ok=False)))       # 锁着不许使能
        link.estop(release=True)
        self.assertTrue(wait_until(lambda: of("ack", what="estop_release", ok=True)))
        time.sleep(0.3)
        self.assertFalse(link.estopped)
        self.assertEqual(link.mode, P.MODE_RELAX)                                   # 解除以后仍然无力

        self.assertTrue(all(w[1] == 1 for w in waves))
        status = link.snapshot()
        self.assertTrue(status["car_alive"])
        self.assertTrue(status["tuner_ok"])
        self.assertGreater(status["wave_hz"], 800 / SimCar.WAVE_PERIOD)     # 丢 0.5%
        self.assertLess(status["wave_loss"], 5.0)


class TestGuard(unittest.TestCase):
    @staticmethod
    def _feed(rate, amps):
        """指令和目标不动，4 ms 一个点喂 1.2 s，限幅 3 A；返回（第几毫秒急停，理由），没急停是 None"""
        guard = Guard()
        for ms in range(0, 1200, 4):
            why = guard.feed(ms, 0, [0.0, 0.0, 0.0, 0.0, rate(ms / 1000), amps, 0.0, 0.0], 3.0)
            if why:
                return ms, why
        return None

    def test_oscillation(self):
        ms, why = self._feed(lambda t: 30 * math.sin(2 * math.pi * 33 * t), 0.5)
        self.assertIn("换向", why)
        self.assertLess(ms, 200)

    def test_current_limit(self):
        self.assertIn("限幅", self._feed(lambda t: 0.0, 3.0)[1])

    def test_quiet(self):
        self.assertIsNone(self._feed(lambda t: 15 * math.sin(2 * math.pi * 33 * t), 1.0))    # 没超过 20°/s
        self.assertIsNone(self._feed(lambda t: 200.0, 1.0))                                  # 一直往一个方向转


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
    def setUp(self):
        from tuner import server
        self.srv, self.hub, _ = server.start(0)
        self.addCleanup(self.srv.server_close)
        self.addCleanup(self.srv.shutdown)
        self.addCleanup(self.hub.close)
        self.s = ws_connect(self.srv.server_address[1])
        self.addCleanup(self.s.close)
        self.waves = []

    def until(self, t, timeout=5.0, **match):
        """一直收到类型是 t、字段对得上的 JSON 消息为止，路上的波形放进 self.waves"""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            op, data = ws_recv(self.s)
            if op == 0x2:
                self.waves.append(data)
                continue
            m = json.loads(data)
            if m["t"] == t and all(m.get(k) == v for k, v in match.items()):
                return m
        self.fail(f"没等到 {t} {match}")

    def test_hello_connect_enable_and_guard(self):
        send = lambda **m: ws_send(self.s, m)       # noqa: E731
        send(t="hello")
        hello = self.until("hello")
        self.assertEqual(len(hello["params"]), len(params.PARAMS))
        self.assertIn("GIMBAL_YAW_SPEED_KP", hello["config"])
        self.until("ports")

        send(t="connect", port="sim", group=0)
        self.assertEqual(self.until("state")["mode"], P.MODE_RELAX)
        self.until("param", id=0x0104)
        self.until("link", car_alive=True)
        self.assertTrue(self.waves)
        kind, group, nch, _, n = struct.unpack_from("<BBBBI", self.waves[-1])
        self.assertEqual((kind, group, nch), (1, 0, 8))
        self.assertEqual(len(self.waves[-1]), 8 + 4 * n + 4 * n * nch)

        send(t="mode", mode=P.MODE_IMU)
        self.assertTrue(self.until("ack", what="mode")["ok"])
        # 限幅压到摩擦以下，云台推不动、电流一直顶在限幅上：振荡保护自己急停，并说出是刚改的哪个参数
        send(t="param", id=0x0301, value=0.3)
        self.until("param", id=0x0301, state="ok")
        send(t="excite", axis=0, kind=P.EXCITE_STEP, amp=10, freq=0, dur=3000)
        self.assertEqual(self.until("guard")["change"]["id"], 0x0301)
        state = self.until("state", estop=True)
        self.assertEqual(state["mode"], P.MODE_RELAX)

    def test_connect_udp(self):
        car = SimTransport()
        self.addCleanup(car.close)
        bridge = FakePiBridge(car)
        self.addCleanup(bridge.close)
        ws_send(self.s, {"t": "connect", "port": "udp", "host": "127.0.0.1", "udpPort": bridge.port, "group": 0})
        self.assertEqual(self.until("state")["port"], "udp")
        self.assertIn("127.0.0.1", self.until("log")["text"])
        self.until("param", id=0x0104)

    def test_closing_last_page_relaxes(self):
        ws_send(self.s, {"t": "connect", "port": "sim", "group": 0})
        self.until("link", car_alive=True)
        ws_send(self.s, {"t": "mode", "mode": P.MODE_IMU})
        self.assertTrue(self.until("ack", what="mode")["ok"])
        car = self.hub.link.t.car
        self.assertEqual(car.gimbal_mode, P.MODE_IMU)
        ws_send(self.s, {"t": "spin", "on": True})
        self.until("state", spin=True)
        self.assertTrue(car.spinning)

        other = ws_connect(self.srv.server_address[1])      # 还有别的页面开着：不动
        self.addCleanup(other.close)
        self.assertTrue(wait_until(lambda: self.hub.client_count() == 2))
        self.s.close()
        self.assertTrue(wait_until(lambda: self.hub.client_count() == 1))
        time.sleep(0.2)
        self.assertEqual(car.gimbal_mode, P.MODE_IMU)

        other.close()
        self.assertTrue(wait_until(lambda: car.gimbal_mode == P.MODE_RELAX and not car.spinning, 1.0))
        self.assertIsNotNone(self.hub.link)                 # 连接还在，刷新完接着用


if __name__ == "__main__":
    unittest.main(verbosity=2)
