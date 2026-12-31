# -*- coding: utf-8 -*-
"""
把 C 板 Gimbal_test_JM 真的代码（robot.c 往下，外设那层用 fw/ 里假的）编成动态库，和上位机对打：
参数表和 params.py 对照、每种请求的回应和仿真车对照、控制和波形跟仿真车逐点比、该退出使能的情况、
真的 Link 连着它跑一遍。上位机到板子有两条路，经 ESP32 的串口和经树莓派的 USB，除了和仿真车逐点比的那组，每条路都跑一遍。
要 gcc：环境变量 CC、PATH 里的、CLion 自带的 MinGW，都没有就跳过。
在任意目录运行：python tests/test_firmware.py
"""

import _ctypes
import ctypes
import glob
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]

from test_measure import MeasureCase, Rig, hanging_pitch  # noqa: E402
from test_tuner import wait_until  # noqa: E402
from tuner import params, protocol as P, sim  # noqa: E402
from tuner.link import Link  # noqa: E402

REPO = HERE.parents[2]
PROJECT = REPO / "Gimbal" / "Gimbal_test_JM"
FAKED = {"ins.c", "Attitude.c", "BMI088.c", "IST8310.c", "can_bus.c"}    # fw/fake.c 顶替的
UART_BYTES_PER_MS = 92
USB_PACKET = 64
CMD_ROBOT = 0x0102                      # RM-Link 的控制帧
CHASSIS_SPIN = 3                        # 0x110 的模式，同 chassis_link.h 的 ChassisMode_e
NAN = float("nan")

_build = None                           # 编出来的动态库所在的临时目录


def find_gcc():
    clion = sorted(glob.glob(r"C:\Program Files\JetBrains\CLion*\bin\mingw\bin\gcc.exe"))
    return os.environ.get("CC") or shutil.which("gcc") or (clion[-1] if clion else None)


def setUpModule():
    """源文件和头文件目录从工程的 CMakeLists.txt 里取，固件加了文件这里跟着编"""
    global _build
    gcc = find_gcc()
    if gcc is None:
        raise unittest.SkipTest("没有 gcc")
    cmake = (PROJECT / "CMakeLists.txt").read_text(encoding="utf-8")
    entries = [e.replace("${SHARED_DIR}", (REPO / "Shared").as_posix())
               for e in re.findall(r"^\s+((?:App|\$\{SHARED_DIR\})\S*)\s*$", cmake, re.M)]
    sources = [e for e in entries if e.endswith(".c") and Path(e).name not in FAKED]
    includes = [HERE / "fw"] + [e for e in entries if not e.endswith(".c")] + ["Core/Inc"]
    _build = tempfile.TemporaryDirectory(prefix="rmt_fw_")
    # cc1 要从 PATH 里找同目录的 DLL
    env = dict(os.environ, PATH=os.path.dirname(gcc) + os.pathsep + os.environ["PATH"])
    done = subprocess.run([gcc, "-shared", "-O2", "-std=gnu11", "-Wall", "-Wextra", "-Wno-pointer-to-int-cast",
                           "-static-libgcc", *(f"-I{i}" for i in includes), *sources, str(HERE / "fw" / "fake.c"),
                           "-o", os.path.join(_build.name, "fw.dll")],
                          cwd=PROJECT, env=env, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if done.returncode or done.stderr:
        raise AssertionError(done.stderr)


def tearDownModule():
    if _build:
        _build.cleanup()


class Firmware:
    """真固件接上仿真车那套云台、底盘。接口和 SimCar 一样（step、out、ms、plants），能直接换进 SimTransport。
    固件的状态都是静态变量，所以每上一次电就把动态库另存一份再加载"""

    count = 0

    def __init__(self, link="uart"):
        """link：上位机从哪条路连，"uart"（串口）或 "usb"。用串口时 USB 没插，用 USB 时串口也接着"""
        Firmware.count += 1
        path = os.path.join(_build.name, f"fw{Firmware.count}.dll")
        shutil.copy(os.path.join(_build.name, "fw.dll"), path)
        self.lib = ctypes.CDLL(path)
        self.lib.fw_set_imu.argtypes = [ctypes.c_uint8] + [ctypes.c_float] * 4
        self.lib.fw_set_motor.argtypes = [ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16, ctypes.c_int32, ctypes.c_int16]
        self.lib.fw_get_current.restype = ctypes.c_float
        assert self.lib.fw_init() == 0, "进了 Error_Handler"
        self.link = link
        self.lib.fw_usb_plug(link == "usb")
        self.reading = True                                     # 对面有程序开着 USB 虚拟串口，在取数据
        self.sent = {"uart": bytearray(), "usb": bytearray()}   # 两条路各发出来的全部字节

        config = params.read_config()[0]
        self.wiring = [tuple(config[f"GIMBAL_{axis}_{name}"].value for name in ("CAN_ID", "DIRECTION", "ZERO_RAD"))
                       for axis in ("YAW", "PITCH")]
        self.plants = sim.SimCar().plants
        self.chassis = sim.Chassis()        # 照最近一帧 0x110 的模式转
        self.imu_valid = True
        self.online = [True, True]
        self.fault = [0, 0]
        self.ms = 0
        self.out = []
        self.parser = P.StreamParser()
        self._uart_rx = bytearray()
        self._usb_rx = []                   # 一项是一包
        self._tx = ctypes.create_string_buffer(4096)

    def close(self):
        error = self.lib.fw_get_error()
        _ctypes.FreeLibrary(self.lib._handle)
        assert error == 0, "跑的中途进了 Error_Handler"

    def write(self, link, data):
        """对面往这条路上写一段。USB 上超过 64 B 的分成几包，空的也算一包"""
        if link == "usb":
            self._usb_rx += [data[i:i + USB_PACKET] for i in range(0, len(data) or 1, USB_PACKET)]
        else:
            self._uart_rx += data

    def currents(self):
        """两个电机正在出的电流，正方向和角度一致。桥关着是 0"""
        return [direction * self.lib.fw_get_current(int(node)) for node, direction, _ in self.wiring]

    def frames(self):
        """最近一帧发给底盘板的 0x110、发给发射电机的 0x200"""
        chassis, shoot = ctypes.create_string_buffer(8), ctypes.create_string_buffer(8)
        self.lib.fw_get_frames(chassis, shoot)
        return chassis.raw, shoot.raw

    def step(self, frames=()):
        self.ms += 1
        for f in frames:
            self.write(self.link, P.pack(f.cmd, f.data, f.seq))
        rx = bytes(self._uart_rx[:UART_BYTES_PER_MS])
        del self._uart_rx[:UART_BYTES_PER_MS]
        while self._usb_rx and self.lib.fw_usb_write(self._usb_rx[0], len(self._usb_rx[0])):    # 板子没放行就留着
            del self._usb_rx[0]
        self.chassis.step(self.frames()[0][0] == CHASSIS_SPIN, self.plants[0])
        for i, (node, direction, zero) in enumerate(self.wiring):
            plant = self.plants[i]
            plant.step(self.currents()[i] * sim.KT)
            self.lib.fw_set_motor(int(node), self.online[i], self.fault[i],
                                  round(zero * 1e4) + int(direction) * round(plant.qm * sim.R2D / sim.ANGLE_LSB),
                                  int(direction) * round(plant.wm * sim.R2D / sim.RATE_LSB))
        yaw, pitch = self.plants
        self.lib.fw_set_imu(self.imu_valid, sim._wrap(yaw.ql * sim.R2D + self.chassis.heading),
                            yaw.wl * sim.R2D + self.chassis.wz, pitch.ql * sim.R2D, pitch.wl * sim.R2D)
        self.lib.fw_step(rx, len(rx))
        new = {"uart": ctypes.string_at(self._tx, self.lib.fw_take_tx(self._tx)),
               "usb": ctypes.string_at(self._tx, self.lib.fw_usb_read(self._tx) if self.reading else 0)}
        for link, data in new.items():
            self.sent[link] += data
        self.out += [(f.cmd, f.data) for f in self.parser.feed(new[self.link])]


class Bench:
    """一毫秒一步地开一台车（真固件或仿真车），替上位机发心跳和请求"""

    def __init__(self, car):
        self.car = car
        self.heartbeat = True
        self.seq = 0
        self.got = []           # 车端发回来的全部 (命令码, 数据段)

    def run(self, ms, *requests):
        """走 ms 毫秒，第一毫秒把 requests 里的 (命令码, 数据段) 发过去。返回这段时间收到的"""
        start = len(self.got)
        for i in range(ms):
            send = list(requests) if i == 0 else []
            if self.heartbeat and self.car.ms % 100 == 0:
                send.insert(0, (P.CMD_HEARTBEAT, P.HEARTBEAT.pack(self.car.ms, P.SRC_PC, 0)))
            frames = []
            for cmd, data in send:
                self.seq = (self.seq + 1) & 0xFF
                frames.append(P.Frame(cmd, self.seq, data))
            self.car.step(frames)
            self.got += self.car.out
            self.car.out.clear()
        return self.got[start:]

    def _ask(self, cmd, data, reply):
        """发一个请求，等到它的回应。正好碰上一帧波形在发的话要等 2 ms"""
        return next(d for c, d in self.run(6, (cmd, data)) if c == reply)

    def set(self, pid, value):
        """-> (车上现在的值, 结果码)"""
        return P.PARAM_VALUE.unpack(self._ask(P.CMD_PARAM_SET, P.PARAM_SET.pack(pid, value), P.CMD_PARAM_VALUE))[1:]

    def get(self, pid):
        return P.PARAM_VALUE.unpack(self._ask(P.CMD_PARAM_GET, P.PARAM_GET.pack(pid), P.CMD_PARAM_VALUE))[1:]

    def sys(self, action, arg=0):
        return P.ACK.unpack(self._ask(P.CMD_SYS_CTRL, P.SYS_CTRL.pack(action, arg), P.CMD_ACK))[2]

    def mode(self, mode):
        return self.sys(P.SYS_GIMBAL_MODE, mode)

    def excite(self, axis, kind, amp, freq=0.0, dur=1000):
        return P.ACK.unpack(self._ask(P.CMD_STEP_TEST, P.STEP_TEST.pack(axis, kind, amp, freq, dur), P.CMD_ACK))[2]

    def estop(self, active):
        return P.ACK.unpack(self._ask(P.CMD_ESTOP, P.ESTOP.pack(active, 0), P.CMD_ACK))[2]

    def wave(self, start=0):
        """从第 start 条起收到的波形，[(时刻, 各通道值)]"""
        out = []
        for cmd, data in self.got[start:]:
            if cmd == P.CMD_WAVE_BATCH:
                first, _, period, samples = P.decode_wave_batch(data)
                out += [(first + i * period, s) for i, s in enumerate(samples)]
        return out


def f32_next(v, up):
    """紧挨着 v 的下一个（上一个）单精度数"""
    n = struct.unpack("<i", struct.pack("<f", v))[0]
    if v == 0.0:
        return 1e-45 if up else -1e-45
    return struct.unpack("<f", struct.pack("<i", n + (1 if (v > 0) == up else -1)))[0]


class FirmwareCase(unittest.TestCase):
    link = "uart"

    def fw(self, warm_up=300):
        """上电、电机都在线了的一块板"""
        car = Firmware(self.link)
        self.addCleanup(car.close)
        bench = Bench(car)
        bench.run(warm_up)
        return bench


class TestParams(FirmwareCase):
    def test_read_all_matches_host_table(self):
        """读全部：逐个报出来的就是 params.py 里云台那些，值是 gimbal_config.h 的，报完回 ACK"""
        b = self.fw(301)            # 错开整百毫秒的心跳，下一帧的序号就是 b.seq + 1
        ack = P.CMD_ACK, P.ACK.pack(P.CMD_PARAM_GET, b.seq + 1, P.STATUS_OK)
        got = [(c, d) for c, d in b.run(200, (P.CMD_PARAM_GET, P.PARAM_GET.pack(P.PARAM_ID_ALL)))
               if c in (P.CMD_PARAM_VALUE, P.CMD_ACK)]
        self.assertEqual(got.pop(), ack)
        config = params.config_values()
        want = {p.pid: P.f32(config[p.pid]) for p in sim.GIMBAL_PARAMS}
        self.assertEqual({pid: value for pid, value, status in (P.PARAM_VALUE.unpack(d) for _, d in got)}, want)
        self.assertEqual(len(got), 31)

    def test_ranges_match_host_table(self):
        """范围两边一样：端点能写，过一点点就不行，NaN 也不行；没写成时原来的值不变"""
        b = self.fw()
        for p in sim.GIMBAL_PARAMS:
            lo, hi = P.f32(p.lo), P.f32(p.hi)
            with self.subTest(p.macro):
                self.assertEqual(b.set(p.pid, lo), (lo, P.STATUS_OK))
                self.assertEqual(b.set(p.pid, hi), (hi, P.STATUS_OK))
                for bad in (f32_next(lo, False), f32_next(hi, True), NAN, float("inf")):
                    self.assertEqual(b.set(p.pid, bad), (hi, P.STATUS_OUT_OF_RANGE))
        self.assertEqual(b.sys(P.SYS_RESET_DEFAULT), P.STATUS_OK)
        config = params.config_values()
        for p in sim.GIMBAL_PARAMS:
            self.assertEqual(b.get(p.pid), (P.f32(config[p.pid]), P.STATUS_OK), p.macro)
        self.assertEqual(b.get(0x0401), (0.0, P.STATUS_UNKNOWN_ID))
        self.assertEqual(b.set(0x0401, 1.0), (0.0, P.STATUS_UNKNOWN_ID))

    def test_calibration_only_when_relaxed(self):
        b = self.fw()
        self.assertEqual(b.mode(P.MODE_ENCODER), P.STATUS_OK)
        config = params.config_values()
        for p in sim.GIMBAL_PARAMS:
            value = P.f32(config[p.pid])
            status = P.STATUS_READONLY if p.pid in sim.RELAX_ONLY else P.STATUS_OK
            self.assertEqual(b.set(p.pid, value), (value, status), p.macro)
        self.assertEqual(b.sys(P.SYS_RESET_DEFAULT), P.STATUS_READONLY)

    def test_ki_change_keeps_i_term(self):
        """闭环时改 Ki，速度环 I 项（通道 7）接得上"""
        b = self.fw()
        self.assertEqual(b.sys(P.SYS_WAVE_START, 1), P.STATUS_OK)
        self.assertEqual(b.set(0x0207, 0.2)[1], P.STATUS_OK)        # 重力前馈少给一半，停下来时 I 项得扛着剩下的
        self.assertEqual(b.mode(P.MODE_ENCODER), P.STATUS_OK)
        self.assertEqual(b.excite(1, P.EXCITE_STEP, 2.0, dur=5000), P.STATUS_OK)
        b.run(1000)
        before = b.wave()[-1][1][7]
        self.assertGreater(abs(before), 0.1)
        mark = len(b.got)
        b.set(0x0205, 1.0)
        b.run(20)
        for _, ch in b.wave(mark):
            self.assertAlmostEqual(ch[7], before, delta=0.03)


class Motion:
    """按给定的轨迹动，不管出多大力。两边的反馈完全一样，算出来的就该一样"""

    def __init__(self, center, parts, drift=0.0):
        """parts：[(幅值 °, 频率 Hz)]；drift：炮头（IMU）比电机多转多快，°/s，相当于底盘在转"""
        self.t = 0.0
        self.center, self.parts, self.drift = center * sim.D2R, [(a * sim.D2R, 2 * math.pi * f) for a, f in parts], drift * sim.D2R
        self.step(0.0)

    def step(self, torque):
        self.qm = self.center + sum(a * math.sin(w * self.t) for a, w in self.parts)
        self.wm = sum(a * w * math.cos(w * self.t) for a, w in self.parts)
        self.ql, self.wl = self.qm + self.drift * self.t, self.wm + self.drift
        self.t += sim.DT


class TestAgainstSim(FirmwareCase):
    """同样的请求、同样的反馈喂给真固件和仿真车，发回来的帧要一样：顺序、应答、参数值逐字节比，波形按数值比"""

    # 固件是单精度，仿真车是双精度。角度在 180° 附近一格 1.5e-5°，斜坡算速度、加速度前馈各除一次 0.001 s，
    # 到电流上就有 0.04 A 左右的毛刺（把云台放到 3° 附近只剩 0.005 A）。真差一拍的话是 0.5 A、3 °/s
    TOLERANCE = (0.01, 0.01, 0.01, 0.1, 0.01, 0.08, 0.08, 0.002)

    def compare(self, script, plants, ms):
        got = []
        for car in (Firmware(), sim.SimCar()):
            if isinstance(car, Firmware):
                self.addCleanup(car.close)
            car.plants = plants()
            b = Bench(car)
            with mock.patch("tuner.sim.random.gauss", return_value=0.0):
                for at, request in script:
                    b.run(at - car.ms, )
                    b.run(1, request)
                b.run(ms - car.ms)
            got.append(b.got)
        fw, ref = got
        self.assertLess(abs(len(fw) - len(ref)), 5)         # 固件的要排队从串口出来，末尾几帧还没到
        worst = [0.0] * 8
        for i, ((cmd, a), (want, b)) in enumerate(zip(fw, ref)):
            self.assertEqual(cmd, want, f"第 {i} 帧")
            if cmd == P.CMD_CAR_STATUS:
                self.assertEqual(P.CAR_STATUS.unpack(a)[1], P.CAR_STATUS.unpack(b)[1])      # 上位机只用 flags
            elif cmd == P.CMD_WAVE_BATCH:
                self.assertEqual(a[:P.WAVE_BATCH_HEAD.size], b[:P.WAVE_BATCH_HEAD.size])
                for x, y in zip(P.decode_wave_batch(a)[3], P.decode_wave_batch(b)[3]):
                    worst = [max(w, abs(m - n)) for w, m, n in zip(worst, x, y)]
            else:
                self.assertEqual(a, b, f"第 {i} 帧，0x{cmd:04X}")
        for ch, (w, limit) in enumerate(zip(worst, self.TOLERANCE)):
            self.assertLess(w, limit, f"通道 {ch}，各通道最大差 {worst}")
        return fw

    @staticmethod
    def mode(mode):
        return P.CMD_SYS_CTRL, P.SYS_CTRL.pack(P.SYS_GIMBAL_MODE, mode)

    @staticmethod
    def sys(action, arg=0):
        return P.CMD_SYS_CTRL, P.SYS_CTRL.pack(action, arg)

    @staticmethod
    def excite(*args):
        return P.CMD_STEP_TEST, P.STEP_TEST.pack(*args)

    @staticmethod
    def param(pid, value):
        return P.CMD_PARAM_SET, P.PARAM_SET.pack(pid, value)

    def test_replies(self):
        """每种请求、每种拒绝的理由都过一遍"""
        requests = [
            (P.CMD_PARAM_GET, P.PARAM_GET.pack(0x0104)), (P.CMD_PARAM_GET, P.PARAM_GET.pack(0x0999)),
            self.param(0x0104, 0.02), self.param(0x0104, 0.2), self.param(0x0104, NAN), self.param(0x0601, 40.0),
            self.excite(0, P.EXCITE_STEP, 5.0, 0.0, 100),                                   # 还没使能
            self.mode(3), self.mode(P.MODE_ENCODER), self.mode(P.MODE_ENCODER),
            self.param(0x020B, 5.0), self.param(0x0204, 0.021), self.sys(P.SYS_RESET_DEFAULT),
            self.excite(2, P.EXCITE_STEP, 5.0, 0.0, 100), self.excite(1, 7, 1.0, 1.0, 100),
            self.excite(1, P.EXCITE_STEP, 9.0, 0.0, 100), self.excite(1, P.EXCITE_STEP, -9.0, 0.0, 100),   # 出软限位
            self.excite(1, P.EXCITE_STEP, 2.0, 0.0, 60001), self.excite(1, P.EXCITE_STEP, 2.0, 0.0, 60000),
            self.excite(0, P.EXCITE_STEP, 180.0, 0.0, 10), self.excite(0, P.EXCITE_STEP, 180.1, 0.0, 10),
            self.excite(0, P.EXCITE_STEP, NAN, 0.0, 10), self.excite(0, P.EXCITE_SINE, 1.0, 0.0, 10),
            self.excite(0, P.EXCITE_SINE, 1.0, NAN, 10), self.excite(0, P.EXCITE_SINE, 1.0, 50.1, 10),
            self.excite(1, P.EXCITE_SQUARE, 8.0, 1.0, 10), self.excite(1, P.EXCITE_SQUARE, 2.0, 50.0, 10),
            self.excite(9, P.EXCITE_STOP, 0.0, 0.0, 0),
            self.sys(P.SYS_CHASSIS_SPIN, 1), self.sys(P.SYS_CHASSIS_SPIN, 0),                # 编码器模式不许转
            self.mode(P.MODE_IMU), self.excite(0, P.EXCITE_STEP, 5.0, 0.0, 100),
            self.sys(P.SYS_CHASSIS_SPIN, 1), self.sys(P.SYS_CHASSIS_SPIN, 2), self.sys(P.SYS_CHASSIS_SPIN, 0),
            self.mode(P.MODE_RELAX), self.sys(P.SYS_CHASSIS_SPIN, 1),
            self.param(0x020B, 5.0), self.param(0x010B, 0.1),
            self.sys(P.SYS_WAVE_START, 2), self.sys(P.SYS_WAVE_START, 5), self.sys(P.SYS_WAVE_START, 4),
            self.sys(P.SYS_WAVE_START, 1), self.sys(P.SYS_WAVE_STOP),
            self.sys(P.SYS_SAVE_FLASH), self.sys(4), self.sys(99),
            (P.CMD_ESTOP, P.ESTOP.pack(1, 0)), self.mode(P.MODE_IMU), (P.CMD_ESTOP, P.ESTOP.pack(0, 0)),
            self.mode(P.MODE_IMU), self.mode(P.MODE_RELAX),
            self.sys(P.SYS_RESET_DEFAULT), (P.CMD_PARAM_GET, P.PARAM_GET.pack(P.PARAM_ID_ALL)),
            (P.CMD_PARAM_SET, b"\x01\x01\x00"),          # 短了，不理
        ]
        script = [(250 + 7 * i, r) for i, r in enumerate(requests)]
        fw = self.compare(script, lambda: (Motion(20.0, []), Motion(-5.0, [])), 900)
        results = {P.ACK.unpack(d)[2] for c, d in fw if c == P.CMD_ACK}
        self.assertEqual(results, {0, 1, 2, 3, 4})
        asked = sum(r[0] in (P.CMD_PARAM_SET, P.CMD_PARAM_GET) for r in requests) - 2       # 去掉读全部、短的那帧
        self.assertEqual(sum(c == P.CMD_PARAM_VALUE for c, _ in fw), asked + 31)

    def test_control_and_wave(self):
        """一直在动的云台上切模式、发各种激励、在线改参数，8 个通道逐点一样"""
        for group, axis in (0, 0), (1, 1), (sim.IMU_GROUP, 0):
            with self.subTest(group=group):
                self.compare([
                    (200, self.sys(P.SYS_WAVE_START, group)),
                    (300, self.mode(P.MODE_ENCODER)),
                    (500, self.excite(axis, P.EXCITE_STEP, 4.0, 0.0, 300)),
                    (700, self.param(0x0105, 0.3)), (710, self.param(0x0205, 0.5)),
                    (900, self.mode(P.MODE_IMU)),
                    (1000, self.excite(axis, P.EXCITE_SINE, 2.0, 3.0, 700)),
                    (1300, self.param(0x0109, 0.002)), (1310, self.param(0x0108, 0.05)), (1320, self.param(0x020C, 0.3)),
                    (1330, self.param(0x0208, 0.01)), (1340, self.param(0x0301, 0.8)), (1350, self.param(0x0302, 60.0)),
                    (1400, self.param(0x0303, 0.02)), (1410, self.param(0x0304, 600.0)), (1420, self.param(0x0305, 0.5)),
                    (1430, self.param(0x0103, 0.05)), (1440, self.param(0x0206, 0.0004)), (1450, self.param(0x0202, 2.0)),
                    (1800, self.excite(axis, P.EXCITE_SQUARE, 3.0, 2.0, 5000)),
                    (2300, self.mode(P.MODE_RELAX)),
                    (2400, self.mode(P.MODE_IMU)),
                ], lambda: (Motion(170.0, [(3.0, 0.7), (0.4, 6.0)], drift=25.0), Motion(-5.0, [(2.0, 0.5), (0.2, 7.0)])), 2700)


class TestSafety(FirmwareCase):
    def enabled(self, mode=P.MODE_IMU):
        b = self.fw()
        self.assertEqual(b.sys(P.SYS_WAVE_START, 0), P.STATUS_OK)
        self.assertEqual(b.mode(mode), P.STATUS_OK)
        b.run(200)
        self.assertNotEqual(b.car.currents()[1], 0.0)       # pitch 扛着重力
        return b

    def assertRelaxed(self, b):
        self.assertEqual(b.car.currents(), [0.0, 0.0])
        states = [P.HEARTBEAT.unpack(d)[2] for c, d in b.run(210) if c == P.CMD_HEARTBEAT]
        self.assertEqual(set(states), {P.STATE_RELAX})
        self.assertEqual(b.car.currents(), [0.0, 0.0])      # 条件恢复了也不自己使能

    def test_no_jump_when_enabled(self):
        """使能那一下目标就是当前角：yaw 不动，pitch 停在原处"""
        b = self.fw()
        b.sys(P.SYS_WAVE_START, 0)
        start = b.car.plants[0].ql, b.car.plants[1].ql
        self.assertEqual(b.mode(P.MODE_IMU), P.STATUS_OK)
        b.run(500)
        moved = [abs(p.ql - q) * sim.R2D for p, q in zip(b.car.plants, start)]
        self.assertLess(moved[0], 0.1)
        self.assertLess(moved[1], 0.5)

    def test_excite_moves_gimbal(self):
        b = self.enabled()
        start = b.car.plants[0].ql
        self.assertEqual(b.excite(0, P.EXCITE_STEP, 10.0, dur=600), P.STATUS_OK)
        b.run(500)
        # 仿真车低速时摩擦也按 0.49 A 算，斜坡走完会卡在差 0.2° 多的地方，等 I 项慢慢推
        self.assertAlmostEqual((b.car.plants[0].ql - start) * sim.R2D, 10.0, delta=0.3)
        b.run(900)
        self.assertAlmostEqual((b.car.plants[0].ql - start) * sim.R2D, 0.0, delta=0.3)

    def test_heartbeat_lost(self):
        b = self.enabled()
        b.heartbeat = False
        b.run(400)
        self.assertNotEqual(b.car.currents()[1], 0.0)
        b.run(200)
        self.assertEqual(b.car.currents(), [0.0, 0.0])
        self.assertFalse([1 for c, _ in b.run(100) if c == P.CMD_WAVE_BATCH])       # 波形也停了
        b.heartbeat = True
        self.assertRelaxed(b)

    def test_rm_link_takes_over(self):
        """RM-Link 一来控制帧，调参就退出，云台听它的"""
        def control(flags, mode):
            return CMD_ROBOT, struct.pack("<BBhhhhhBBH", mode, flags, 0, 0, 0, 0, 0, 0, 0, 0)
        b = self.enabled()
        b.run(5, control(0, 0))
        self.assertEqual(b.car.currents(), [0.0, 0.0])
        self.assertEqual(b.mode(P.MODE_IMU), P.STATUS_READONLY)
        b.run(20, control(1, 1))                                    # RM-Link 自己使能
        self.assertNotEqual(b.car.currents()[1], 0.0)
        self.assertEqual(b.excite(0, P.EXCITE_STEP, 5.0), P.STATUS_READONLY)
        b.run(150)                                                  # 控制帧停了 100 ms 以上
        self.assertRelaxed(b)
        self.assertEqual(b.mode(P.MODE_IMU), P.STATUS_OK)

    def test_motor_offline_or_fault(self):
        for axis in (0, 1):
            for name, bad, good in (("online", False, True), ("fault", 1, 0)):
                with self.subTest(axis=axis, what=name):
                    b = self.enabled(P.MODE_ENCODER)
                    getattr(b.car, name)[axis] = bad
                    b.run(220)
                    self.assertEqual(b.mode(P.MODE_ENCODER), P.STATUS_ERROR)
                    getattr(b.car, name)[axis] = good
                    b.run(220)
                    self.assertRelaxed(b)
                    self.assertEqual(b.mode(P.MODE_ENCODER), P.STATUS_OK)

    def test_imu_lost(self):
        b = self.enabled(P.MODE_IMU)
        b.car.imu_valid = False
        b.run(3)
        self.assertEqual(b.mode(P.MODE_IMU), P.STATUS_ERROR)
        self.assertRelaxed(b)
        self.assertEqual(b.mode(P.MODE_ENCODER), P.STATUS_OK)       # 编码器模式不用 IMU
        b.run(200)
        self.assertNotEqual(b.car.currents()[1], 0.0)

    def test_estop(self):
        b = self.enabled()
        b.excite(0, P.EXCITE_SINE, 5.0, 1.0, 10000)
        self.assertEqual(b.estop(P.ESTOP_ENTER), P.STATUS_OK)
        self.assertRelaxed(b)
        self.assertEqual(b.mode(P.MODE_IMU), P.STATUS_READONLY)
        self.assertEqual(b.estop(P.ESTOP_RELEASE), P.STATUS_OK)
        self.assertRelaxed(b)
        self.assertEqual(b.mode(P.MODE_IMU), P.STATUS_OK)
        mark = len(b.got)
        b.run(300)
        self.assertLess(max(abs(ch[4]) for _, ch in b.wave(mark)), 5.0)      # 急停前的激励不接着发

    def test_chassis_and_shoot_stay_relaxed(self):
        """没开小陀螺，云台怎么动底盘、发射都无力"""
        b = self.enabled()
        b.excite(0, P.EXCITE_SINE, 5.0, 1.0, 10000)
        for _ in range(500):
            b.run(1)
            chassis, shoot = b.car.frames()
            self.assertEqual(chassis[:6], bytes(6))                 # mode RELAX，vx、vy 是 0
            self.assertEqual(shoot, bytes(8))

    def spinning(self):
        b = self.enabled()
        self.assertEqual(b.sys(P.SYS_CHASSIS_SPIN, 1), P.STATUS_OK)
        b.run(20)
        self.assertEqual(b.car.frames(), (bytes((CHASSIS_SPIN,)) + bytes(5) + b.car.frames()[0][6:], bytes(8)))    # 平移 0，发射无力
        return b

    def test_spin_holds_ground_angle(self):
        """小陀螺：底盘转起来，枪口对地不动；转着也能发激励；停了云台还在 IMU 模式"""
        b = self.spinning()
        b.run(1000)
        self.assertAlmostEqual(b.car.chassis.wz, sim.SPIN_DPS)
        mark, start = len(b.got), b.car.plants[0].qm
        b.run(2000)
        self.assertAlmostEqual((b.car.plants[0].qm - start) * sim.R2D, -400.0, delta=2.0)     # 电机反着转出底盘的转速
        self.assertLess(max(abs(ch[1] - ch[0]) for _, ch in b.wave(mark)), 0.5)
        self.assertEqual(b.excite(0, P.EXCITE_STEP, 10.0, dur=600), P.STATUS_OK)
        b.run(500)
        self.assertAlmostEqual(b.wave()[-1][1][1] - b.wave(mark)[0][1][0], 10.0, delta=0.5)
        self.assertEqual(b.sys(P.SYS_CHASSIS_SPIN, 0), P.STATUS_OK)
        b.run(600)
        self.assertEqual(b.car.frames()[0][0], 0)
        self.assertAlmostEqual(b.car.chassis.wz, 0.0)
        self.assertNotEqual(b.car.currents()[1], 0.0)

    def test_spin_needs_imu_mode(self):
        b = self.fw()
        self.assertEqual(b.sys(P.SYS_CHASSIS_SPIN, 1), P.STATUS_READONLY)
        self.assertEqual(b.mode(P.MODE_ENCODER), P.STATUS_OK)
        self.assertEqual(b.sys(P.SYS_CHASSIS_SPIN, 1), P.STATUS_READONLY)
        b.run(100)
        self.assertEqual(b.car.frames()[0][0], 0)

    def test_spin_stops_with_gimbal(self):
        """云台一退出 IMU 闭环，底盘 10 ms（0x110 的周期）里就停；重新使能也不接着转"""
        def rm_link(b):
            b.run(1, (CMD_ROBOT, struct.pack("<BBhhhhhBBH", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))

        def no_heartbeat(b):
            b.heartbeat = False
            b.run(605)
            b.heartbeat = True

        ways = {
            "无力": lambda b: b.mode(P.MODE_RELAX),
            "换编码器模式": lambda b: b.mode(P.MODE_ENCODER),
            "一毫秒里又切回来": lambda b: b.run(1, TestAgainstSim.mode(P.MODE_RELAX), TestAgainstSim.mode(P.MODE_IMU)),
            "急停": lambda b: b.estop(P.ESTOP_ENTER),
            "心跳断": no_heartbeat,
            "RM-Link 来了": rm_link,
            "IMU 失效": lambda b: setattr(b.car, "imu_valid", False),
            "yaw 掉线": lambda b: b.car.online.__setitem__(0, False),
        }
        for name, stop in ways.items():
            with self.subTest(name):
                b = self.spinning()
                stop(b)
                b.run(120 if "掉线" in name else 15)         # 电机 100 ms 没反馈才算掉线
                self.assertEqual(b.car.frames()[0][0], 0)
                b.car.imu_valid, b.car.online[0] = True, True
                b.estop(P.ESTOP_RELEASE)
                b.run(300)
                self.assertEqual(b.mode(P.MODE_IMU), P.STATUS_OK)
                b.run(100)
                self.assertEqual(b.car.frames()[0][0], 0)


class TestWave(FirmwareCase):
    def test_rate_and_no_loss_while_reading_all(self):
        """一边发波形一边读全部参数：帧一个不丢、一个不坏，波形点间隔均匀"""
        b = self.fw()
        self.assertEqual(b.sys(P.SYS_WAVE_START, 1), P.STATUS_OK)
        mark = len(b.got)
        b.run(1000, (P.CMD_PARAM_GET, P.PARAM_GET.pack(P.PARAM_ID_ALL)))
        stamps = [t for t, _ in b.wave(mark)]
        self.assertGreaterEqual(len(stamps), 980 // sim.SimCar.WAVE_PERIOD)
        self.assertEqual({y - x for x, y in zip(stamps, stamps[1:])}, {sim.SimCar.WAVE_PERIOD})
        self.assertEqual(sum(c == P.CMD_PARAM_VALUE for c, _ in b.got[mark:]), 31)
        self.assertEqual(b.car.parser.errors, 0)


class TestLink(FirmwareCase):
    def test_real_link_against_real_firmware(self):
        """上位机真的收发代码接真固件，按真的时间跑：连上、读参数、改参数、使能、阶跃、急停、主控复位"""
        waves, events = [], []
        of = lambda t, **m: [e for e in list(events)                        # noqa: E731
                             if e["t"] == t and all(e.get(k) == v for k, v in m.items())]
        car = self.fw(3000).car         # 开机有一会儿了，后面复位时时间戳才会倒退
        rebooted = self.fw(0).car       # 在 link 前面建：收尾倒着来，要先停掉 link 的线程再卸动态库
        transport = sim.SimTransport(car)
        link = Link(transport, lambda *w: waves.append(w), events.append, [p.pid for p in params.PARAMS], 0)
        self.addCleanup(link.close)
        ids = {p.pid for p in sim.GIMBAL_PARAMS}
        self.assertTrue(wait_until(lambda: {e["id"] for e in of("param", state="value")} == ids
                                   and len({e["id"] for e in of("param", state="missing")}) == len(params.PARAMS) - 31))
        link.param_set(0x0104, 0.016)
        self.assertTrue(wait_until(lambda: of("param", id=0x0104, state="ok")))
        link.set_mode(P.MODE_IMU)
        self.assertTrue(wait_until(lambda: link.mode == P.MODE_IMU))
        link.excite(0, P.EXCITE_STEP, 10.0, 0.0, 400)
        self.assertTrue(wait_until(lambda: of("ack", what="excite", ok=True)))
        time.sleep(0.3)
        self.assertAlmostEqual(waves[-1][2][1] - waves[0][2][1] + 20.0, 10.0, delta=0.5)    # 无力时给的是编码器角 20°
        self.assertTrue(wait_until(lambda: link.snapshot()["wave_hz"] > 900 / sim.SimCar.WAVE_PERIOD))

        link.estop()
        self.assertTrue(wait_until(lambda: link.estopped and link.mode == P.MODE_RELAX))
        link.estop(release=True)
        self.assertTrue(wait_until(lambda: of("ack", what="estop_release", ok=True)))
        self.assertEqual(car.currents(), [0.0, 0.0])

        self.assertEqual(car.parser.errors, 0)
        events.clear()
        transport.car = rebooted
        self.assertTrue(wait_until(lambda: [e for e in of("log") if "复位" in e["text"]], 3.0))    # 波形停了 1 s，自己又去开
        self.assertTrue(wait_until(lambda: of("param", id=0x0104, state="value")))
        self.assertAlmostEqual(of("param", id=0x0104)[-1]["value"], params.config_values()[0x0104], places=6)


class TestMeasure(MeasureCase, FirmwareCase):
    """上位机的「测惯量 / 重力」接真固件，pitch 垂在软限位下面"""

    def hanging(self):
        car = self.fw(3000).car
        car.plants = (car.plants[0], hanging_pitch())
        return car

    def test_pitch_below_limit(self):
        """两个轴：挪到中间（经 IMU 模式重新锁停住角），打方波录波，挪回去，回到无力"""
        rig = Rig(self, self.hanging())
        rig.send(t="measure", axes=["pitch", "yaw"])
        m = rig.done()
        self.assertEqual(m["state"], "done", m["text"])
        self.assertAlmostEqual(m["results"]["yaw"]["J"], 0.034, delta=0.002)
        self.assertAlmostEqual(m["results"]["pitch"]["gravity"], 0.43, delta=0.04)
        self.assertAlmostEqual(m["results"]["pitch"]["J"], 0.0098, delta=0.001)
        self.assertEqual([e[:2] for e in rig.excites],
                         [(0, P.EXCITE_STOP), (1, P.EXCITE_STEP), (1, P.EXCITE_SQUARE), (0, P.EXCITE_SQUARE),
                          (0, P.EXCITE_STOP), (1, P.EXCITE_STEP)])
        self.assertAlmostEqual(rig.excites[1][2], -5.6 + 13.9, delta=0.2)   # 停住角锁在下限，挪到中间
        self.assertAlmostEqual(rig.excites[-1][2], -13.8 + 5.6, delta=1.0)  # 挪回下限上面一点
        self.assertEqual(rig.car.currents(), [0.0, 0.0])

    def test_without_imu_and_motor_lost(self):
        """IMU 没好时经过无力重新锁停住角；录波时电机掉线，中止、不再发"""
        car = self.hanging()
        car.imu_valid = False
        rig = Rig(self, car)
        rig.send(t="measure", axes=["pitch"])
        rig.wait_text("录 pitch")
        car.online[0] = False
        m = rig.done(5.0)
        self.assertEqual(m["state"], "failed")
        self.assertIn("无力", m["text"])
        sent = len(rig.excites)
        time.sleep(0.3)
        self.assertEqual(len(rig.excites), sent)


class TestParamsUsb(TestParams):
    link = "usb"


class TestSafetyUsb(TestSafety):
    link = "usb"


class TestWaveUsb(TestWave):
    link = "usb"


class TestLinkUsb(TestLink):
    link = "usb"


class TestUsb(FirmwareCase):
    """USB 那条路自己的事"""

    link = "usb"

    def test_both_links_send_the_same(self):
        b = self.fw()
        b.sys(P.SYS_WAVE_START, 0)
        b.run(500, (P.CMD_PARAM_GET, P.PARAM_GET.pack(P.PARAM_ID_ALL)))
        uart, usb = b.car.sent["uart"], b.car.sent["usb"]
        self.assertGreater(len(uart), 25 * 177)
        self.assertEqual(uart, usb[:len(uart)])                     # 串口慢，末尾的还没发完
        self.assertLess(len(usb) - len(uart), 512)

    def test_links_do_not_mix(self):
        """串口上一帧急停收到一半，USB 来了一帧心跳：两帧都要认"""
        b = self.fw(301)
        b.heartbeat = False
        estop = P.pack(P.CMD_ESTOP, P.ESTOP.pack(P.ESTOP_ENTER, 0), 7)
        mark = len(b.got)
        b.car.write("uart", estop[:6])
        b.run(1)
        b.car.write("usb", P.pack(P.CMD_HEARTBEAT, P.HEARTBEAT.pack(12345, P.SRC_PC, 0), 8))
        b.run(1)
        b.car.write("uart", estop[6:])
        b.run(3)
        got = b.got[mark:]
        self.assertEqual([P.HEARTBEAT.unpack(d)[0] for c, d in got if c == P.CMD_HEARTBEAT], [12345])
        self.assertIn((P.CMD_ACK, P.ACK.pack(P.CMD_ESTOP, 7, P.STATUS_OK)), got)

    def test_nobody_reading(self):
        """树莓派上没有程序开着串口：板子照常控制，串口那路一帧不少；再打开时没有坏帧，接着就是新的"""
        b = self.fw()
        b.sys(P.SYS_WAVE_START, 0)
        self.assertEqual(b.mode(P.MODE_ENCODER), P.STATUS_OK)
        b.run(100)
        b.car.reading = False
        before = len(b.car.sent["uart"])
        b.run(3000)
        self.assertNotEqual(b.car.currents()[1], 0.0)
        waves = [f for f in P.StreamParser().feed(bytes(b.car.sent["uart"][before:])) if f.cmd == P.CMD_WAVE_BATCH]
        self.assertGreaterEqual(len(waves), 3000 // (sim.SimCar.WAVE_PERIOD * 5) - 2)

        b.car.reading = True
        mark = len(b.got)
        b.run(100)
        stamps = [t for t, _ in b.wave(mark)]
        self.assertGreater(b.car.ms - stamps[0], 2900)              # 先收到的是攒下的旧数据，最多两块 512 B
        self.assertLess(sum(b.car.ms - t > 200 for t in stamps), 5 * 6)
        self.assertLess(b.car.ms - stamps[-1], 30)
        self.assertEqual(b.car.parser.errors, 0)

    def test_replug(self):
        """拔的时候正好收到一包还没处理、又有一段在发：插回来两个方向都通"""
        b = self.fw()
        b.sys(P.SYS_WAVE_START, 0)
        for _ in range(3):
            b.car.reading = False
            b.run(40)
            packet = P.pack(P.CMD_HEARTBEAT, P.HEARTBEAT.pack(0, P.SRC_PC, 0), 0)
            self.assertEqual(b.car.lib.fw_usb_write(packet, len(packet)), 1)
            b.car.lib.fw_usb_plug(False)
            b.car.reading = True
            b.heartbeat = False
            b.run(1000)
            b.car.lib.fw_usb_plug(True)
            b.heartbeat = True
            b.run(200)
            self.assertEqual(b.get(0x0104), (P.f32(params.config_values()[0x0104]), P.STATUS_OK))
        self.assertEqual(b.car.parser.errors, 0)

    def test_burst(self):
        """一下来一大批读参数：板子一个周期收一包，后面的在对面排队，一个不丢。一帧跨两包的也行"""
        b = self.fw(301)
        gets = [P.PARAM_GET.pack(p.pid) for p in sim.GIMBAL_PARAMS]
        got = b.run(90, *[(P.CMD_PARAM_GET, d) for d in gets])
        self.assertEqual([d[:2] for c, d in got if c == P.CMD_PARAM_VALUE], gets)
        b.car.write("usb", b"".join(P.pack(P.CMD_PARAM_GET, d, 0) for d in gets))
        got = b.run(90)
        self.assertEqual([d[:2] for c, d in got if c == P.CMD_PARAM_VALUE], gets)

    def test_empty_packet(self):
        b = self.fw()
        b.car.write("usb", b"")
        b.run(1)
        self.assertEqual(b.get(0x0104)[1], P.STATUS_OK)


if __name__ == "__main__":
    unittest.main(verbosity=2)
