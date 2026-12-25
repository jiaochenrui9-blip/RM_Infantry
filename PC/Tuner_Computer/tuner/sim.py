# -*- coding: utf-8 -*-
"""
离线仿真车：在本机扮演“发射端 ESP32 + ESP-NOW + 车载端 ESP32 + C 板”，收发和真车一样的协议字节流，
上位机走的代码路径和连真车时完全相同。

C 板照 Gimbal_test_JM 的固件写：PID 照 Shared/Algorithm/PID.c，云台照 App/gimbal/gimbal.c，
使能、小陀螺、读写参数、激励、波形照 App/tuner/tuner.c，心跳和状态帧照 App/robot_cmd/robot_cmd.c
（tests/test_firmware.py 把同样的帧发给两边，对过回应）。
被控对象是粗估的：两个轴都是“电机侧 — 弹性传动 — 炮头侧”两个惯量加静、动摩擦，pitch 再加重力和机械限位。
pitch 的重力、摩擦、惯量、15 Hz 弹性是车上测的；yaw 的惯量、33 Hz 弹性、摩擦是拿车上的大阶跃波形拟合的
（总惯量 0.034 kg·m²，云台上装着树莓派和充电宝），
弹性的阻尼照实车转动中 33 Hz 晃动衰减的快慢取。趋势像真车，数值不代表真车，只用来演示和测链路。
"""

import math
import random
import threading
import time
from typing import Dict, List, Optional, Tuple

from . import protocol as P
from .params import CALIB, PARAMS, config_values

DT = 0.001
LINK_STATUS_EVERY_MS = 200
LOSS = 0.005                # 两个方向各丢 0.5% 的帧（链路状态帧不丢），演示重发和丢帧统计

KT = 0.81                   # 输出轴力矩常数 N·m/A
D2R = math.pi / 180.0
R2D = 180.0 / math.pi
RATE_LSB = 0.1 * R2D        # 电机反馈的转速一格 0.1 rad/s
ANGLE_LSB = 1e-4 * R2D      # 角度一格 0.0001 rad
HEADING_DEG = -20.0         # 上电时车头的对地角：枪口偏在车头左边 20°，IMU 以那一刻枪口的朝向为 0
SPIN_DPS = 200.0            # 小陀螺，同 Chassis_JM 的 CHASSIS_SPIN_DPS、CHASSIS_WZ_ACCEL_DPS2
SPIN_ACCEL_DPS2 = 720.0
CHASSIS_TAU_MS = 10.0       # yaw 速度环反馈里底盘自转的低通时间常数，同 gimbal.c 的 Gimbal_YawRateFeedback
IMU_GROUP = 4               # IMU 的波形组

GIMBAL_PARAMS = [p for p in PARAMS if p.header == "gimbal_config.h"]    # C 板上能在线改的
RELAX_ONLY = {p.pid for p in GIMBAL_PARAMS if p.lock == CALIB}          # 只许无力时改的：中值、软限位


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


class Pid:
    """Shared/Algorithm/PID.c 的移植"""

    __slots__ = ("kp", "ki", "kd", "lim", "target", "actual", "e0", "e1", "integral", "out", "init")

    def __init__(self) -> None:
        self.kp = self.ki = self.kd = self.lim = self.target = 0.0
        self.reset()

    def reset(self) -> None:
        self.init = False
        self.actual = self.e0 = self.e1 = self.integral = self.out = 0.0

    def gains(self, kp: float, ki: float, kd: float) -> None:
        # 积分存的是误差积分，I 项 = Ki × 积分。改 Ki 时把积分按比例缩放，I 项不跳；
        # 原来 Ki 是 0 时积分照样在攒，直接用会一下顶到限幅，所以清零
        if ki != self.ki:
            self.integral = self.integral * self.ki / ki if ki > 0.0 else 0.0
        self.kp, self.ki, self.kd = kp, ki, kd

    def calc(self, target: float, actual: float) -> float:
        last = self.actual if self.init else actual
        self.e1 = self.e0 if self.init else target - actual
        self.init = True
        self.target, self.actual = target, actual
        self.e0 = target - actual
        lim = self.lim
        p = self.kp * self.e0
        d = -self.kd * (actual - last) / DT
        ic = self.integral + 0.5 * (self.e0 + self.e1) * DT
        i = _clamp(self.ki * ic, -lim, lim)
        if self.ki != 0.0:
            ic = i / self.ki
        oc = p + i + d
        if -lim <= oc <= lim or (oc > lim and self.e0 < 0.0) or (oc < -lim and self.e0 > 0.0):
            self.integral = ic
        self.out = _clamp(p + self.ki * self.integral + d, -lim, lim)
        return self.out


class GimbalAxis:
    """gimbal.c 的 GimbalAxis_t + Gimbal_AxisControl"""

    def __init__(self, base: int, direction: int) -> None:
        self.base = base                # 参数 ID 的基址
        self.direction = direction
        self.angle_pid = Pid()
        self.speed_pid = Pid()
        self.enc = self.rate = 0.0      # 编码器角、电机角速度
        self.target = self.ramp = 0.0   # 斜坡后的目标（本模式的坐标系）、斜坡速度
        self.cmd = 0.0
        self.current = 0.0              # 发给电机的电流，下一个周期才生效

    def read(self, q: float, w: float, zero_shift_rad: float) -> None:
        self.enc = _wrap(round(q * R2D / ANGLE_LSB) * ANGLE_LSB + self.direction * zero_shift_rad * R2D)
        self.rate = round(w * R2D / RATE_LSB) * RATE_LSB

    def control(self, p: Dict[int, float], lo: float, hi: float, inertia: float, fb: float, fb_rate: float) -> float:
        offset = _wrap(fb - self.enc)
        cur = _clamp(_wrap(self.target - offset), lo, hi)
        diff = _clamp(_wrap(self.cmd - offset), lo, hi) - cur
        if hi - lo >= 360.0:
            diff = _wrap(diff)
        step = p[0x0304] * DT
        last = self.ramp
        speed = abs(last) if last * diff > 0.0 else 0.0
        speed = min(speed + step, p[0x0303] / DT, step * (math.sqrt(0.25 + 2.0 * abs(diff) / (step * DT)) - 0.5))
        if speed * DT < abs(diff):
            diff = math.copysign(speed * DT, diff)
        self.ramp = diff / DT
        self.target = _wrap(cur + diff + offset)
        limit = p[0x0302]
        rate_target = self.angle_pid.calc(fb + _wrap(self.target - fb), fb) + p[0x0305] * self.ramp
        self.speed_pid.calc(_clamp(rate_target, -limit, limit), fb_rate)
        return self.speed_pid.out + inertia * (self.ramp - last) / DT * D2R / KT

    def wave(self, relax: bool) -> List[float]:
        if relax:
            return [self.enc, self.enc, self.enc, 0.0, self.rate, 0.0, 0.0, 0.0]
        c = self.cmd
        return [c, c + _wrap(self.angle_pid.actual - c), c + _wrap(self.target - c), self.speed_pid.target,
                self.speed_pid.actual, self.current, self.current - self.speed_pid.out,
                self.speed_pid.ki * self.speed_pid.integral]


class TwoMass:
    """电机侧、炮头侧两个惯量，中间是弹簧 + 阻尼。角度 rad，角速度 rad/s，力矩 N·m；摩擦在电机侧，重力在炮头侧"""

    def __init__(self, jm, jl, f_res, zeta, static, coulomb, viscous=0.0, gravity=0.0, q0_deg=0.0,
                 stops_deg=None) -> None:
        self.jm, self.jl = jm, jl
        j_eff = jm * jl / (jm + jl)
        self.k = (2.0 * math.pi * f_res) ** 2 * j_eff
        self.c = 2.0 * zeta * math.sqrt(self.k * j_eff)
        self.static, self.coulomb, self.viscous, self.gravity = static, coulomb, viscous, gravity
        self.stops = (stops_deg[0] * D2R, stops_deg[1] * D2R) if stops_deg else None
        self.ql = q0_deg * D2R
        self.qm = self.ql + gravity * math.cos(self.ql) / self.k    # 弹簧刚好托住重力
        self.wm = self.wl = 0.0

    def step(self, torque: float, sub: int = 4) -> None:
        h = DT / sub
        for _ in range(sub):
            spring = self.k * (self.qm - self.ql) + self.c * (self.wm - self.wl)
            drive = torque - spring - self.viscous * self.wm
            if self.wm != 0.0 or abs(drive) > self.static:
                w = self.wm + (drive - math.copysign(self.coulomb, self.wm or drive)) / self.jm * h
                self.wm = w if w * self.wm >= 0.0 else 0.0      # 过零先粘住，下一小步再看推不推得动
            self.wl += (spring - self.gravity * math.cos(self.ql)) / self.jl * h
            self.qm += self.wm * h
            self.ql += self.wl * h
            if self.stops and not self.stops[0] <= self.ql <= self.stops[1]:
                self.ql, self.wl = _clamp(self.ql, *self.stops), 0.0


class Chassis:
    """底盘：小陀螺时原地转，别的时候停着。只管车头朝哪"""

    def __init__(self) -> None:
        self.heading = HEADING_DEG      # 车头的对地角，°
        self.wz = 0.0                   # °/s

    def step(self, spin: bool, yaw: TwoMass) -> None:
        dwz = _clamp((SPIN_DPS if spin else 0.0) - self.wz, -SPIN_ACCEL_DPS2 * DT, SPIN_ACCEL_DPS2 * DT)
        self.wz += dwz
        self.heading = _wrap(self.heading + self.wz * DT)
        yaw.wm -= dwz * D2R             # yaw 的角是相对底盘算的：云台有惯性，不跟着底盘加速
        yaw.wl -= dwz * D2R


class SimCar:
    """C 板加云台，1 ms 一个周期。由 SimTransport 在自己的线程里驱动"""

    PC_TIMEOUT_MS = 500
    STATUS_PERIOD_MS = 50
    REPORT_PERIOD = 5
    WAVE_PERIOD = 4
    WAVE_SAMPLES = 5

    def __init__(self) -> None:
        config = config_values()
        self.defaults = {p.pid: 0.5 * (p.lo + p.hi) if config[p.pid] is None else config[p.pid] for p in GIMBAL_PARAMS}
        self.p = dict(self.defaults)
        self.ms = 0
        self.out: List[Tuple[int, bytes]] = []      # 这个周期要发的 (命令码, 数据段)，取走的人清空

        self.estopped = False
        self.mode = P.MODE_RELAX                    # 上位机使能的模式（tuner.c）
        self.gimbal_mode = P.MODE_RELAX             # 云台实际在的模式（gimbal.c），比上面晚半拍
        self.hold = [0.0, 0.0]                      # 停住的角，激励加在它上面
        self.spin = False                           # 小陀螺开着
        self.spinning = False                       # 给底盘的指令是 SPIN
        self.excite: Optional[dict] = None
        self.wave_group: Optional[int] = None
        self.report: Optional[List[int]] = None     # 读全部：还没发的 ID
        self._report_seq = 0
        self._wave: list = []
        self._wave_ms = 0
        self._pc_ms = -self.PC_TIMEOUT_MS - 1
        self._status_ms = 0

        self.axes = (GimbalAxis(0x0100, -1), GimbalAxis(0x0200, 1))
        self.plants = (TwoMass(jm=0.0109, jl=0.0231, f_res=33.0, zeta=0.10, static=0.52 * KT, coulomb=0.49 * KT,
                               viscous=0.0016 * KT * R2D, q0_deg=-HEADING_DEG),
                       TwoMass(jm=0.003, jl=0.006, f_res=15.0, zeta=0.03, static=0.47 * KT, coulomb=0.33 * KT,
                               gravity=0.43 * KT, q0_deg=-5.0, stops_deg=(-17.0, 5.7)))
        self.chassis = Chassis()
        self.temp = config[0x0601] or 0.0           # IMU 一直在目标温度上
        self._apply_gains()

    # ---------------------------------------------------------------- 一个周期

    def step(self, frames=()) -> None:
        """顺序和 robot.c 一样：IMU 先读，编码器到云台那一步才读"""
        self.ms += 1
        yaw, pitch = self.plants
        self.chassis.step(self.spinning, yaw)
        for plant, axis in zip(self.plants, self.axes):     # 电机按上个周期的电流动
            plant.step(axis.current * KT)
        self.imu_yaw = _wrap(yaw.ql * R2D + self.chassis.heading + random.gauss(0.0, 0.003))
        self.imu_yaw_rate = yaw.wl * R2D + self.chassis.wz + random.gauss(0.0, 0.05)
        self.imu_pitch = pitch.ql * R2D + random.gauss(0.0, 0.003)
        self.imu_pitch_rate = pitch.wl * R2D + random.gauss(0.0, 0.05)
        self._robot_cmd(frames)
        self._tuner(frames)
        self._gimbal()
        self._send_wave()

    def _send(self, cmd: int, payload: bytes) -> None:
        self.out.append((cmd, payload))

    def _ack(self, f: P.Frame, result: int) -> None:
        self._send(P.CMD_ACK, P.ACK.pack(f.cmd, f.seq, result))

    # ---------------------------------------------------------------- robot_cmd.c：心跳、急停、状态帧

    def _robot_cmd(self, frames) -> None:
        for f in frames:
            if f.cmd == P.CMD_HEARTBEAT and len(f.data) >= P.HEARTBEAT.size:
                self._pc_ms = self.ms
                state = P.STATE_RELAX if self.gimbal_mode == P.MODE_RELAX else P.STATE_NORMAL
                self._send(P.CMD_HEARTBEAT, P.HEARTBEAT.pack(P.HEARTBEAT.unpack_from(f.data)[0], P.SRC_CAR, state))
            elif f.cmd == P.CMD_ESTOP and f.data:
                self.estopped = f.data[0] != P.ESTOP_RELEASE
                self._ack(f, P.STATUS_OK)
        if self.ms - self._status_ms >= self.STATUS_PERIOD_MS:
            self._status_ms = self.ms
            self._send(P.CMD_CAR_STATUS, P.CAR_STATUS.pack(
                0, P.CAR_FLAG_ESTOP if self.estopped else 0, 0, 0, 0, 0, int(_wrap(self.imu_yaw - self.axes[0].enc) * 100),
                int(self.imu_yaw * 100), int(self.axes[1].enc * 100), 0, 0, 0))

    # ---------------------------------------------------------------- tuner.c

    def _tuner(self, frames) -> None:
        for f in frames:
            if f.cmd == P.CMD_PARAM_SET and len(f.data) >= P.PARAM_SET.size:
                self._pc_ms = self.ms
                pid, value = P.PARAM_SET.unpack_from(f.data)
                self._send_param(pid, self.set_param(pid, value))
            elif f.cmd == P.CMD_PARAM_GET and len(f.data) >= P.PARAM_GET.size:
                self._pc_ms = self.ms
                pid, = P.PARAM_GET.unpack_from(f.data)
                if pid == P.PARAM_ID_ALL:
                    self.report, self._report_seq = sorted(self.p), f.seq
                else:
                    self._send_param(pid, P.STATUS_OK if pid in self.p else P.STATUS_UNKNOWN_ID)
            elif f.cmd == P.CMD_STEP_TEST and len(f.data) >= P.STEP_TEST.size:
                self._pc_ms = self.ms
                self._ack(f, self.start_excite(*P.STEP_TEST.unpack_from(f.data)))
            elif f.cmd == P.CMD_SYS_CTRL and len(f.data) >= P.SYS_CTRL.size:
                self._pc_ms = self.ms
                self._ack(f, self._sys_ctrl(*P.SYS_CTRL.unpack_from(f.data)))

        if self.ms - self._pc_ms > self.PC_TIMEOUT_MS:
            self.mode = P.MODE_RELAX
            self.wave_group = self.report = None
        if self.estopped:
            self.mode = P.MODE_RELAX

        if self.report is not None and self.ms % self.REPORT_PERIOD == 0:
            if self.report:
                self._send_param(self.report.pop(0), P.STATUS_OK)
            else:
                self._send(P.CMD_ACK, P.ACK.pack(P.CMD_PARAM_GET, self._report_seq, P.STATUS_OK))
                self.report = None

        if self.mode == P.MODE_RELAX:
            self.excite = None
            self.spin = False
        self.spinning = self.spin and self.gimbal_mode == P.MODE_IMU
        for i, axis in enumerate(self.axes):
            axis.cmd = self.hold[i]
        if self.excite is not None:
            self.axes[self.excite["axis"]].cmd += self._excite_offset()

    def _send_param(self, pid: int, status: int) -> None:
        self._send(P.CMD_PARAM_VALUE, P.PARAM_VALUE.pack(pid, self.p.get(pid, 0.0), status))

    def set_param(self, pid: int, value: float) -> int:
        meta = next((p for p in GIMBAL_PARAMS if p.pid == pid), None)
        if meta is None:
            return P.STATUS_UNKNOWN_ID
        if not P.f32(meta.lo) <= value <= P.f32(meta.hi):
            return P.STATUS_OUT_OF_RANGE
        if pid in RELAX_ONLY and self.gimbal_mode != P.MODE_RELAX:
            return P.STATUS_READONLY
        self.p[pid] = value
        self._apply_gains()
        return P.STATUS_OK

    def _sys_ctrl(self, action: int, arg: int) -> int:
        if action == P.SYS_WAVE_STOP:
            self.wave_group = None
        elif action == P.SYS_WAVE_START:
            if arg >= len(self.axes) and arg != IMU_GROUP:
                return P.STATUS_UNKNOWN_ID
            self.wave_group, self._wave = arg, []
        elif action == P.SYS_RESET_DEFAULT:
            if self.gimbal_mode != P.MODE_RELAX:
                return P.STATUS_READONLY
            self.p.update(self.defaults)
            self._apply_gains()
        elif action == P.SYS_GIMBAL_MODE:
            return self.set_mode(arg)
        elif action == P.SYS_CHASSIS_SPIN:
            if arg > 1:
                return P.STATUS_OUT_OF_RANGE
            if arg and self.mode != P.MODE_IMU:
                return P.STATUS_READONLY
            self.spin = bool(arg)
        else:
            return P.STATUS_ERROR
        return P.STATUS_OK

    def _limits(self, axis: int) -> Tuple[float, float]:
        return (self.p[0x010C], self.p[0x010D]) if axis == 0 else (self.p[0x020A], self.p[0x020B])

    def _yaw_offset(self) -> float:
        """yaw 在当前模式坐标系里的角比编码器角多出来多少"""
        return _wrap(self.imu_yaw - self.axes[0].enc) if self.mode == P.MODE_IMU else 0.0

    def set_mode(self, mode: int) -> int:
        if mode > P.MODE_IMU:
            return P.STATUS_OUT_OF_RANGE
        if mode == self.mode:
            return P.STATUS_OK
        if mode != P.MODE_RELAX and self.estopped:
            return P.STATUS_READONLY
        self.mode = mode
        self.excite = None
        self.spin = False
        if mode != P.MODE_RELAX:
            self.hold = [_clamp(a.enc, *self._limits(i)) for i, a in enumerate(self.axes)]
            self.hold[0] = _wrap(self.hold[0] + self._yaw_offset())
        return P.STATUS_OK

    def start_excite(self, axis: int, kind: int, amp: float, freq: float, dur_ms: int) -> int:
        if kind == P.EXCITE_STOP:
            self.excite = None
            return P.STATUS_OK
        if axis >= len(self.axes):
            return P.STATUS_UNKNOWN_ID
        if self.mode == P.MODE_RELAX:
            return P.STATUS_READONLY
        if (kind > P.EXCITE_SINE or dur_ms > 60000 or not abs(amp) <= 180.0
                or (kind != P.EXCITE_STEP and not 0.0 < freq <= 50.0)):
            return P.STATUS_OUT_OF_RANGE
        lo, hi = self._limits(axis)
        hold = _wrap(self.hold[0] - self._yaw_offset()) if axis == 0 else self.hold[1]
        ends = [hold + amp] if kind == P.EXCITE_STEP else [hold + amp, hold - amp]
        if hi - lo < 360.0 and not all(lo <= e <= hi for e in ends):
            return P.STATUS_OUT_OF_RANGE
        self.excite = {"axis": axis, "kind": kind, "amp": amp, "freq": freq, "t0": self.ms, "dur": dur_ms}
        return P.STATUS_OK

    def _excite_offset(self) -> float:
        e = self.excite
        t = self.ms - e["t0"]
        if t >= e["dur"]:
            self.excite = None
            return 0.0
        phase = t * 0.001 * e["freq"] % 1.0
        if e["kind"] == P.EXCITE_STEP:
            return e["amp"]
        if e["kind"] == P.EXCITE_SQUARE:
            return e["amp"] if phase < 0.5 else -e["amp"]
        return e["amp"] * math.sin(2.0 * math.pi * phase)

    def _imu_wave(self) -> List[float]:
        yaw, pitch = self.axes
        return [self.imu_yaw, yaw.enc, _wrap(self.imu_yaw - yaw.enc), self.imu_pitch, pitch.enc,
                self.imu_yaw_rate, self.imu_pitch_rate, self.temp]

    def _send_wave(self) -> None:
        if self.wave_group is None or self.ms % self.WAVE_PERIOD:
            return
        if not self._wave:
            self._wave_ms = self.ms
        self._wave.append(self._imu_wave() if self.wave_group == IMU_GROUP
                          else self.axes[self.wave_group].wave(self.gimbal_mode == P.MODE_RELAX))
        if len(self._wave) >= self.WAVE_SAMPLES:
            self._send(P.CMD_WAVE_BATCH, P.encode_wave_batch(self._wave_ms, self.wave_group, self.WAVE_PERIOD, self._wave))
            self._wave = []

    # ---------------------------------------------------------------- gimbal.c

    def _apply_gains(self) -> None:
        p = self.p
        for a in self.axes:
            a.angle_pid.gains(p[a.base + 1], p[a.base + 2], p[a.base + 3])
            a.speed_pid.gains(p[a.base + 4], p[a.base + 5], p[a.base + 6])
            a.angle_pid.lim, a.speed_pid.lim = p[0x0302], p[0x0301]

    def _gimbal(self) -> None:
        p, (yaw, pitch) = self.p, self.axes
        for a, plant, pid in zip(self.axes, self.plants, (0x010B, 0x0209)):
            a.read(plant.qm, plant.wm, self.defaults[pid] - p[pid])
        if self.mode != self.gimbal_mode:           # 换模式：目标从现在的角开始
            for a, angle in (yaw, self.imu_yaw if self.mode == P.MODE_IMU else yaw.enc), (pitch, pitch.enc):
                a.angle_pid.reset()
                if self.gimbal_mode == P.MODE_RELAX:
                    a.speed_pid.reset()
                a.target, a.ramp = angle, 0.0
            self.chassis_lp = self.imu_yaw_rate - yaw.rate
            self.gimbal_mode = self.mode
        if self.mode == P.MODE_RELAX:
            yaw.current = pitch.current = 0.0
            return
        fb = (yaw.enc, yaw.rate)
        if self.mode == P.MODE_IMU:         # 低频跟 IMU，高频跟电机转速
            self.chassis_lp += (self.imu_yaw_rate - yaw.rate - self.chassis_lp) / CHASSIS_TAU_MS
            fb = (self.imu_yaw, yaw.rate + self.chassis_lp)
        yaw_a = yaw.control(p, *self._limits(0), p[0x0107], *fb)
        yaw_a += p[0x0108] * _clamp(yaw.rate / p[0x010A], -1.0, 1.0) + p[0x0109] * yaw.rate
        pitch_a = pitch.control(p, *self._limits(1), p[0x0208], pitch.enc, pitch.rate)
        pitch_a += p[0x0207] * math.cos(pitch.enc * D2R) + p[0x020C] * _clamp(pitch.ramp / p[0x020D], -1.0, 1.0)
        yaw.current = _clamp(yaw_a, -p[0x0301], p[0x0301])
        pitch.current = _clamp(pitch_a, -p[0x0301], p[0x0301])


class SimTransport:
    """和 link.SerialTransport 一样的接口：write() 收上位机发来的字节，read() 取车端回的字节"""

    name = "离线仿真"
    is_sim = True

    def __init__(self, car=None) -> None:
        self.car = car or SimCar()      # 测试时换成编到电脑上的真固件
        self._in = bytearray()
        self._out = bytearray()
        self._cv = threading.Condition()
        self._parser = P.StreamParser()
        self._seq = 0
        self._rx_from_pc = 0
        self._tx_to_pc = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="sim-car", daemon=True)
        self._thread.start()

    # ---- 传输接口

    def write(self, data: bytes) -> None:
        with self._cv:
            self._in += data

    def read(self, timeout: float = 0.05) -> bytes:
        with self._cv:
            if not self._out:
                self._cv.wait(timeout)
            data = bytes(self._out)
            self._out.clear()
        return data

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)

    # ---- 空口和车端

    def _send(self, cmd: int, payload: bytes, lossy: bool = True) -> None:
        if lossy and random.random() < LOSS:
            return
        frame = P.pack(cmd, payload, self._seq)
        self._seq = (self._seq + 1) & 0xFF
        self._tx_to_pc += 1
        with self._cv:
            self._out += frame
            self._cv.notify()

    def _run(self) -> None:
        start = time.perf_counter()
        done = 0
        frames: List[P.Frame] = []      # 收到了、等下一个周期处理的
        while not self._stop.is_set():
            with self._cv:
                data = bytes(self._in)
                self._in.clear()
            for f in self._parser.feed(data):
                if random.random() >= LOSS:
                    self._rx_from_pc += 1
                    frames.append(f)
            due = int((time.perf_counter() - start) * 1000.0) - done
            if due > 200:           # 被别的事卡住太久就不追了，免得一口气算几秒
                done += due - 200
                due = 200
            for _ in range(due):
                self.car.step(frames)
                frames = []
                done += 1
                for cmd, payload in self.car.out:
                    self._send(cmd, payload)
                self.car.out.clear()
                if self.car.ms % LINK_STATUS_EVERY_MS == 0:
                    self._send(P.CMD_LINK_STATUS, P.LINK_STATUS.pack(
                        random.randint(-48, -42), 1, 1, 0, self._rx_from_pc & 0xFFFF, 0,
                        self._tx_to_pc & 0xFFFF, 0), lossy=False)
            time.sleep(0.001)
