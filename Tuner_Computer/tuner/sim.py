# -*- coding: utf-8 -*-
"""
离线仿真车：在本机扮演“发射端 ESP32 + ESP-NOW + 车载端 ESP32 + STM32”，收发和真车一样的协议字节流，
上位机走的代码路径和连真车时完全相同。

控制律照搬固件：PID 照 Shared/Algorithm/PID.c（存误差积分、输出时乘 Ki、条件积分抗饱和），
云台照 gimbal.c 的 IMU 模式（限位 → 梯形斜坡 → 角度环 + 速度前馈 → 速度环 + 加速度前馈，再加摩擦、重力前馈），
底盘、发射照电机层的速度环（I 项限 ±1000），恒温照 ins.c（100 ms 一次，输出和 I 项限在 0~1）。
被控对象是粗估的：yaw 是“电机—软连接—炮头”两个惯量（共振约 6.5 Hz），pitch 再加四连杆间隙和重力，
底盘、发射是单惯量电机加摩擦。所以趋势像真车（速度环 Kp 加大会振），具体数值不代表真车，只用来演示和测链路。
"""

import math
import random
import threading
import time
from typing import Dict, List, Optional

from . import protocol as P
from .params import PARAMS, PARAMS_BY_ID, config_values

DT = 0.001
WAVE_EVERY_MS = 2           # 500 Hz 回传波形
LINK_STATUS_EVERY_MS = 200
LOSS = 0.005                # 两个方向各丢 0.5% 的帧（链路状态帧不丢），演示重发和丢帧统计

KT = 0.67                   # RS05 力矩常数 N·m/A
D2R = math.pi / 180.0
R2D = 180.0 / math.pi
M3508_RATIO = 3591.0 / 187.0
RPM_PER_RADS = 60.0 / (2.0 * math.pi)

# 仿真里起作用的参数；其余（跟随、小陀螺、加速度限制、就绪、退弹、卡弹）只是存着、能读写
MODELED = {
    0x0101, 0x0102, 0x0103, 0x0104, 0x0105, 0x0106, 0x0107, 0x0108, 0x0109, 0x010A, 0x010C, 0x010D,
    0x0201, 0x0202, 0x0203, 0x0204, 0x0205, 0x0206, 0x0207, 0x0208, 0x020A, 0x020B,
    0x0301, 0x0302, 0x0303, 0x0304, 0x0305, 0x0601, 0x0602, 0x0603,
    0x0401, 0x0402, 0x0403, 0x0404, 0x0405, 0x040B, 0x040C,
    0x0501, 0x0502, 0x0503, 0x0504, 0x0507, 0x0508, 0x0509, 0x050E,
}


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


class Pid:
    """Shared/Algorithm/PID.c 的逐行移植"""

    __slots__ = ("kp", "ki", "kd", "omin", "omax", "imin", "imax", "last", "e0", "e1", "integral", "init")

    def __init__(self) -> None:
        self.kp = self.ki = self.kd = 0.0
        self.omin = self.omax = self.imin = self.imax = 0.0
        self.reset()

    def reset(self) -> None:
        self.init = False
        self.last = self.e0 = self.e1 = self.integral = 0.0

    def gains(self, kp: float, ki: float, kd: float) -> None:
        # 积分存的是误差积分，I 项 = Ki × 积分。改 Ki 时把积分按比例缩放，I 项不跳；
        # 原来 Ki 是 0 时积分照样在攒，直接用会一下顶到限幅，所以清零
        if ki != self.ki:
            self.integral = self.integral * self.ki / ki if (ki != 0.0 and self.ki != 0.0) else 0.0
        self.kp, self.ki, self.kd = kp, ki, kd

    def limits(self, out_lim: float, i_lim: float, out_min: Optional[float] = None,
               i_min: Optional[float] = None) -> None:
        self.omax, self.imax = out_lim, i_lim
        self.omin = -out_lim if out_min is None else out_min
        self.imin = -i_lim if i_min is None else i_min

    def calc(self, target: float, actual: float, dt: float) -> float:
        if not self.init:
            self.last = actual
            self.e0 = self.e1 = target - actual
            self.init = True
        self.e1 = self.e0
        self.e0 = target - actual
        p = self.kp * self.e0
        d = -self.kd * (actual - self.last) / dt
        ic = self.integral + 0.5 * (self.e0 + self.e1) * dt
        i = self.ki * ic
        if i > self.imax:
            i = self.imax
            if self.ki != 0.0:
                ic = i / self.ki
        elif i < self.imin:
            i = self.imin
            if self.ki != 0.0:
                ic = i / self.ki
        oc = p + i + d
        if (self.omin <= oc <= self.omax) or (oc > self.omax and self.e0 < 0.0) or (oc < self.omin and self.e0 > 0.0):
            self.integral = ic
        self.last = actual
        return _clamp(p + self.ki * self.integral + d, self.omin, self.omax)


class GimbalAxis:
    """gimbal.c 的 GimbalAxis_t + Gimbal_AxisControl"""

    def __init__(self) -> None:
        self.target = 0.0       # 斜坡后的目标（IMU 系）
        self.ramp = 0.0         # 斜坡速度 °/s
        self.angle_pid = Pid()
        self.speed_pid = Pid()
        self.speed_target = 0.0
        self.acc_ff = 0.0

    def control(self, cmd: float, fb_deg: float, fb_dps: float, enc_deg: float, p: dict) -> float:
        offset = _wrap(fb_deg - enc_deg)
        cur = _clamp(_wrap(self.target - offset), p["min"], p["max"])
        goal = _clamp(_wrap(cmd - offset), p["min"], p["max"])
        diff = goal - cur
        step = max(p["acc"], 1.0) * DT
        last = self.ramp
        if p["max"] - p["min"] >= 360.0:
            diff = _wrap(diff)
        speed = abs(self.ramp) if self.ramp * diff > 0.0 else 0.0
        speed = min(speed + step, p["vmax"] / DT,
                    step * (math.sqrt(0.25 + 2.0 * abs(diff) / (step * DT)) - 0.5))
        if speed * DT < abs(diff):
            diff = math.copysign(speed * DT, diff)
        self.ramp = diff / DT
        self.target = _wrap(cur + diff + offset)
        error = _wrap(self.target - fb_deg)
        self.speed_target = _clamp(self.angle_pid.calc(fb_deg + error, fb_deg, DT) + p["ff"] * self.ramp,
                                   -p["spd_lim"], p["spd_lim"])
        self.acc_ff = p["J"] * (self.ramp - last) / DT * D2R / KT
        return self.speed_pid.calc(self.speed_target, fb_dps, DT) + self.acc_ff


class TwoMass:
    """电机侧、负载侧两个惯量，中间是带间隙的弹簧 + 阻尼。角度 rad，角速度 rad/s，力矩 N·m"""

    def __init__(self, jm, jl, f_res, zeta, gap_deg=0.0, coulomb=0.0, viscous=0.0, gravity=0.0,
                 stops_deg=None) -> None:
        self.jm, self.jl = jm, jl
        j_eff = jm * jl / (jm + jl)
        self.k = (2.0 * math.pi * f_res) ** 2 * j_eff
        self.c = 2.0 * zeta * math.sqrt(self.k * j_eff)
        self.gap = gap_deg * D2R
        self.coulomb, self.viscous, self.gravity = coulomb, viscous, gravity
        self.stops = (stops_deg[0] * D2R, stops_deg[1] * D2R) if stops_deg else None
        self.qm = self.ql = self.wm = self.wl = 0.0

    def settle(self, q: float) -> None:
        """负载停在 q、弹簧刚好托住重力的位置"""
        self.ql = q
        self.qm = q + (self.gravity * math.cos(q) / self.k + self.gap if self.gravity else 0.0)
        self.wm = self.wl = 0.0

    def step(self, torque: float, dt: float, sub: int = 4) -> None:
        h = dt / sub
        for _ in range(sub):
            d = self.qm - self.ql
            dw = self.wm - self.wl
            if d > self.gap:
                ts = self.k * (d - self.gap) + self.c * dw
            elif d < -self.gap:
                ts = self.k * (d + self.gap) + self.c * dw
            else:
                ts = 0.1 * self.c * dw
            tf = self.coulomb * math.tanh(self.wm / 0.03) + self.viscous * self.wm
            self.wm += (torque - ts - tf) / self.jm * h
            self.wl += (ts - self.gravity * math.cos(self.ql)) / self.jl * h
            self.qm += self.wm * h
            self.ql += self.wl * h
            if self.stops:
                if self.ql < self.stops[0]:
                    self.ql, self.wl = self.stops[0], max(self.wl, 0.0)
                elif self.ql > self.stops[1]:
                    self.ql, self.wl = self.stops[1], min(self.wl, 0.0)


class DjiMotor:
    """电机层速度环 + 单惯量电机。目标、反馈都是转子 rpm，电流是电调的原始值"""

    def __init__(self, kt, amp_per_raw, j, coulomb, no_load_rpm) -> None:
        self.kt, self.amp_per_raw, self.j = kt, amp_per_raw, j
        self.coulomb, self.no_load = coulomb, no_load_rpm
        self.pid = Pid()
        self.w = 0.0            # rad/s
        self.current = 0.0      # raw
        self.measured = 0.0     # rpm，电调回传的整数

    def update(self, target_rpm: float, kp: float, ki: float, kd: float, limit: float) -> None:
        self.pid.gains(kp, ki, kd)
        self.pid.limits(limit, 1000.0)
        self.current = self.pid.calc(target_rpm, self.measured, DT)
        rpm = self.w * RPM_PER_RADS
        torque = self.kt * self.current * self.amp_per_raw
        if torque * rpm > 0.0:      # 反电动势：越接近空载转速，能给出的力矩越小
            torque *= max(0.0, 1.0 - abs(rpm) / self.no_load)
        torque -= self.coulomb * math.tanh(self.w / 2.0) + 2e-6 * self.w
        self.w += torque / self.j * DT
        self.measured = float(round(self.w * RPM_PER_RADS + random.gauss(0.0, 2.0)))


class SimCar:
    """仿真车的状态和 1 kHz 的控制循环。由 SimTransport 在自己的线程里驱动"""

    def __init__(self) -> None:
        self.defaults = {pid: (v if v is not None else 0.5 * (PARAMS_BY_ID[pid].lo + PARAMS_BY_ID[pid].hi))
                         for pid, v in config_values().items()}
        self.p: Dict[int, float] = dict(self.defaults)
        self.ms = 0
        self.relax = False
        self.cmd = [0.0, 0.0, 0.0, 0.0, 0.0]     # 各激励对象的指令：yaw°、pitch°、轮速、摩擦轮、拨弹 rpm
        self.excite: Optional[dict] = None

        self.yaw = GimbalAxis()
        self.pitch = GimbalAxis()
        # 共振频率、阻尼按车上的经验凑的：IMU 反馈、config 里的增益下，yaw 速度环 Kp 0.013 稳、0.02 振，
        # pitch 0.010 稳、0.013 振。IMU 在软连接另一侧，阻尼小一点就不管 Kp 多小都振，阻尼大一点又怎么都不振
        self.yaw_plant = TwoMass(jm=0.004, jl=0.018, f_res=7.0, zeta=0.3, coulomb=0.08 * KT, viscous=0.002)
        self.pitch_plant = TwoMass(jm=0.002, jl=0.010, f_res=10.0, zeta=0.2, gap_deg=0.6, coulomb=0.06 * KT,
                                   viscous=0.002, gravity=0.40 * KT, stops_deg=(-35.0, 32.0))
        self.pitch_plant.settle(0.0)
        self.yaw_out = self.pitch_out = 0.0     # 上一周期给电机的电流（A），这一周期才生效
        self.friction_ff = self.gravity_ff = 0.0
        self.imu = [0.0, 0.0, 0.0, 0.0]         # yaw°, pitch°, yaw °/s, pitch °/s（炮头）
        self.enc = [0.0, 0.0, 0.0, 0.0]         # 编码器：yaw°, pitch°, yaw °/s, pitch °/s（电机）

        m3508 = 0.3 / M3508_RATIO
        self.wheels = [DjiMotor(m3508, 20.0 / 16384.0, 8e-5 * (1.0 + 0.06 * i), 0.004 * (1.0 + 0.15 * i), 9200.0)
                       for i in range(4)]
        self.frictions = [DjiMotor(m3508, 20.0 / 16384.0, 4e-5, 0.003, 9200.0) for _ in range(2)]
        self.feeder = DjiMotor(0.18 / 36.0, 0.001, 1.2e-5, 0.0015, 21000.0)

        self.temp = 26.0
        self.temp_read = 26.0
        self.heat_pid = Pid()
        self.duty = 0.0
        self._enter_closed_loop()

    # ---------------------------------------------------------------- 指令

    def set_param(self, pid: int, value: float) -> int:
        meta = PARAMS_BY_ID.get(pid)
        if meta is None:
            return P.STATUS_UNKNOWN_ID
        if not (meta.lo - 1e-6 <= value <= meta.hi + 1e-6):
            return P.STATUS_OUT_OF_RANGE
        self.p[pid] = value
        return P.STATUS_OK

    def start_excite(self, axis: int, kind: int, amp: float, freq: float, dur_ms: int) -> int:
        if not 0 <= axis <= 4 or not 0 <= kind <= 3:
            return P.STATUS_ERROR
        if kind == P.EXCITE_STOP:
            if self.excite is not None:
                self.cmd[self.excite["axis"]] = self.excite["base"]
                self.excite = None
            return P.STATUS_OK
        if self.relax:
            return P.STATUS_READONLY
        if self.excite is not None:
            self.cmd[self.excite["axis"]] = self.excite["base"]
        self.excite = {"axis": axis, "kind": kind, "amp": amp, "freq": max(freq, 0.01),
                       "t0": self.ms, "dur": max(dur_ms, 1), "base": self.cmd[axis]}
        return P.STATUS_OK

    def estop(self, release: bool) -> None:
        if release and self.relax:
            self.relax = False
            self._enter_closed_loop()
        elif not release:
            self.relax = True
            self.excite = None
            self.yaw.angle_pid.reset()
            self.pitch.angle_pid.reset()

    def _enter_closed_loop(self) -> None:
        """gimbal.c 的 Gimbal_UpdateMode：从 RELAX 进闭环时两个环都清，目标从当前角、斜坡速度从 0 开始"""
        for axis, q in ((self.yaw, self.imu[0]), (self.pitch, self.imu[1])):
            axis.angle_pid.reset()
            axis.speed_pid.reset()
            axis.target, axis.ramp = q, 0.0
        self.cmd[0], self.cmd[1] = self.imu[0], self.imu[1]
        for m in self.wheels + self.frictions + [self.feeder]:
            m.pid.reset()
        self.cmd[2] = self.cmd[3] = self.cmd[4] = 0.0

    def _excite_cmd(self) -> None:
        e = self.excite
        if e is None:
            return
        t = self.ms - e["t0"]
        if t >= e["dur"]:
            self.cmd[e["axis"]] = e["base"]
            self.excite = None
            return
        s = t / 1000.0
        if e["kind"] == P.EXCITE_STEP:
            v = e["amp"]
        elif e["kind"] == P.EXCITE_SQUARE:
            v = e["amp"] if (s * e["freq"]) % 1.0 < 0.5 else -e["amp"]
        else:
            v = e["amp"] * math.sin(2.0 * math.pi * e["freq"] * s)
        self.cmd[e["axis"]] = e["base"] + v

    # ---------------------------------------------------------------- 1 ms 一拍

    def step(self) -> None:
        self.ms += 1
        p = self.p
        self._excite_cmd()

        # 电机按上一周期的电流动（CAN 往返约一个周期），然后读反馈
        self.yaw_plant.step(self.yaw_out * KT, DT)
        self.pitch_plant.step(self.pitch_out * KT, DT)
        y, q = self.yaw_plant, self.pitch_plant
        self.imu = [_wrap(y.ql * R2D) + random.gauss(0, 0.003), q.ql * R2D + random.gauss(0, 0.003),
                    y.wl * R2D + random.gauss(0, 0.05), q.wl * R2D + random.gauss(0, 0.05)]
        self.enc = [_wrap(y.qm * R2D), q.qm * R2D,
                    y.wm * R2D + random.gauss(0, 1.5), q.wm * R2D + random.gauss(0, 1.5)]

        lim = p[0x0301]
        common = {"vmax": p[0x0303], "acc": p[0x0304], "ff": p[0x0305], "spd_lim": p[0x0302]}
        for axis, base in ((self.yaw, 0x0100), (self.pitch, 0x0200)):
            axis.angle_pid.gains(p[base + 1], p[base + 2], p[base + 3])
            axis.speed_pid.gains(p[base + 4], p[base + 5], p[base + 6])
            axis.angle_pid.limits(p[0x0302], p[0x0302])
            axis.speed_pid.limits(lim, lim)

        if self.relax:
            self.yaw_out = self.pitch_out = 0.0
            self.friction_ff = self.gravity_ff = 0.0
            self.yaw.speed_target = self.pitch.speed_target = 0.0
            self.yaw.acc_ff = self.pitch.acc_ff = 0.0
        else:
            yaw_i = self.yaw.control(self.cmd[0], self.imu[0], self.imu[2], self.enc[0],
                                     dict(common, min=p[0x010C], max=p[0x010D], J=p[0x0107]))
            pitch_i = self.pitch.control(self.cmd[1], self.imu[1], self.imu[3], self.enc[1],
                                         dict(common, min=p[0x020A], max=p[0x020B], J=p[0x0208]))
            rate = self.enc[2]
            self.friction_ff = p[0x0108] * _clamp(rate / p[0x010A], -1.0, 1.0) + p[0x0109] * rate
            self.gravity_ff = p[0x0207] * math.cos(self.enc[1] * D2R)
            self.yaw_out = _clamp(yaw_i + self.friction_ff, -lim, lim)
            self.pitch_out = _clamp(pitch_i + self.gravity_ff, -lim, lim)

        # 底盘：四个轮子同一个目标转速（原地转），超过转速上限时等比例缩小
        wheel_target = 0.0 if self.relax else _clamp(self.cmd[2], -p[0x0405], p[0x0405])
        for m in self.wheels:
            m.update(wheel_target, p[0x0401], p[0x0402], p[0x0403], 0.0 if self.relax else p[0x0404])
        fric_target = 0.0 if self.relax else self.cmd[3]
        for m in self.frictions:
            m.update(fric_target, p[0x0501], p[0x0502], p[0x0503], 0.0 if self.relax else p[0x0504])
        self.feeder.update(0.0 if self.relax else self.cmd[4], p[0x0507], p[0x0508], p[0x0509],
                           0.0 if self.relax else p[0x050E])

        # 恒温：温度寄存器 0.125 ℃ 一档，100 ms 算一次 PI
        self.temp += (0.58 * self.duty - (self.temp - 26.0) / 50.0) / 2.0 * DT
        if self.ms % 100 == 0:
            self.temp_read = round(self.temp / 0.125) * 0.125
            self.heat_pid.gains(p[0x0602], p[0x0603], 0.0)
            self.heat_pid.limits(1.0, 1.0, out_min=0.0, i_min=0.0)
            self.duty = self.heat_pid.calc(p[0x0601], self.temp_read, 0.1)

    def wave(self, group: int) -> List[float]:
        p = self.p
        if group == 0:
            a = self.yaw
            return [self.cmd[0], self.imu[0], a.target, a.speed_target, self.imu[2], self.yaw_out, a.acc_ff,
                    self.friction_ff]
        if group == 1:
            a = self.pitch
            return [self.cmd[1], self.imu[1], a.target, a.speed_target, self.imu[3], self.pitch_out,
                    self.gravity_ff, self.enc[1]]
        if group == 2:
            w = self.wheels
            mps_to_rpm = 60.0 / (2.0 * math.pi * p[0x040B]) * M3508_RATIO
            wz = sum(m.measured for m in w) / 4.0 / mps_to_rpm / p[0x040C] * R2D
            target = 0.0 if self.relax else _clamp(self.cmd[2], -p[0x0405], p[0x0405])
            return [target, w[0].measured, w[1].measured, w[2].measured, w[3].measured,
                    w[0].current, w[1].current, wz]
        if group == 3:
            f = self.frictions
            return [self.cmd[3], f[0].measured, f[1].measured, self.cmd[4], self.feeder.measured,
                    self.feeder.current, f[0].current, 0.0]
        return [p[0x0601], self.temp_read, self.duty * 100.0, self.imu[0], self.imu[1],
                random.gauss(0, 0.01), self.imu[2], self.imu[3]]


class SimTransport:
    """和 link.SerialTransport 一样的接口：write() 收上位机发来的字节，read() 取车端回的字节"""

    name = "离线仿真"
    is_sim = True

    def __init__(self) -> None:
        self.car = SimCar()
        self._in = bytearray()
        self._out = bytearray()
        self._cv = threading.Condition()
        self._parser = P.StreamParser()
        self._seq = 0
        self._wave_on = True
        self._wave_group = 0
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

    # ---- 车端

    def _send(self, cmd: int, payload: bytes, lossy: bool = True) -> None:
        if lossy and random.random() < LOSS:
            return
        frame = P.pack(cmd, payload, self._seq)
        self._seq = (self._seq + 1) & 0xFF
        self._tx_to_pc += 1
        with self._cv:
            self._out += frame
            self._cv.notify()

    def _ack(self, frame: P.Frame, status: int) -> None:
        self._send(P.CMD_ACK, P.ACK.pack(frame.cmd, frame.seq, status))

    def _handle(self, f: P.Frame) -> None:
        car = self.car
        if f.cmd == P.CMD_HEARTBEAT:
            hb = P.decode(P.HEARTBEAT, f.data)
            if hb:
                state = P.STATE_RELAX if car.relax else P.STATE_DEMO
                self._send(P.CMD_HEARTBEAT, P.HEARTBEAT.pack(hb[0], P.SRC_CAR, state))
        elif f.cmd == P.CMD_PARAM_SET:
            ps = P.decode(P.PARAM_SET, f.data)
            if ps:
                pid, value = ps
                status = car.set_param(pid, value)
                if status != P.STATUS_UNKNOWN_ID:
                    self._send(P.CMD_PARAM_VALUE, P.PARAM_VALUE.pack(pid, car.p[pid], status))
                self._ack(f, status)
        elif f.cmd == P.CMD_PARAM_GET:
            pg = P.decode(P.PARAM_GET, f.data)
            if pg:
                ids = [p.pid for p in PARAMS] if pg[0] == P.PARAM_ID_ALL else [pg[0]]
                for pid in ids:
                    if pid in car.p:
                        self._send(P.CMD_PARAM_VALUE, P.PARAM_VALUE.pack(pid, car.p[pid], P.STATUS_OK))
                    else:
                        self._send(P.CMD_PARAM_VALUE, P.PARAM_VALUE.pack(pid, 0.0, P.STATUS_UNKNOWN_ID))
        elif f.cmd == P.CMD_STEP_TEST:
            st = P.decode(P.STEP_TEST, f.data)
            if st:
                self._ack(f, car.start_excite(*st))
        elif f.cmd == P.CMD_ESTOP:
            es = P.decode(P.ESTOP, f.data)
            if es:
                car.estop(release=(es[0] == P.ESTOP_RELEASE))
                self._ack(f, P.STATUS_OK)
        elif f.cmd == P.CMD_SYS_CTRL:
            sc = P.decode(P.SYS_CTRL, f.data)
            if not sc:
                return
            action, arg = sc
            status = P.STATUS_OK
            if action == P.SYS_WAVE_START and arg <= 4:
                self._wave_on, self._wave_group = True, arg
            elif action == P.SYS_WAVE_STOP:
                self._wave_on = False
            elif action == P.SYS_RESET_DEFAULT:
                car.p.update(car.defaults)
                for p in PARAMS:
                    self._send(P.CMD_PARAM_VALUE, P.PARAM_VALUE.pack(p.pid, car.p[p.pid], P.STATUS_OK))
            else:
                status = P.STATUS_ERROR
            self._ack(f, status)

    def _run(self) -> None:
        start = time.perf_counter()
        done = 0
        while not self._stop.is_set():
            with self._cv:
                data = bytes(self._in)
                self._in.clear()
            for f in self._parser.feed(data):
                if random.random() >= LOSS:
                    self._rx_from_pc += 1
                    self._handle(f)
            due = int((time.perf_counter() - start) * 1000.0) - done
            if due > 200:           # 被别的事卡住太久就不追了，免得一口气算几秒
                done += due - 200
                due = 200
            for _ in range(due):
                self.car.step()
                done += 1
                ms = self.car.ms
                if self._wave_on and ms % WAVE_EVERY_MS == 0:
                    self._send(P.CMD_WAVE_DATA, P.encode_wave(ms, self._wave_group, self.car.wave(self._wave_group)))
                if ms % LINK_STATUS_EVERY_MS == 0:
                    self._send(P.CMD_LINK_STATUS, P.LINK_STATUS.pack(
                        random.randint(-48, -42), 6, 1, 0, self._rx_from_pc & 0xFFFF, 0,
                        self._tx_to_pc & 0xFFFF, 0), lossy=False)
            time.sleep(0.001)
