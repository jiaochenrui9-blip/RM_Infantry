#!/usr/bin/env python3
"""云台阶跃 / 正弦测试（调 PID 用）：经 OpenOCD 高速读 gimbal.c 里的变量，给 yaw 或 pitch 来回打阶跃、或者跟正弦，
算到 90%、超调、稳定时间、稳态误差、卡住、电流；阶跃还从加速段和减速段的电流差估转动惯量 J（加速度前馈用）。
逐采样存 csv，每段的结果追加进汇总表（history 拿出来比几组参数），--plot 画波形。

用法（程序在跑、云台已经在模式 1 或 2；gimbal_watch.py 开着也行，会连上它的 OpenOCD）。路径写全：
    python C:/Project/RM_Infantry/Gimbal/Gimbal_test_JM/tools/pid_step.py yaw 10
        yaw 目标先 +10°、再 −10° 回来，每段看 2.5 s，最后打一张汇总表
下面简写成 pid_step.py：
    pid_step.py yaw 2 10 --repeat 2       ±2°、±10° 各来回两趟（按 2、2、10、10 的顺序）
    pid_step.py yaw 10 --speed-kp 0.02 --speed-ki 0.1 --angle-kp 8 --inertia 0.025
        先改这个轴的增益、加速度前馈的 J 再测。运行中改，板子复位后回到 gimbal_config.h 的值；
        调好了在 gimbal_watch.py 里输入 save 写回源码
    pid_step.py pitch 5 --detail --trace  每段另打详细结果（斜坡里落后多少、卡住的几段）和按时间的表
    pid_step.py yaw --sine 10 0.5         跟 ±10°、0.5 Hz 的正弦 3 个周期（--cycles 改；前面另有 1 个周期幅值从 0 加上来，不算）
    pid_step.py yaw 10 --plot             测完画波形：存一张 png，再弹出窗口（关掉窗口脚本才结束）
    pid_step.py plot [csv]                把以前的 csv 画出来（不写就是最新的那个；--no-show 只存 png）
    pid_step.py history [yaw|pitch] [-n 10]   列出最近几次的汇总，比几组参数
- 动之前打“停，别碰”和 3 s 倒计时（这时还没写板子，Ctrl+C 直接退），改增益放在倒计时后面；动完等这个轴停在目标上
  （斜坡走完、0.5° 以内超过 200 ms，最多等 3 s）才打“可以动手”：静摩擦大时会停在半路，积分攒够了还会自己动。
- 不切模式，用现在的实际模式：模式 1 看编码器角和电机转速，模式 2 看 IMU（和 gimbal.c 里用的反馈一样）。模式 0 或锁住时不动。
  JM 的转速一格 0.1 rad/s（5.7°/s），模式 1 的速度环吃这个量化，电流抖动比模式 2 大。
- 保护：斜坡走完 100 ms 以后，这个轴最近 300 ms 里有 60% 以上的时间电流顶在限幅上，或者 800 ms 里转速换向 5 次以上
  （每次超过 20°/s），算振荡：这次改过增益就先改回去，600 ms 后还在动就切模式 0；没改增益就直接切模式 0。
  另一个轴最近 300 ms 有 60% 以上顶限幅也切模式 0。改完增益先停着看 0.5 s，也按这个查。正弦从头查到尾。
- “卡住”：斜坡走完 50 ms 以后，离最终目标还差 0.15° 以上，但 60 ms 内角度变化不到 0.03°（比 0.5°/s 还慢）。
- J：每个阶跃的加速段、减速段（按斜坡的梯形算）各取中间 60%（有一个采样顶限幅就不算），电流取平均、编码器角拟合二次曲线得角加速度。两截运动方向相同，
  摩擦一样、重力差不多，相减只剩惯性：J = Kt ×（加速段电流 − 减速段电流）/（加速段角加速度 − 减速段角加速度）。
  Kt 用 gimbal.c 的 GIMBAL_KT_NM_PER_A（加速度前馈也用它），所以算出来的就是加速度前馈该填的 J。
  一截里少于 4 个采样（斜坡默认 1000°/s² 时，阶跃小于约 4°）、或者这一截里电机没一直朝阶跃方向转（停住、冲过头）就不算。
  “加速那一半”落后是 J 小了、超前是 J 大了（--detail 里有），可以拿来对照。
- 正弦：电脑每次采样前按时间写 yaw_deg / pitch_deg，板子上的斜坡跟着走。峰值速度、加速度要在斜坡上限
  （GIMBAL_RAMP_DEG_PER_MS、GIMBAL_RAMP_ACCEL_DPS2）的 90% 以内、频率不超过 2 Hz（再快保护的“换向”会误报），不然不跑。
  结果：跟踪误差（斜坡后的目标 − 反馈）的 RMS 和最大；按正弦拟合出的反馈对目标的幅值比、落后多少毫秒。
  Ctrl+C 停下时目标停在最后写的那个值，不回中心。
  J 不是 0 时：目标是一步一步写的（每个采样前写一次，约 10 ms 一步），斜坡每一步都先加速、再减速，加速度前馈跟着
  在 ±J·最大加速度/Kt 之间跳（yaw 0.02 时约 ±0.43 A），跟着写的频率。遥控、视觉的指令也是一步一步来的，实际用时也会这样。
  结果里另打“前馈那份（电流 − 速度环输出）”的标准差；对比时加 --inertia 0 再跑一次。
- 数据在工程的 logs/ 下：logs/pid_step/ 一次一个 csv（一行一个采样；RS05 版实测约 7.5 ms 一个，gimbal_watch 同时开着约
  9.5 ms），--plot 的 png 和 csv 同名；logs/pid_step_log.csv 一段一行，history 读的就是它。
- 连接、结构体布局、改增益（改 Ki 时先处理积分）都用 gimbal_watch.py 里的，改了布局两边一起改。
"""

import argparse
import csv
import glob
import math
import os
import shutil
import socket
import struct
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gimbal_watch as gw  # noqa: E402

CMD_FORMAT = "<Bxxxff"          # GimbalCmd_t：mode, yaw_deg, pitch_deg（gimbal.h）
# gimbal.c 里的静态变量，地址是连着的（nm -n 看过），一次读一整块
BLOCK = {"gimbal_yaw": struct.calcsize(gw.AXIS_FORMAT), "gimbal_pitch": struct.calcsize(gw.AXIS_FORMAT),
         "gimbal_cmd": struct.calcsize(CMD_FORMAT), "gimbal_imu": struct.calcsize(gw.INS_FORMAT),
         "gimbal_mode": 1, "gimbal_fault": 1}
GAINS = {"yaw": {"speed_kp": "speed_kp", "speed_ki": "speed_ki", "angle_kp": "angle_kp", "inertia": "inertia"},
         "pitch": {"speed_kp": "pitch_speed_kp", "speed_ki": "pitch_speed_ki", "angle_kp": "pitch_angle_kp",
                   "inertia": "pitch_inertia"}}

STUCK_ERR_DEG = 0.15
STUCK_MOVE_DEG = 0.03
STUCK_WINDOW_MS = 60
SETTLE_TOL_DEG = 0.2
SAT_RATIO = 0.97                # |电流| ≥ 限幅 × 这个数算顶在限幅上
TRACE_MS = (0, 20, 40, 60, 80, 100, 130, 160, 200, 250, 300, 400, 500, 600, 800, 1000, 1300, 1600, 2000, 2500,
            3000, 4000)
J_WINDOW = (0.2, 0.8)           # 估 J 时，加速段、减速段各取这一截（占该段时长的比例），躲开起步、换段的过渡
J_MIN_SAMPLES = 4
SINE_MAX_HZ = 2.0
SINE_MARGIN = 0.9               # 正弦的峰值速度、加速度最多到斜坡上限的这么多
STEP_DIR = os.path.join(gw.LOG_DIR, "pid_step")
SUMMARY_CSV = os.path.join(gw.LOG_DIR, "pid_step_log.csv")
SUMMARY_FIELDS = ("time", "csv", "axis", "mode", "kind", "speed_kp", "speed_ki", "angle_kp", "inertia",
                  "current_limit", "step_deg", "clamped", "t90_ms", "overshoot_deg", "settle_ms", "e_end_deg",
                  "i_noise_a", "i_peak_a", "sat_ms", "stuck_ms", "j_kgm2", "sine_amp_deg", "sine_hz", "e_rms_deg",
                  "e_max_deg", "gain", "lag_ms")


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def find_block(elf):
    nm = shutil.which("arm-none-eabi-nm")
    out = subprocess.run([nm, "-S", elf], capture_output=True, text=True, check=True).stdout
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[3] in BLOCK:
            found[parts[3]] = (int(parts[0], 16), int(parts[1], 16))
    missing = [name for name in BLOCK if name not in found]
    wrong = [f"{name} {found[name][1]} 字节（按 {size} 读）" for name, size in BLOCK.items()
             if name in found and found[name][1] != size]
    if missing or wrong:
        sys.exit("gimbal.c 的变量对不上：" + "、".join(missing + wrong))
    start = min(a for a, _ in found.values())
    end = max(a + n for a, n in found.values())
    if end - start > 1024:
        sys.exit(f"gimbal.c 的变量不挨着了（跨 {end - start} 字节），脚本按一块读，要改")
    return found, start, end


def ramp_ms(dist, ramp, accel):
    """gimbal.c 的梯形斜坡从静止起走 dist 度要多少毫秒（只算加速段和匀速段）。ramp 是最大速度（度/毫秒），
    accel 是最大加速度（°/s²）；accel 为 None（源码里没有 GIMBAL_RAMP_ACCEL_DPS2）时按只限速度的斜坡算。"""
    if not accel:
        return dist / ramp
    v = ramp * 1000.0
    if dist <= v * v / (2.0 * accel):
        return math.sqrt(2.0 * dist / accel) * 1000.0
    return (dist / v + v / (2.0 * accel)) * 1000.0


def profile_ms(step, ramp, accel):
    """梯形斜坡从静止走 step 度、再停下来一共多少毫秒：加速、减速各一段，够长的话中间匀速。"""
    if not accel:
        return step / ramp
    v = ramp * 1000.0
    if step >= v * v / accel:
        return (step / v + v / accel) * 1000.0
    return 2.0 * math.sqrt(step / accel) * 1000.0


def solve_linear(a, b):
    """高斯消元（选主元）；退化时返回 None。"""
    n = len(b)
    m = [list(row) + [b[i]] for i, row in enumerate(a)]
    scale = max(abs(v) for row in a for v in row) or 1.0
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) <= 1e-12 * scale:
            return None
        m[c], m[p] = m[p], m[c]
        for r in range(n):
            if r != c:
                k = m[r][c] / m[c][c]
                m[r] = [x - k * y for x, y in zip(m[r], m[c])]
    return [m[i][n] / m[i][i] for i in range(n)]


def quad_fit(points):
    """最小二乘 y = c0 + c1·u + c2·u²，u = t − 中间时刻（t 单位 s）。返回 (c0, c1, c2, 半个时间跨度)，退化时 None。"""
    mid = (points[0][0] + points[-1][0]) / 2.0
    us = [t - mid for t, _ in points]
    ys = [y for _, y in points]
    s = [sum(u ** k for u in us) for k in range(5)]
    x = solve_linear([[s[0], s[1], s[2]], [s[1], s[2], s[3]], [s[2], s[3], s[4]]],
                     [sum(ys), sum(u * y for u, y in zip(us, ys)), sum(u * u * y for u, y in zip(us, ys))])
    return None if x is None else (x[0], x[1], x[2], (points[-1][0] - points[0][0]) / 2.0)


def sine_fit(points, w):
    """最小二乘 y = a·sin(wt) + b·cos(wt) + c，返回 (幅值, 相位 rad, 偏置)：y = 幅值·sin(wt + 相位) + 偏置。"""
    rows = [(math.sin(w * t), math.cos(w * t), 1.0, y) for t, y in points]
    a = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
    b = [sum(r[i] * r[3] for r in rows) for i in range(3)]
    x = solve_linear(a, b)
    return None if x is None else (math.hypot(x[0], x[1]), math.atan2(x[1], x[0]), x[2])


class Sampler:
    """经 DAPLink 读的时间和字数成正比（实测，gimbal_watch 同时开着：1 个字 2.0 ms、9 个 3.0、44 个 7.8、
    98 个 15.1）。所以每个采样只读被测的那个轴（47 个字）；模式、指令、IMU、另一个轴的电流每 4 个采样读一次。
    测 pitch 时 gimbal_pitch 和后面的指令、IMU、模式挨着，一起读（56 个字），只有 yaw 的电流每 4 个采样读一次。
    一块读下来要好几毫秒，块里靠前和靠后的字不是同一时刻的（大约每个字 0.13 ms）。
    反馈直接用 PID 结构体里的 actual：就是 gimbal.c 当时喂给 PID 的（模式 2 是 IMU，模式 1 是编码器）。
    时间用电机反馈的 tick（JM 每毫秒回一帧），不另读 uwTick。"""

    SLOW_EVERY = 4

    def __init__(self, ocd, block, start, end, axis):
        self.ocd, self.block, self.start, self.end, self.axis = ocd, block, start, end, axis
        self.other = "pitch" if axis == "yaw" else "yaw"
        self.count = 0
        self.slow = None

    def part(self, raw, base, name):
        address, size = self.block[name]
        return raw[address - base:address - base + size]

    def parse_tail(self, raw, base):
        """gimbal_cmd、gimbal_imu、gimbal_mode、gimbal_fault（raw 从 base 开始读、包含这几个）。"""
        cmd = struct.unpack(CMD_FORMAT, self.part(raw, base, "gimbal_cmd"))
        imu = struct.unpack(gw.INS_FORMAT, self.part(raw, base, "gimbal_imu"))
        return {"cmd": {"yaw": cmd[1], "pitch": cmd[2]},
                "imu": {"yaw": (imu[1], imu[3]), "pitch": (imu[2], imu[4])},
                "mode": self.part(raw, base, "gimbal_mode")[0], "fault": self.part(raw, base, "gimbal_fault")[0]}

    def read_slow(self):
        # 另一个轴只读电机里的 current_a（JM_Motor_t 偏移 4），乘方向（GimbalAxis_t 偏移 32）就是按云台正方向的电流
        other_address = self.block[f"gimbal_{self.other}"][0]
        words = self.ocd.read(other_address, 32, 9)
        current = struct.unpack("<f", struct.pack("<I", words[1]))[0]
        direction = struct.unpack("<b", struct.pack("<I", words[8])[:1])[0]
        self.slow = dict(self.slow or {}, other_current=direction * current)
        if self.axis == "yaw":
            base = self.block["gimbal_cmd"][0]
            self.slow.update(self.parse_tail(self.ocd.read_bytes(base, self.end - base), base))

    def read(self):
        if self.slow is None or self.count % self.SLOW_EVERY == 0:
            self.read_slow()
        self.count += 1
        if self.axis == "pitch":
            # gimbal_pitch 后面紧跟 gimbal_cmd、gimbal_imu、gimbal_mode、gimbal_fault，多读 34 字节，
            # 每个采样都有新的指令、模式和 IMU；编码器角（angle_deg）和 IMU 在这一块的后部，前后差约 1 ms
            base = self.block["gimbal_pitch"][0]
            raw = self.ocd.read_bytes(base, self.end - base)
            self.slow.update(self.parse_tail(raw, base))
            a = gw.unpack_axis(self.part(raw, base, "gimbal_pitch"))
        else:
            a = gw.unpack_axis(self.ocd.read_bytes(*self.block["gimbal_yaw"]))
        s = dict(self.slow)
        s.update({"tick": a["fb_tick"], self.axis: a, self.other: {"current": self.slow["other_current"]}})
        return s


def feedback(s, axis):
    """gimbal.c 当时喂给两个环的反馈：模式 2 是 IMU 的角和角速度，模式 1 是编码器角和电机转速。"""
    return s[axis]["angle_pid"]["actual"], s[axis]["speed_pid"]["actual"]


class Guard:
    def __init__(self, axis, limit):
        self.axis, self.limit = axis, limit
        self.history = []           # (tick, 这个轴顶限幅, 另一个轴顶限幅, 保护开着)
        self.flips = []
        self.last_sign = 0

    def check(self, s, armed):
        other = "pitch" if self.axis == "yaw" else "yaw"
        tick = s["tick"]
        # 本轴只统计保护开启（armed）以后的采样：阶跃本身加速、刹车会顶限幅一百多毫秒，
        # 连开启前的也算进去的话，10° 阶跃一开启保护就会误报
        self.history.append((tick, armed and abs(s[self.axis]["current"]) >= SAT_RATIO * self.limit,
                             abs(s[other]["current"]) >= SAT_RATIO * self.limit, armed))
        self.history = [h for h in self.history if tick - h[0] <= 300]
        _, rate = feedback(s, self.axis)
        sign = 1 if rate > 20.0 else (-1 if rate < -20.0 else 0)
        if sign != 0 and self.last_sign != 0 and sign != self.last_sign:
            self.flips.append(tick)
        if sign != 0:
            self.last_sign = sign
        self.flips = [t for t in self.flips if tick - t <= 800]
        full = len(self.history) >= 20 and tick - self.history[0][0] >= 250
        if full and sum(h[2] for h in self.history) >= 0.6 * len(self.history):
            return f"{other} 最近 300 ms 有 60% 以上电流顶在限幅上"
        if not armed:
            return None
        own = [h for h in self.history if h[3]]
        if len(own) >= 20 and tick - own[0][0] >= 250 and sum(h[1] for h in own) >= 0.6 * len(own):
            return f"{self.axis} 保护开启后的 300 ms 里有 60% 以上电流顶在限幅上"
        if len(self.flips) >= 5:
            return f"{self.axis} 800 ms 里转速换向 {len(self.flips)} 次（每次超过 20°/s）"
        return None


class Trip(Exception):
    pass


class Bench:
    """连着板子的东西放一起：读、写指令、改增益、出事时的处理。"""

    def __init__(self, args):
        self.args = args
        self.ocd, self.proc = gw.connect(args)
        self.symbols = gw.find_symbols(args.elf)
        block, start, end = find_block(args.elf)
        self.sampler = Sampler(self.ocd, block, start, end, args.axis)
        self.const = gw.read_constants()
        self.changed = {}           # 这次改过的增益：名字 → 改之前的值

    def reconnect(self):
        """Ctrl+C 可能正好打断在等 OpenOCD 回话的时候，那条回话会留在连接里、错给下一条命令：换一条新连接。"""
        try:
            self.ocd.sock.close()
        except OSError:
            pass
        self.ocd = gw.OpenOcd(socket.create_connection(("127.0.0.1", self.args.port), timeout=1.0))
        self.sampler.ocd = self.ocd

    def state(self):
        return gw.read_state(self.ocd, self.symbols)

    def write_test_f32(self, offset, value):
        self.ocd.write(self.symbols["gimbal_test"][0] + offset, 32, [struct.unpack("<I", struct.pack("<f", value))[0]])

    def relax(self):
        self.ocd.write(self.symbols["gimbal_test"][0] + gw.TEST_MODE_OFFSET, 8, [0])

    def set_gain(self, name, value):
        gw.write_value(self.ocd, self.symbols, self.state(), self.const, name, False, value, full=False)

    def apply_gains(self, axis, wanted):
        s = self.state()
        a = s if axis == "yaw" else s["pitch"]
        now = {"speed_kp": a["speed_pid"]["Kp"], "speed_ki": a["speed_pid"]["Ki"], "angle_kp": a["angle_pid"]["Kp"],
               "inertia": a["inertia"]}
        for key, value in wanted.items():
            if value is None or abs(value - now[key]) < 1e-9:
                continue
            self.changed[GAINS[axis][key]] = now[key]
            self.set_gain(GAINS[axis][key], value)

    def revert_gains(self):
        for name, value in self.changed.items():
            self.set_gain(name, value)
        self.changed = {}

    def check(self, guard, s, armed, mark, samples):
        """查一个采样，出事按情况处理（改回增益 / 切模式 0）以后抛 Trip，带上 samples。"""
        if s["mode"] == 0:
            raise Trip(("板子自己进了模式 0（电机掉线、IMU 失效，或者有人切了）", samples))
        problem = guard.check(s, armed)
        if problem is None:
            return
        if not self.changed:
            self.relax()
            raise Trip((f"{problem}；这次没改增益，已切模式 0", samples))
        print(f"\n!! 保护：{problem}，先把增益改回去")
        self.revert_gains()
        self.watch_after_revert(guard, mark, samples)
        raise Trip((f"{problem}；增益已改回，稳住了", samples))

    def record(self, guard, duration_s, armed_after_ms, mark):
        """采 duration_s 秒；armed_after_ms 毫秒以后保护才查本轴的振荡和顶限幅。出事抛 Trip。"""
        samples = []
        t0 = None
        end = time.perf_counter() + duration_s
        while time.perf_counter() < end:
            s = self.sampler.read()
            s["mark"] = mark
            samples.append(s)
            if t0 is None:
                t0 = s["tick"]
            self.check(guard, s, s["tick"] - t0 >= armed_after_ms, mark, samples)
        return samples

    def watch_after_revert(self, guard, mark, samples):
        """改回增益以后看 600 ms：最后 300 ms 里还快过 20°/s，或者 30% 以上的时间顶限幅，就切模式 0。"""
        after = []
        end = time.perf_counter() + 0.6
        while time.perf_counter() < end:
            s = self.sampler.read()
            s["mark"] = mark
            after.append(s)
        samples += after
        tail = [x for x in after if x["tick"] >= after[-1]["tick"] - 300]
        fastest = max(abs(feedback(x, guard.axis)[1]) for x in tail)
        saturated = sum(abs(x[guard.axis]["current"]) >= SAT_RATIO * guard.limit for x in tail) / len(tail)
        if fastest > 20.0 or saturated > 0.3 or after[-1]["mode"] == 0:
            self.relax()
            raise Trip((f"改回增益后最后 300 ms 还在动（最快 {fastest:.0f}°/s、顶限幅 {saturated:.0%}），已切模式 0",
                        samples))

    def close(self):
        if self.proc is not None:
            try:
                self.ocd.command("shutdown")
            except (ConnectionError, OSError):
                pass
            self.proc.wait(timeout=5)


# ---------- 分析 ----------

def analyze(samples, axis, new_cmd, first, limit, ramp, accel):
    """一段阶跃：first 是写指令前斜坡后的目标。从目标开始动的那个采样算起，0 点按“斜坡从静止走到这么远要多久”
    往前推到指令变的那一刻（写完指令再读到第一个采样，斜坡已经走了几毫秒）。"""
    i0 = next((i for i, s in enumerate(samples) if abs(wrap180(s[axis]["target"] - first)) > 1e-3), None)
    if i0 is None:
        return None
    rows = []
    t0 = samples[i0]["tick"] - round(ramp_ms(abs(wrap180(samples[i0][axis]["target"] - first)), ramp, accel))
    ref = samples[-1][axis]["target"]           # 斜坡最后停在的目标（被限位截了就是限位）
    fb_start, _ = feedback(samples[i0], axis)
    sign = 1.0 if wrap180(ref - fb_start) >= 0 else -1.0
    for s in samples[i0:]:
        fb, rate = feedback(s, axis)
        a = s[axis]
        rows.append({"t": s["tick"] - t0, "fb": fb, "rate": rate, "e": sign * wrap180(ref - fb),
                     "lag": sign * wrap180(a["target"] - fb), "target": a["target"], "I": a["current"],
                     "Ii": a["speed_pid"]["Ki"] * a["speed_pid"]["integral"], "spd_tgt": a["speed_pid"]["target"],
                     "enc": a["angle"]})
    r = {"rows": rows, "ref": ref, "limit": limit, "clamped": abs(wrap180(ref - new_cmd)) > 0.05, "size": abs(wrap180(ref - fb_start)),
         "travel": abs(wrap180(ref - first)), "dir": 1.0 if wrap180(ref - first) >= 0 else -1.0,
         "count": len(rows), "dt": (rows[-1]["t"] - rows[0]["t"]) / max(1, len(rows) - 1)}
    r["t_ramp"] = next((x["t"] for x in rows if abs(wrap180(x["target"] - ref)) < 0.01), None)
    ramp_rows = [x for x in rows if r["t_ramp"] is None or x["t"] <= r["t_ramp"]]
    r["lag_max"] = max(x["lag"] for x in ramp_rows)
    # 斜坡前一半（加速）、后一半（减速）各自最多落后、最多超前多少（超前 = 跑到斜坡后的目标前面）。
    # 加速那一半落后是加速度前馈的 J 小了，超前是大了；减速那一半带着加速时留下的误差
    half = None if r["t_ramp"] is None else r["t_ramp"] / 2.0
    for key, part in (("accel", [x for x in ramp_rows if half is None or x["t"] <= half]),
                      ("decel", [x for x in ramp_rows if half is not None and x["t"] > half])):
        r[key] = None if not part else (max(0.0, max(x["lag"] for x in part)), max(0.0, -min(x["lag"] for x in part)))
    r["t90"] = next((x["t"] for x in rows if x["e"] <= 0.1 * r["size"]), None)
    r["overshoot"] = max(0.0, -min(x["e"] for x in rows))
    out = [x["t"] for x in rows if abs(x["e"]) > SETTLE_TOL_DEG]
    r["settle"] = 0 if not out else (None if out[-1] == rows[-1]["t"] else
                                     next(x["t"] for x in rows if x["t"] > out[-1]))
    tail = [x for x in rows if x["t"] >= rows[-1]["t"] - 300]
    r["e_end"] = sum(x["e"] for x in tail) / len(tail)
    r["e_end_span"] = (min(x["e"] for x in tail), max(x["e"] for x in tail))
    r["I_end"] = sum(x["I"] for x in tail) / len(tail)
    rest = [x["I"] for x in rows if x["t"] >= rows[-1]["t"] - 500]
    mean = sum(rest) / len(rest)
    r["I_noise"] = (sum((v - mean) ** 2 for v in rest) / len(rest)) ** 0.5
    r["I_peak"] = max(abs(x["I"]) for x in rows)
    r["sat_ms"] = sum(rows[k]["t"] - rows[k - 1]["t"] for k in range(1, len(rows))
                      if abs(rows[k]["I"]) >= SAT_RATIO * limit)
    # 卡住：斜坡走完 50 ms 以后，差 0.15° 以上、60 ms 内几乎没动
    stuck = []
    j = 0
    for k, x in enumerate(rows):
        while rows[j]["t"] < x["t"] - STUCK_WINDOW_MS:
            j += 1
        after_ramp = r["t_ramp"] is not None and x["t"] >= r["t_ramp"] + 50
        moved = abs(wrap180(x["fb"] - rows[j]["fb"]))
        stuck.append(after_ramp and x["t"] - rows[j]["t"] >= STUCK_WINDOW_MS - 10 and
                     abs(x["e"]) > STUCK_ERR_DEG and moved < STUCK_MOVE_DEG)
    spans = []
    k = 0
    while k < len(rows):
        if stuck[k]:
            m = k
            while m + 1 < len(rows) and stuck[m + 1]:
                m += 1
            begin = window_start(rows, k)
            # 和上一段重叠或者只隔不到 30 ms（中间蹭了一下）就并成一段
            if spans and rows[begin]["t"] <= spans[-1][1] + 30:
                begin = rows.index(spans.pop()[2])
            peak = max(rows[begin:m + 1], key=lambda q: abs(q["I"]))
            spans.append((rows[begin]["t"], rows[m]["t"], rows[begin], rows[m], peak))
            k = m + 1
        else:
            k += 1
    r["stuck"] = spans
    r["stuck_ms"] = sum(span[1] - span[0] for span in spans)
    return r


def window_start(rows, k):
    """卡住的那一段从 60 ms 窗口的开头算（窗口里一直没动）。"""
    t = rows[k]["t"] - STUCK_WINDOW_MS
    return next(q for q in range(k + 1) if rows[q]["t"] >= t)


def estimate_inertia(r, ramp, accel, kt):
    """见文件开头“J”。返回 {J, 两截的电流、角加速度、采样数}，估不出来返回 None。"""
    if r is None or not accel or not kt or r["travel"] < 0.5:
        return None
    v = min(ramp * 1000.0, math.sqrt(r["travel"] * accel))      # 斜坡的最高速度，°/s
    ta = v / accel * 1000.0                                        # 加速段（也是减速段）多少毫秒
    tc = max(0.0, r["travel"] / v * 1000.0 - ta)                   # 匀速段
    parts = []
    for start in (0.0, ta + tc):
        lo, hi = start + J_WINDOW[0] * ta, start + J_WINDOW[1] * ta
        pts = [x for x in r["rows"] if lo <= x["t"] <= hi]
        if len(pts) < J_MIN_SAMPLES or pts[-1]["t"] - pts[0]["t"] < 0.5 * (hi - lo):
            return None
        # 顶着限幅时电流在限幅两边来回跳（转速一格 5.7°/s，Kp 大时一格就够顶满），隔 7~10 ms 采到的几个点平均不出真值
        if any(abs(x["I"]) >= SAT_RATIO * r["limit"] for x in pts):
            return None
        fit = quad_fit([(x["t"] / 1000.0, wrap180(x["enc"] - pts[0]["enc"])) for x in pts])
        if fit is None:
            return None
        _, c1, c2, half = fit
        # 这一截两头的速度都要朝阶跃方向：冲过头、停住时摩擦换了方向，两截相减就消不掉
        if min(r["dir"] * (c1 - 2.0 * c2 * half), r["dir"] * (c1 + 2.0 * c2 * half)) <= 0.0:
            return None
        parts.append((sum(x["I"] for x in pts) / len(pts), 2.0 * c2, len(pts)))
    (i_acc, alpha_acc, n_acc), (i_dec, alpha_dec, n_dec) = parts
    d_alpha = alpha_acc - alpha_dec
    if r["dir"] * d_alpha < 0.4 * accel:         # 斜坡是 +accel 到 −accel，差 2·accel；差得太少是电机没跟上
        return None
    ratio = (i_acc - i_dec) / math.radians(d_alpha)
    if ratio <= 0.0:
        return None
    return {"J": kt * ratio, "i_acc": i_acc, "i_dec": i_dec, "alpha_acc": alpha_acc, "alpha_dec": alpha_dec,
            "n": (n_acc, n_dec)}


def analyze_sine(samples, axis, amp, freq, cycles, limit):
    """正弦：去掉幅值加上来的第一个周期，按固件 tick 拟合。"""
    period = 1.0 / freq
    pts = [s for s in samples if s.get("pc_t") is not None and period <= s["pc_t"] < (cycles + 1) * period]
    if len(pts) < 20:
        return None
    w = 2.0 * math.pi * freq
    tick0 = pts[0]["tick"]
    ref = pts[0][axis]["target"]
    rows = []
    for s in pts:
        fb, _ = feedback(s, axis)
        a = s[axis]
        rows.append({"t": (s["tick"] - tick0) / 1000.0, "fb": wrap180(fb - ref), "target": wrap180(a["target"] - ref),
                     "I": a["current"], "pid": a["speed_pid"]["out"]})
    fit_fb = sine_fit([(x["t"], x["fb"]) for x in rows], w)
    fit_tg = sine_fit([(x["t"], x["target"]) for x in rows], w)
    if fit_fb is None or fit_tg is None or fit_tg[0] <= 0.0:
        return None
    err = [x["target"] - x["fb"] for x in rows]
    ff = [x["I"] - x["pid"] for x in rows]
    ff_mean = sum(ff) / len(ff)
    phase = (fit_tg[1] - fit_fb[1] + math.pi) % (2.0 * math.pi) - math.pi    # 反馈落后目标的相位，rad
    sat = sum(rows[k]["t"] - rows[k - 1]["t"] for k in range(1, len(rows)) if abs(rows[k]["I"]) >= SAT_RATIO * limit)
    return {"count": len(rows), "dt": 1000.0 * (rows[-1]["t"] - rows[0]["t"]) / max(1, len(rows) - 1),
            "amp_target": fit_tg[0], "amp_fb": fit_fb[0], "gain": fit_fb[0] / fit_tg[0],
            "lag_ms": phase / w * 1000.0, "lag_deg": math.degrees(phase),
            "e_rms": (sum(e * e for e in err) / len(err)) ** 0.5, "e_max": max(abs(e) for e in err),
            "I_rms": (sum(x["I"] ** 2 for x in rows) / len(rows)) ** 0.5, "I_peak": max(abs(x["I"]) for x in rows),
            "ff_std": (sum((v - ff_mean) ** 2 for v in ff) / len(ff)) ** 0.5, "sat_ms": 1000.0 * sat}


# ---------- 打印 ----------

def fmt_ms(value):
    return "—" if value is None else f"{value:.0f} ms"


def print_result(r, label, mode, hold_ms, trace):
    if r is None:
        print(f"[{label}] 没找到指令变化的那个采样")
        return
    print(f"[{label}] 模式 {mode}，{r['count']} 个采样，平均 {r['dt']:.1f} ms 一个"
          + (f"；目标被限位截在 {r['ref']:+.2f}°" if r["clamped"] else ""))
    print(f"  斜坡 {fmt_ms(r['t_ramp'])} 走完，斜坡里最多落后 {r['lag_max']:.2f}°；"
          + "，".join(f"{text}那一半 " + ("—" if r[key] is None else f"落后 {r[key][0]:.2f}° / 超前 {r[key][1]:.2f}°")
                     for key, text in (("accel", "加速"), ("decel", "减速"))))
    settle = fmt_ms(r["settle"]) if r["settle"] is not None else f"{hold_ms:.0f} ms 内没稳定"
    print(f"  到 90%：{fmt_ms(r['t90'])}；超调 {r['overshoot']:.2f}°；稳定到 ±{SETTLE_TOL_DEG}°：{settle}")
    print(f"  最后 0.3 s：误差 {r['e_end']:+.3f}°（{r['e_end_span'][0]:+.3f} ~ {r['e_end_span'][1]:+.3f}），"
          f"电流 {r['I_end']:+.3f} A；最后 0.5 s 电流抖动 ±{r['I_noise']:.3f} A（标准差）")
    print(f"  电流峰值 {r['I_peak']:.2f} A，顶限幅共 {r['sat_ms']:.0f} ms")
    j = r.get("inertia")
    if j is not None:
        print(f"  J {j['J']:.4f} kg·m²：加速段电流 {j['i_acc']:+.3f} A、角加速度 {j['alpha_acc']:+.0f}°/s²（{j['n'][0]} 个采样），"
              f"减速段 {j['i_dec']:+.3f} A、{j['alpha_dec']:+.0f}°/s²（{j['n'][1]} 个）")
    if r["stuck"]:
        print(f"  卡住 {len(r['stuck'])} 次，共 {r['stuck_ms']:.0f} ms：")
        for a, b, first, last, peak in r["stuck"]:
            print(f"    {a:5.0f} ~ {b:5.0f} ms，差 {first['e']:+.2f}° → {last['e']:+.2f}°，"
                  f"电流 {first['I']:+.3f} → {last['I']:+.3f} A、中间最大 {peak['I']:+.3f}"
                  f"（积分那份 {first['Ii']:+.3f} → {last['Ii']:+.3f}）")
    else:
        print("  没卡住")
    if trace:
        print(f"  {'t ms':>6} {'目标':>8} {'误差':>7} {'转速':>7} {'速度目标':>8} {'电流':>7} {'积分份':>7}")
        rows = r["rows"]
        shown = set()
        for t in TRACE_MS:
            x = min(rows, key=lambda q: abs(q["t"] - t))
            if (abs(x["t"] - t) > 15 and t > 0) or id(x) in shown:
                continue
            shown.add(id(x))
            print(f"  {x['t']:6.0f} {x['target']:+8.2f} {x['e']:+7.2f} {x['rate']:+7.1f} {x['spd_tgt']:+8.1f} "
                  f"{x['I']:+7.3f} {x['Ii']:+7.3f}")


def table_row(cells, columns):
    return "".join(gw.pad(cell, width) for cell, (_, width) in zip(cells, columns))


SUMMARY_COLUMNS = (("阶跃", 9), ("到90%", 9), ("超调", 8), ("稳定±0.2°", 11), ("末误差", 10), ("电流抖动", 10),
                   ("峰值", 8), ("顶限幅", 9), ("卡住", 12), ("J kg·m²", 8))


def summary_cells(size, r):
    if r is None:
        return [f"{size:+.1f}°", "没找到指令变化的采样"]
    j = r.get("inertia")
    return [f"{r['dir'] * r['travel']:+.1f}°" + ("*" if r["clamped"] else ""), fmt_ms(r["t90"]),
            f"{r['overshoot']:.2f}°", fmt_ms(r["settle"]) if r["settle"] is not None else "没稳",
            f"{r['e_end']:+.3f}°", f"±{r['I_noise']:.3f}A", f"{r['I_peak']:.2f}A", f"{r['sat_ms']:.0f}ms",
            "—" if not r["stuck"] else f"{len(r['stuck'])}次{r['stuck_ms']:.0f}ms",
            "—" if j is None else f"{j['J']:.4f}"]


def print_summary(results, axis, inertia_now, kt):
    print("  " + table_row([name for name, _ in SUMMARY_COLUMNS], SUMMARY_COLUMNS))
    for size, r in results:
        print("  " + table_row(summary_cells(size, r), SUMMARY_COLUMNS))
    if any(r is not None and r["clamped"] for _, r in results):
        print("  * 目标被限位截了，表里是斜坡实际走的度数")
    js = [r["inertia"]["J"] for _, r in results if r is not None and r.get("inertia") is not None]
    if js:
        mean = sum(js) / len(js)
        spread = "" if len(js) < 2 else f"，各段 {min(js):.4f} ~ {max(js):.4f}"
        name = "inertia" if axis == "yaw" else "pitch_inertia"
        print(f"  J（{len(js)} 段平均）{mean:.4f} kg·m²{spread}；按 gimbal.c 的 Kt {kt:g} N·m/A 算，板子上现在填的 {inertia_now:g}。"
              f"试：--inertia {mean:.4f}，或 gimbal_watch.py 里 set {name} {mean:.4f}")
    elif kt and any(r is not None for _, r in results):
        print("  J 没估出来：要阶跃大一点（4° 以上，加速段才有几个采样），并且电机跟得上斜坡"
              "（加速段、减速段里一直朝阶跃方向转，没停住、没反着走）")


def print_sine(r, amp, freq, cycles, mode):
    if r is None:
        print("正弦：有效采样太少，没法算")
        return
    print(f"[正弦 ±{amp:g}°、{freq:g} Hz，{cycles} 个周期] 模式 {mode}，{r['count']} 个采样，平均 {r['dt']:.1f} ms 一个")
    print(f"  斜坡后的目标幅值 {r['amp_target']:.2f}°（指令 {amp:g}°）；反馈幅值 {r['amp_fb']:.2f}°，幅值比 {r['gain']:.3f}，"
          f"比目标落后 {r['lag_ms']:.1f} ms（相位 {r['lag_deg']:.1f}°）")
    print(f"  跟踪误差（斜坡后的目标 − 反馈）：RMS {r['e_rms']:.3f}°，最大 {r['e_max']:.3f}°")
    print(f"  电流 RMS {r['I_rms']:.3f} A、峰值 {r['I_peak']:.2f} A，顶限幅 {r['sat_ms']:.0f} ms；"
          f"前馈那份（电流 − 速度环输出）标准差 {r['ff_std']:.3f} A")
    if r["ff_std"] > 0.1:
        print("  前馈那份跳得多：J 不是 0 时斜坡跟一步一步写的目标，在加速、减速之间来回切（见文件开头），"
              "加 --inertia 0 再跑一次对比")


# ---------- 存数据、汇总、画图 ----------

def save_csv(path, axis, samples):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["step", "tick", "mode", "cmd", "target", "fb", "fb_rate", "enc_deg", "enc_rate", "speed_target",
                    "speed_out", "I_int", "current", "other_current", "imu_yaw", "imu_pitch", "imu_yaw_rate",
                    "imu_pitch_rate"])
        other = "pitch" if axis == "yaw" else "yaw"
        for s in samples:
            a = s[axis]
            fb, rate = feedback(s, axis)
            # 另一个轴的电流每 4 个采样读一次；测 yaw 时 mode、cmd、imu 也是，中间几行是最近一次的值
            # （阶跃时 cmd 那一列会晚几个采样才变）。测 pitch 时这几个每个采样都读。正弦时 cmd 是电脑这一次写的
            w.writerow([s["mark"], s["tick"], s["mode"], f"{s['cmd'][axis]:.3f}", f"{a['target']:.3f}", f"{fb:.4f}",
                        f"{rate:.2f}", f"{a['angle']:.3f}", f"{a['rate']:.2f}", f"{a['speed_pid']['target']:.2f}",
                        f"{a['speed_pid']['out']:.4f}", f"{a['speed_pid']['Ki'] * a['speed_pid']['integral']:.4f}",
                        f"{a['current']:.4f}", f"{s[other]['current']:.4f}", f"{s['imu']['yaw'][0]:.4f}",
                        f"{s['imu']['pitch'][0]:.4f}", f"{s['imu']['yaw'][1]:.3f}", f"{s['imu']['pitch'][1]:.3f}"])


def append_summary(rows):
    """每段一行追加进 logs/pid_step_log.csv；文件已经有表头就按它的列写（以后加了列，旧文件照样能追加）。"""
    if not rows:
        return
    os.makedirs(gw.LOG_DIR, exist_ok=True)
    fields = list(SUMMARY_FIELDS)
    new = not os.path.exists(SUMMARY_CSV) or os.path.getsize(SUMMARY_CSV) == 0
    if not new:
        with open(SUMMARY_CSV, newline="", encoding="utf-8") as f:
            fields = next(csv.reader(f), fields)
    with open(SUMMARY_CSV, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        if new:
            w.writeheader()
        w.writerows(rows)


def fmt_num(value):
    return "" if value is None else f"{value:.4g}"


def step_row(base, r):
    j = r.get("inertia")
    return dict(base, kind="step", step_deg=f"{r['dir'] * r['travel']:.3f}", clamped=int(r["clamped"]),
                t90_ms=fmt_num(r["t90"]), overshoot_deg=f"{r['overshoot']:.4f}", settle_ms=fmt_num(r["settle"]),
                e_end_deg=f"{r['e_end']:.4f}", i_noise_a=f"{r['I_noise']:.4f}", i_peak_a=f"{r['I_peak']:.4f}",
                sat_ms=f"{r['sat_ms']:.0f}", stuck_ms=f"{r['stuck_ms']:.0f}", j_kgm2="" if j is None else f"{j['J']:.5f}")


def sine_row(base, amp, freq, r):
    return dict(base, kind="sine", sine_amp_deg=f"{amp:g}", sine_hz=f"{freq:g}", e_rms_deg=f"{r['e_rms']:.4f}",
                e_max_deg=f"{r['e_max']:.4f}", gain=f"{r['gain']:.4f}", lag_ms=f"{r['lag_ms']:.2f}",
                i_peak_a=f"{r['I_peak']:.4f}", sat_ms=f"{r['sat_ms']:.0f}")


def read_summary():
    if not os.path.exists(SUMMARY_CSV):
        return []
    with open(SUMMARY_CSV, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def run_title(name, rows=None):
    """csv 文件名 → 那次的轴、模式、增益（从汇总表里找），找不到就只给文件名。"""
    for r in (read_summary() if rows is None else rows):
        if r.get("csv") == name:
            return (f"{r['axis']} 模式{r['mode']}  速度环 Kp {r['speed_kp']} Ki {r['speed_ki']}  角度环 Kp {r['angle_kp']}"
                    f"  J {r['inertia']}  限幅 {r['current_limit']} A    {name}")
    return name


HISTORY_LEFT = (("时间", 13), ("轴", 6), ("模式", 5), ("速度环Kp/Ki", 16), ("角度Kp", 8), ("J", 8), ("限幅", 6))
HISTORY_RIGHT = (("幅度", 8), ("段", 4), ("到90%", 9), ("超调", 8), ("稳定", 13), ("|末误差|", 10), ("抖动", 9),
                 ("J估计", 8))


def history(args):
    rows = read_summary()
    if not rows:
        sys.exit(f"还没有汇总（{SUMMARY_CSV}）：先跑一次阶跃或正弦。")
    if args.axis:
        rows = [r for r in rows if r["axis"] == args.axis]
    runs = {}
    for r in rows:
        runs.setdefault(r["csv"], []).append(r)

    def mean(values):
        values = [float(v) for v in values if v not in ("", None)]
        return None if not values else sum(values) / len(values)

    print(table_row([n for n, _ in HISTORY_LEFT], HISTORY_LEFT) + "| "
          + table_row([n for n, _ in HISTORY_RIGHT], HISTORY_RIGHT))
    for key in list(runs)[-args.n:]:
        group = runs[key]
        f0 = group[0]
        left = table_row([f0["time"][5:16], f0["axis"], f0["mode"], f"{f0['speed_kp']}/{f0['speed_ki']}",
                          f0["angle_kp"], f0["inertia"], f0["current_limit"]], HISTORY_LEFT)
        lines = []
        sizes = {}
        for r in group:
            if r["kind"] == "step":
                sizes.setdefault(round(abs(float(r["step_deg"])), 1), []).append(r)
        for size, rs in sizes.items():
            t90, overshoot, j = (mean(r[k] for r in rs) for k in ("t90_ms", "overshoot_deg", "j_kgm2"))
            settled = [r["settle_ms"] for r in rs if r["settle_ms"]]
            settle = "—" if not settled else f"{mean(settled):.0f}ms"
            if len(settled) < len(rs):
                settle += f"({len(rs) - len(settled)}没稳)"
            e_end = mean(abs(float(r["e_end_deg"])) for r in rs)
            noise = mean(r["i_noise_a"] for r in rs)
            lines.append(table_row([f"±{size:g}°", str(len(rs)), "—" if t90 is None else f"{t90:.0f}ms",
                                    f"{overshoot:.2f}°", settle, f"{e_end:.3f}°", f"{noise:.3f}A",
                                    "—" if j is None else f"{j:.4f}"], HISTORY_RIGHT))
        for r in group:
            if r["kind"] == "sine":
                lines.append(f"正弦 ±{r['sine_amp_deg']}° {r['sine_hz']} Hz：误差 RMS {float(r['e_rms_deg']):.3f}°、"
                             f"最大 {float(r['e_max_deg']):.3f}°，幅值比 {float(r['gain']):.3f}，"
                             f"落后 {float(r['lag_ms']):.1f} ms")
        for k, text in enumerate(lines):
            print((left if k == 0 else " " * gw.text_width(left)) + "| " + text)


def load_pyplot(show):
    """matplotlib 的 pyplot，设好中文字体；没装返回 None。show 为 False 时用 Agg，只存图、不开窗口。"""
    try:
        import matplotlib
        if not show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("画图要 matplotlib：pip install matplotlib")
        return None
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    return plt


def plot_csv(path, title=None, show=True):
    """画一次测试的波形：角度、角速度、电流三张图，存成和 csv 同名的 png。"""
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        print("csv 里没有数据，不画")
        return None
    plt = load_pyplot(show)
    if plt is None:
        return None
    t0 = int(rows[0]["tick"])
    t = [(int(r["tick"]) - t0) / 1000.0 for r in rows]

    def col(name):
        return [float(r[name]) for r in rows]

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(12, 8.5))
    ax1.plot(t, col("cmd"), "--", color="0.6", lw=1, label="指令")
    ax1.plot(t, col("target"), lw=1.2, label="斜坡后的目标")
    ax1.plot(t, col("fb"), lw=1.2, label="反馈（PID 用的）")
    if any(r["mode"] == "2" for r in rows):
        # 模式 2 的反馈是 IMU 角，和编码器角差一个常数：平移到同一个起点再画，两条线分开的地方就是齿隙、弹性
        enc, fb = col("enc_deg"), col("fb")
        ax1.plot(t, [wrap180(e - enc[0]) + fb[0] for e in enc], lw=0.8, alpha=0.8, label="编码器角（平移到同一起点）")
    ax1.set_ylabel("角度（°）")
    ax2.plot(t, col("speed_target"), lw=1, label="速度环目标（含前馈）")
    ax2.plot(t, col("fb_rate"), lw=1, label="反馈角速度")
    ax2.set_ylabel("角速度（°/s）")
    ax3.plot(t, col("current"), lw=1, label="发给电机的电流")
    ax3.plot(t, col("speed_out"), lw=1, label="其中速度环输出（其余是前馈）")
    ax3.plot(t, col("I_int"), lw=1, label="速度环里积分那份")
    ax3.plot(t, col("other_current"), lw=0.7, color="0.6", label="另一个轴的电流")
    ax3.set_ylabel("电流（A）")
    ax3.set_xlabel("时间（s）")
    prev = rows[0]["step"]
    for ti, r in zip(t, rows):
        if r["step"] != prev:
            for ax in (ax1, ax2, ax3):
                ax.axvline(ti, color="0.8", lw=0.8, zorder=0)
            prev = r["step"]
    for ax in (ax1, ax2, ax3):
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8)
    fig.suptitle(title or os.path.basename(path), fontsize=10)
    fig.tight_layout()
    png = os.path.splitext(path)[0] + ".png"
    fig.savefig(png, dpi=110)
    print(f"图：{png}")
    if show:
        plt.show()
    plt.close(fig)
    return png


# ---------- 测 ----------

def countdown(axis, seconds=3):
    """云台要自己动之前打醒目的提示和倒计时，改增益也放在它后面。这时还没往板子写东西，Ctrl+C 直接退出。"""
    print(f"\n====== 停，别碰云台：{seconds} 秒后 {axis} 自己动，要停按 Ctrl+C ======", flush=True)
    try:
        for k in range(seconds, 0, -1):
            print(f"  {k} ...", flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        sys.exit("Ctrl+C，什么都没改，云台没动")
    print(f"====== {axis} 开始动了，别碰 ======\n", flush=True)


def motion_done(bench, axis, timeout_s=3.0):
    """动完以后等这个轴停在目标上（斜坡走完、离目标 0.5° 以内超过 200 ms）才说可以动手：
    静摩擦大时会停在半路，积分攒够了还会自己再动。Ctrl+C 不等。"""
    end = time.perf_counter() + timeout_s
    since = None
    try:
        while True:
            s = bench.sampler.read()
            if s["mode"] == 0:
                text = "云台在模式 0（无力），可以动手了"
                break
            pid = s[axis]["angle_pid"]
            err = pid["target"] - pid["actual"]
            if s[axis]["ramp"] == 0.0 and abs(err) <= 0.5:
                since = s["tick"] if since is None else since
                if s["tick"] - since >= 200:
                    text = "动完了，可以动手了（云台还在闭环）"
                    break
            else:
                since = None
            if time.perf_counter() > end:
                text = f"{axis} 停在离目标 {err:+.1f}° 的地方，积分攒够了会自己再动，先别碰"
                break
    except KeyboardInterrupt:
        bench.reconnect()
        text = "不等了：没确认停在目标上，先别碰"
    print(f"\n====== {text} ======\n", flush=True)


def run_steps(bench, args, guard, offset, start_cmd, ramp, accel):
    plan = []
    for size in args.steps:
        for _ in range(args.repeat):
            plan += [(start_cmd + size, size), (start_cmd, -size)]
    samples, segments, reason = [], [], None
    try:
        if bench.changed:
            samples += bench.record(guard, 0.5, 0.0, "settle")
        last = samples[-1] if samples else bench.sampler.read()
        for k, (cmd, size) in enumerate(plan):
            first = last[args.axis]["target"]
            bench.write_test_f32(offset, cmd)
            part = bench.record(guard, args.hold, profile_ms(abs(size), ramp, accel) + 100.0, k)
            samples += part
            segments.append((cmd, part, first))
            last = part[-1]
    except Trip as trip:
        reason, part = trip.args[0]
        samples += part
    except KeyboardInterrupt:
        reason = "Ctrl+C"
        bench.reconnect()
    return samples, segments, reason


def run_sine(bench, args, guard, offset, center, axis):
    amp, freq = args.sine
    period = 1.0 / freq
    total = (args.cycles + 1) * period
    samples, reason = [], None
    try:
        if bench.changed:
            samples += bench.record(guard, 0.5, 0.0, "settle")
        t_start = time.perf_counter()
        while True:
            t = time.perf_counter() - t_start
            done = t >= total
            cmd = center if done else center + amp * min(1.0, t / period) * math.sin(2.0 * math.pi * freq * t)
            bench.write_test_f32(offset, cmd)
            s = bench.sampler.read()
            s["mark"] = "sine"
            s["cmd"] = dict(s["cmd"], **{axis: cmd})
            s["pc_t"] = t
            samples.append(s)
            bench.check(guard, s, True, "sine", samples)
            if done:
                break
        samples += bench.record(guard, 1.0, 0.0, "sine_end")
    except Trip as trip:
        reason, part = trip.args[0]
        if part is not samples:
            samples += part
    except KeyboardInterrupt:
        reason = "Ctrl+C"
        bench.reconnect()
    return samples, reason


def sine_problem(args, a, ramp, accel, center):
    """正弦能不能跑，不能就返回原因。a 是被测轴（unpack_axis 的结果）。"""
    amp, freq = args.sine
    w = 2.0 * math.pi * freq
    if amp <= 0.0 or not 0.0 < freq <= SINE_MAX_HZ:
        return f"正弦的幅值要大于 0、频率在 0 ~ {SINE_MAX_HZ:g} Hz"
    if args.cycles < 1:
        return "--cycles 至少 1"
    if amp * w > SINE_MARGIN * ramp * 1000.0:
        return (f"峰值速度 {amp * w:.0f}°/s 超过斜坡最大速度 {ramp * 1000:g}°/s 的 {SINE_MARGIN:.0%}，斜坡会把正弦削平："
                "减小幅值或频率")
    if accel and amp * w * w > SINE_MARGIN * accel:
        return (f"峰值加速度 {amp * w * w:.0f}°/s² 超过斜坡最大加速度 {accel:g}°/s² 的 {SINE_MARGIN:.0%}，"
                "斜坡会把正弦削平：减小幅值或频率")
    if a["max_deg"] - a["min_deg"] < 360.0:
        # 限位是编码器角；模式 2 的目标是 IMU 角，先按现在两者的差换过去（四连杆传动比不是 1，只是估）
        mid = center - wrap180(a["angle_pid"]["actual"] - a["angle"])
        if not (a["min_deg"] + 0.5 <= mid - amp and mid + amp <= a["max_deg"] - 0.5):
            return (f"正弦按编码器角是 {mid - amp:+.1f} ~ {mid + amp:+.1f}°，出了软限位 {a['min_deg']:g} ~ {a['max_deg']:g}"
                    "（各留 0.5°）：减小幅值，或者先把目标挪到中间")
    return None


def main():
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    if len(sys.argv) > 1 and sys.argv[1] in ("history", "plot"):
        sub = argparse.ArgumentParser(prog=f"pid_step.py {sys.argv[1]}")
        if sys.argv[1] == "history":
            sub.add_argument("axis", nargs="?", choices=("yaw", "pitch"), help="只看这个轴")
            sub.add_argument("-n", type=int, default=10, help="最近几次（默认 10）")
            history(sub.parse_args(sys.argv[2:]))
        else:
            sub.add_argument("csv", nargs="?", help="不写就是 logs/pid_step/ 里最新的那个")
            sub.add_argument("--no-show", action="store_true", help="只存 png，不弹窗口")
            a = sub.parse_args(sys.argv[2:])
            path = a.csv
            if path is None:
                files = sorted(glob.glob(os.path.join(STEP_DIR, "*.csv")))
                if not files:
                    sys.exit(f"{STEP_DIR} 里没有 csv")
                path = files[-1]
            plot_csv(path, run_title(os.path.basename(path)), show=not a.no_show)
        return

    parser = argparse.ArgumentParser(description="云台阶跃 / 正弦测试（调 PID 用）；另有 history、plot 两个子命令")
    parser.add_argument("axis", choices=("yaw", "pitch"))
    parser.add_argument("steps", type=float, nargs="*", help="阶跃幅度（度），可以给几个：每个先 +step 再 −step 回来")
    parser.add_argument("--sine", type=float, nargs=2, metavar=("AMP", "HZ"), help="跟正弦：幅值（度）、频率（Hz）")
    parser.add_argument("--cycles", type=int, default=3, help="正弦算几个周期（默认 3，前面另有 1 个周期加幅值）")
    parser.add_argument("--hold", type=float, default=2.5, help="阶跃每段看几秒")
    parser.add_argument("--repeat", type=int, default=1, help="每个幅度来回几趟")
    parser.add_argument("--speed-kp", type=float)
    parser.add_argument("--speed-ki", type=float)
    parser.add_argument("--angle-kp", type=float)
    parser.add_argument("--inertia", type=float, help="加速度前馈用的转动惯量（kg·m²），0 是不加")
    parser.add_argument("--detail", action="store_true", help="每段另打详细结果")
    parser.add_argument("--trace", action="store_true", help="每段打一张按时间的表（带 --detail）")
    parser.add_argument("--plot", action="store_true", help="测完画波形（存 png、弹窗口）")
    parser.add_argument("--elf", default=gw.DEFAULT_ELF)
    parser.add_argument("--openocd", default=gw.DEFAULT_OPENOCD)
    parser.add_argument("--cfg", default=gw.DEFAULT_CFG)
    parser.add_argument("--port", type=int, default=6666)
    args = parser.parse_args()
    if bool(args.steps) == bool(args.sine):
        parser.error("给阶跃幅度（可以几个）或者 --sine 幅值 频率，二选一")
    if any(abs(x) < 0.01 for x in args.steps):
        parser.error("阶跃幅度不能是 0")
    if args.repeat < 1 or args.hold <= 0.0:
        parser.error("--repeat 至少 1，--hold 要是正数")
    if args.inertia is not None and not 0.0 <= args.inertia <= gw.INERTIA_MAX:
        parser.error(f"--inertia 要在 0 ~ {gw.INERTIA_MAX:g} kg·m²")

    bench = Bench(args)
    try:
        run(bench, args)
    finally:
        bench.close()


def run(bench, args):
    s = bench.state()
    problems = gw.layout_problems(s)
    if problems:
        sys.exit("ELF 和板子里的程序对不上（是不是重新编译后没烧？）：\n  " + "\n  ".join(problems))
    test = struct.unpack(gw.TEST_FORMAT, bench.ocd.read_bytes(*bench.symbols["gimbal_test"]))
    if s["mode"] not in (1, 2) or s["lock"] != 0 or test[0] != s["mode"]:
        sys.exit(f"云台要先在模式 1 或 2、没锁住（现在指令 {test[0]}、实际 {s['mode']}、锁 {s['lock']}）")
    if test[6] != 0.0 or test[7] != 0.0:
        sys.exit("gimbal_test 的方波开着（yaw_square_deg / pitch_square_deg 不是 0），先关掉")
    axis = args.axis
    a = s if axis == "yaw" else s["pitch"]
    limit = a["speed_pid"]["outMax"]
    defines = gw.read_defines()
    ramp = defines.get("GIMBAL_RAMP_DEG_PER_MS", 0.1)
    accel = defines.get("GIMBAL_RAMP_ACCEL_DPS2")
    kt = gw.read_define(os.path.join("App", "gimbal", "gimbal.c"), "GIMBAL_KT_NM_PER_A")
    offset = gw.TEST_YAW_OFFSET if axis == "yaw" else gw.TEST_PITCH_OFFSET
    start_cmd = test[1] if axis == "yaw" else test[2]
    mode = s["mode"]
    if args.sine:
        problem = sine_problem(args, a, ramp, accel, start_cmd)
        if problem:
            sys.exit(problem)

    countdown(axis)
    bench.apply_gains(axis, {"speed_kp": args.speed_kp, "speed_ki": args.speed_ki, "angle_kp": args.angle_kp,
                             "inertia": args.inertia})
    s = bench.state()
    a = s if axis == "yaw" else s["pitch"]
    gains = {"speed_kp": a["speed_pid"]["Kp"], "speed_ki": a["speed_pid"]["Ki"], "angle_kp": a["angle_pid"]["Kp"],
             "inertia": a["inertia"]}
    print(f"{axis} 现在的增益：速度环 Kp {gains['speed_kp']:g} Ki {gains['speed_ki']:g}，角度环 Kp {gains['angle_kp']:g}，"
          f"加速度前馈的 J {gains['inertia']:g} kg·m²；电流限幅 {limit:g} A；模式 {mode}")
    if bench.changed:
        print("  这次改之前：" + "，".join(f"{k} {v:g}" for k, v in bench.changed.items()))

    guard = Guard(axis, limit)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    if args.sine:
        samples, reason = run_sine(bench, args, guard, offset, start_cmd, axis)
        segments = []
        name = f"{stamp}_{axis}_sine_{args.sine[0]:g}_{args.sine[1]:g}.csv"
    else:
        samples, segments, reason = run_steps(bench, args, guard, offset, start_cmd, ramp, accel)
        name = f"{stamp}_{axis}_" + "_".join(f"{x:g}" for x in args.steps) + ".csv"
    os.makedirs(STEP_DIR, exist_ok=True)
    path = os.path.join(STEP_DIR, name)
    save_csv(path, axis, samples)
    motion_done(bench, axis)

    base = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "csv": name, "axis": axis, "mode": mode,
            "speed_kp": f"{gains['speed_kp']:g}", "speed_ki": f"{gains['speed_ki']:g}",
            "angle_kp": f"{gains['angle_kp']:g}", "inertia": f"{gains['inertia']:g}", "current_limit": f"{limit:g}"}
    summary = []
    print()
    if args.sine:
        if reason:
            print("正弦没测完，不算结果")
        else:
            r = analyze_sine(samples, axis, args.sine[0], args.sine[1], args.cycles, limit)
            print_sine(r, args.sine[0], args.sine[1], args.cycles, mode)
            if r is not None:
                summary.append(sine_row(base, args.sine[0], args.sine[1], r))
    else:
        results = []
        prev = start_cmd
        for cmd, part, first in segments:
            r = analyze(part, axis, cmd, first, limit, ramp, accel)
            if r is not None:
                r["inertia"] = estimate_inertia(r, ramp, accel, kt)
                summary.append(step_row(base, r))
            results.append((cmd - prev, r))
            if args.detail or args.trace:
                print_result(r, f"{cmd - prev:+.2f}°", mode, args.hold * 1000.0, args.trace)
                print()
            prev = cmd
        if results:
            print(f"汇总（{axis}，模式 {mode}，速度环 Kp {gains['speed_kp']:g} Ki {gains['speed_ki']:g}，"
                  f"角度环 Kp {gains['angle_kp']:g}，J {gains['inertia']:g}）：")
            print_summary(results, axis, gains["inertia"], kt)
    append_summary(summary)
    print()
    if reason:
        print(f"!! 没测完：{reason}")
    s = bench.state()
    a = s if axis == "yaw" else s["pitch"]
    print(f"结束时 {axis} 的增益：速度环 Kp {a['speed_pid']['Kp']:g} Ki {a['speed_pid']['Ki']:g}，"
          f"角度环 Kp {a['angle_pid']['Kp']:g}，加速度前馈的 J {a['inertia']:g} kg·m²；实际模式 {s['mode']}")
    changes = gw.config_changes(s, defines)
    if changes:
        print("板子上和 gimbal_config.h 不一样的：" + "，".join(f"{m} {b:g}（源码 {c:g}）" for m, b, c in changes)
              + "。调好了在 gimbal_watch.py 里输入 save 写回源码")
    print(f"csv：{path}" + (f"；这几段的结果追加进了 {SUMMARY_CSV}" if summary else ""))
    if args.plot and samples:
        plot_csv(path, run_title(name, summary))


if __name__ == "__main__":
    main()
