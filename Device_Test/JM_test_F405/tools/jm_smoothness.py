#!/usr/bin/env python3
"""JM_test_F405 电机平顺性 / 顿挫诊断脚本（不改固件，经 OpenOCD 闭环低速恒速并高频采样）。

用途：
    针对 RS02 本体 + 7.75:1 行星减速器 + YHorizon-JM 驱动板，在不修改固件的前提下，
    通过 OpenOCD 实时读取 jm_motor.position_rad / feedback_tick 并写 jm_test_current_a，
    完成三段测试：
      1. fwd_base : 正向低速恒速（基准 Kp / Ki）
      2. rev_base : 反向低速恒速（基准 Kp / Ki，核对正反摩擦对称性与同角度波形相关性）
      3. fwd_2ki  : 正向低速恒速（双倍 Ki，识别大静摩擦下的粘滑 stick-slip 振荡）

    采样结果整段保存为 CSV，随后自动完成：
      - CAN 反馈周期稳定性检查（排除通信丢帧导致的伪顿挫）
      - 起转电流、稳态动摩擦均值、速度与电流波动指标统计
      - 输出轴角度域与电机轴角度域（×减速比）重采样 + 阶次频谱分析（Order Analysis）
      - 正反转同角度波形相关性计算、基准 Ki vs 2×Ki 粘滑对比
      - 自动输出 4 合 1 诊断图（PNG）

用法（任意目录下均可直接运行，写绝对路径）：
    python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_smoothness.py
    python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_smoothness.py --id 4 --vel 1.0 --turns 2.0
    python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_smoothness.py --analyze <已有CSV路径>
"""

import argparse
import csv
import math
import os
import struct
import sys
import time
from datetime import datetime

# 按脚本自身位置定位工程目录与 jm_watch 模块，不依赖当前工作目录
HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(HERE)
DEFAULT_OUT_DIR = os.path.join(PROJECT_DIR, "logs")

if HERE not in sys.path:
    sys.path.insert(0, HERE)

import jm_watch

try:
    import numpy as np
except ImportError:
    np = None

# 脚本侧安全上限，略低于固件 robot.c 的 ±1.0 A / 6.0 rad/s 保护阈值
SCRIPT_CURRENT_LIMIT_MAX = 0.95
SCRIPT_SPEED_ABORT_RAD_S = 5.0
FEEDBACK_TIMEOUT_MS = 100
STALL_ABORT_SEC = 2.0
MOTOR_STRUCT_WORDS = 8  # JM_Motor_t 固定 32 字节（8 个 uint32）

CSV_FIELDS = [
    "host_s",
    "tick_ms",
    "fb_tick_ms",
    "phase",
    "target_vel_rad_s",
    "pos_rad",
    "motor_pos_rad",
    "vel_raw_rad_s",
    "vel_ctrl_rad_s",
    "cmd_a",
    "out_a",
    "fault",
    "warning",
]


def float_to_u32(val):
    """将 Python float 转为 IEEE-754 小端 uint32，用于 OpenOCD 32 位写内存。"""
    return struct.unpack("<I", struct.pack("<f", float(val)))[0]


def fast_step_tcl(ocd, motor_addr, tick_addr, current_addr=None, current_a=None):
    """单条 TCL 命令完成（可选写电流 + 读 jm_motor 与 uwTick），尽量提高采样率。"""
    cmds = ["set _t [target current]"]
    if current_addr is not None and current_a is not None:
        raw_i = float_to_u32(current_a)
        cmds.append(f"$_t write_memory 0x{current_addr:08x} 32 {{0x{raw_i:08x}}}")
    cmds.append(
        f"concat [$_t read_memory 0x{motor_addr:08x} 32 {MOTOR_STRUCT_WORDS}] "
        f"[$_t read_memory 0x{tick_addr:08x} 32 1]"
    )
    reply = ocd._checked("; ".join(cmds))
    words = [int(v, 0) for v in reply.split()]
    if len(words) != MOTOR_STRUCT_WORDS + 1:
        raise RuntimeError(f"批量读取长度异常：期望 {MOTOR_STRUCT_WORDS + 1} 字，实际 {len(words)} 字")

    raw_motor = b"".join(w.to_bytes(4, "little") for w in words[:MOTOR_STRUCT_WORDS])
    motor = struct.unpack(jm_watch.MOTOR_FORMAT, raw_motor)
    tick = words[MOTOR_STRUCT_WORDS]
    return {
        "id": motor[0],
        "drv_enable": motor[1],
        "out_a": motor[2],
        "driving": motor[3],
        "sequence": motor[4],
        "pos": motor[6],
        "vel_raw": motor[7],
        "fb_tick": motor[8],
        "fault": motor[9],
        "warning": motor[10],
        "tick": tick,
    }


def query_gear_ratio(ocd, symbols, node):
    """读取 GET_CURRENT_CONFIG 第 2 页中的固件减速比与 Kt，读不到返回 None。"""
    since = jm_watch.rx_count(ocd, symbols)
    seq = jm_watch.send_mgmt(ocd, symbols, node, jm_watch.CMD_GET_CURRENT_CONFIG, 2)

    def match(f):
        return (
            (f[0] == jm_watch.ID_CURRENT_CONFIG + node and f[1] == 8 and f[2][0] == 2 and f[2][1] == seq)
            or jm_watch.is_ack(f, node, jm_watch.CMD_GET_CURRENT_CONFIG, seq)
        )

    frame = jm_watch.wait_frame(ocd, symbols, since, match)
    if frame is None or frame[0] == jm_watch.ID_ACK + node:
        return None
    kt_raw, ratio_raw, ext_caps = struct.unpack("<HHH", bytes(frame[2][2:8]))
    return kt_raw * 0.001, ratio_raw * 0.01, ext_caps


def safe_disable(ocd, symbols):
    """安全停桥：先将 jm_test_enable 清 0，再将目标电流清 0。"""
    ocd.write(symbols["jm_test_enable"][0], 8, [0])
    ocd.write(symbols["jm_test_current_a"][0], 32, [0])


def run_velocity_phase(
    ocd,
    symbols,
    phase_name,
    target_vel,
    turns,
    gear_ratio,
    kp,
    ki,
    current_limit,
    vel_tau,
    max_duration,
    t0_host,
):
    """执行单段低速恒速闭环并记录高频原始数据。

    控制策略：
      - 速度反馈采用高分辨率 position_rad 对 feedback_tick 的差分再经一阶低通滤波，
        规避 0x300 速度字段 0.1 rad/s 的量化台阶；
      - PI 带条件积分抗饱和；
      - 实时监测 CAN 超时、电机故障、超速和长时间堵转，异常立即停桥。
    """
    motor_addr = symbols["jm_motor"][0]
    tick_addr = symbols["uwTick"][0]
    enable_addr = symbols["jm_test_enable"][0]
    current_addr = symbols["jm_test_current_a"][0]

    target_travel = turns * 2.0 * math.pi
    direction = 1.0 if target_vel >= 0.0 else -1.0

    # 启动前先清零电流再使能，避免残留上一阶段电流跳变
    ocd.write(current_addr, 32, [0])
    ocd.write(enable_addr, 8, [1])

    first = fast_step_tcl(ocd, motor_addr, tick_addr)
    start_pos = first["pos"]
    prev_pos = first["pos"]
    prev_fb_tick = first["fb_tick"]
    prev_host = time.perf_counter()

    # 用滑窗历史点算速度差分（目标窗口 >= 15 ms），抑制 1 ms 反馈时刻抖动
    pos_hist = [(first["fb_tick"], first["pos"])]
    vel_filt = 0.0
    integral = 0.0
    cmd_a = 0.0
    stall_start = None
    last_print = prev_host
    rows = []

    print(
        f"\n>>> 开始阶段 [{phase_name}]：目标速度 {target_vel:+.2f} rad/s，"
        f"目标转角 {turns:.2f} 圈（{target_travel:.2f} rad），Kp={kp:.3f}，Ki={ki:.3f}"
    )

    try:
        while True:
            now_host = time.perf_counter()
            dt_loop = now_host - prev_host
            if dt_loop <= 0.0:
                dt_loop = 1e-4
            prev_host = now_host

            sample = fast_step_tcl(ocd, motor_addr, tick_addr, current_addr, cmd_a)

            # 安全检查：故障、离线、超速立即中止
            if sample["fault"] != 0:
                names = jm_watch.bit_names(sample["fault"], jm_watch.FAULT_BITS)
                raise RuntimeError(
                    f"阶段 {phase_name} 触发电机故障 0x{sample['fault']:04X}（{names or '未知'}），已停桥。"
                    "若为 1.8 固件超时故障，请先运行 jm_watch.py clear"
                )
            fb_age = max(0, sample["tick"] - sample["fb_tick"])
            if sample["fb_tick"] == 0 or fb_age > FEEDBACK_TIMEOUT_MS:
                raise RuntimeError(f"阶段 {phase_name} 电机反馈超时（{fb_age} ms 未更新），已停桥。")
            if abs(sample["vel_raw"]) > SCRIPT_SPEED_ABORT_RAD_S:
                raise RuntimeError(
                    f"阶段 {phase_name} 检测到超速（{sample['vel_raw']:+.2f} rad/s > {SCRIPT_SPEED_ABORT_RAD_S}），已停桥。"
                )

            # 仅当收到新反馈帧时更新速度估计，消除同帧重复读导致的 0 速度假值
            fb_tick = sample["fb_tick"]
            pos = sample["pos"]
            if fb_tick != prev_fb_tick:
                pos_hist.append((fb_tick, pos))
                # 丢弃过旧的历史点，保留约 60 ms 窗口
                while len(pos_hist) > 2 and (fb_tick - pos_hist[1][0]) >= 15:
                    pos_hist.pop(0)
                dt_fb_ms = fb_tick - pos_hist[0][0]
                if dt_fb_ms >= 5:
                    vel_inst = (pos - pos_hist[0][1]) / (dt_fb_ms * 0.001)
                    # 一阶低通滤波平滑控制用速度，时间常数 vel_tau（默认 15 ms）
                    dt_step = max(1, fb_tick - prev_fb_tick) * 0.001
                    alpha = dt_step / (vel_tau + dt_step)
                    vel_filt += alpha * (vel_inst - vel_filt)
                prev_pos = pos
                prev_fb_tick = fb_tick

            # PI 速度环 + 条件抗积分饱和
            err = target_vel - vel_filt
            unsat = kp * err + integral
            # 未饱和，或误差方向有助于退出饱和时，才继续积分
            if abs(unsat) < current_limit or (unsat * err < 0.0):
                integral += ki * err * dt_loop
                integral = max(-current_limit, min(current_limit, integral))
            cmd_a = max(-current_limit, min(current_limit, kp * err + integral))

            rows.append(
                {
                    "host_s": round(now_host - t0_host, 6),
                    "tick_ms": sample["tick"],
                    "fb_tick_ms": fb_tick,
                    "phase": phase_name,
                    "target_vel_rad_s": target_vel,
                    "pos_rad": pos,
                    "motor_pos_rad": pos * gear_ratio,
                    "vel_raw_rad_s": sample["vel_raw"],
                    "vel_ctrl_rad_s": vel_filt,
                    "cmd_a": cmd_a,
                    "out_a": sample["out_a"],
                    "fault": sample["fault"],
                    "warning": sample["warning"],
                }
            )

            travel = (pos - start_pos) * direction
            elapsed = now_host - (t0_host + rows[0]["host_s"])

            # 堵转保护：电流顶满且几乎不动持续超过 STALL_ABORT_SEC
            if abs(cmd_a) >= current_limit * 0.98 and abs(vel_filt) < 0.05:
                if stall_start is None:
                    stall_start = now_host
                elif now_host - stall_start > STALL_ABORT_SEC:
                    raise RuntimeError(
                        f"阶段 {phase_name} 在电流上限 {current_limit:.2f} A 下堵转超过 {STALL_ABORT_SEC:.1f} s，"
                        "请检查负载阻力或放宽 --current-limit。"
                    )
            else:
                stall_start = None

            if now_host - last_print >= 0.5:
                rate = len(rows) / max(elapsed, 1e-3)
                print(
                    f"  进度 {travel / target_travel * 100:5.1f}% | "
                    f"转角 {travel:5.2f}/{target_travel:.2f} rad | "
                    f"速度 {vel_filt:+.2f} rad/s | 电流 {sample['out_a']:+.3f} A | "
                    f"采样 {rate:5.1f} Hz"
                )
                last_print = now_host

            if travel >= target_travel:
                print(
                    f"<<< 阶段 [{phase_name}] 完成：共采 {len(rows)} 点，"
                    f"耗时 {elapsed:.2f} s（平均 {len(rows) / max(elapsed, 1e-3):.1f} Hz）"
                )
                break
            if elapsed >= max_duration:
                print(
                    f"<<< 阶段 [{phase_name}] 达到最大时长 {max_duration:.1f} s 提前结束："
                    f"实际转角 {travel:.2f} rad，共采 {len(rows)} 点"
                )
                break
    finally:
        safe_disable(ocd, symbols)

    return rows


def save_csv(path, rows):
    """保存全部原始高频采样数据为 CSV。"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def load_csv(path):
    """从已有 CSV 加载数据，支持 --analyze 离线复查。"""
    rows = []
    with open(path, "r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(
                {
                    "host_s": float(r["host_s"]),
                    "tick_ms": int(float(r["tick_ms"])),
                    "fb_tick_ms": int(float(r["fb_tick_ms"])),
                    "phase": r["phase"],
                    "target_vel_rad_s": float(r["target_vel_rad_s"]),
                    "pos_rad": float(r["pos_rad"]),
                    "motor_pos_rad": float(r["motor_pos_rad"]),
                    "vel_raw_rad_s": float(r["vel_raw_rad_s"]),
                    "vel_ctrl_rad_s": float(r["vel_ctrl_rad_s"]),
                    "cmd_a": float(r["cmd_a"]),
                    "out_a": float(r["out_a"]),
                    "fault": int(float(r["fault"])),
                    "warning": int(float(r["warning"])),
                }
            )
    return rows


def analyze_phase(phase_rows, gear_ratio, trim_turns=0.30, pts_per_turn=360):
    """对单段数据做时域 + 角度域阶次分析（需 numpy）。"""
    if np is None:
        raise RuntimeError("离线分析需要 numpy，请先安装 numpy。")

    t_host = np.array([r["host_s"] for r in phase_rows], dtype=float)
    fb_tick = np.array([r["fb_tick_ms"] for r in phase_rows], dtype=float)
    pos = np.array([r["pos_rad"] for r in phase_rows], dtype=float)
    out_a = np.array([r["out_a"] for r in phase_rows], dtype=float)
    target_vel = float(phase_rows[0]["target_vel_rad_s"])
    direction = 1.0 if target_vel >= 0.0 else -1.0

    # 1. 通信与采样健康度：先去重相同 fb_tick 的重复读取点，再统计 CAN 反馈间隔
    uniq_idx = np.concatenate(([0], np.where(np.diff(fb_tick) > 0)[0] + 1))
    fb_u = fb_tick[uniq_idx]
    pos_u = pos[uniq_idx]
    out_u = out_a[uniq_idx]
    dt_fb = np.diff(fb_u) if len(fb_u) > 1 else np.array([0.0])

    total_time = max(t_host[-1] - t_host[0], 1e-6)
    sample_hz = len(phase_rows) / total_time

    # 起转电流估算：位置离开起点 0.02 rad 之前的最大绝对电流
    moved = np.where(np.abs(pos - pos[0]) >= 0.02)[0]
    breakaway_a = float(np.max(np.abs(out_a[: moved[0] + 1]))) if len(moved) > 0 else float(np.max(np.abs(out_a)))

    # 2. 按唯一反馈时刻均匀时间重采样（200 Hz），中心差分求高分辨率速度，再做 25 ms 轻平滑
    t_fb_s = (fb_u - fb_u[0]) * 0.001
    if len(t_fb_s) < 20 or t_fb_s[-1] < 0.5:
        return None
    fs_time = 200.0
    t_grid = np.arange(0.0, t_fb_s[-1], 1.0 / fs_time)
    pos_t = np.interp(t_grid, t_fb_s, pos_u)
    out_t = np.interp(t_grid, t_fb_s, out_u)
    vel_t = np.gradient(pos_t, 1.0 / fs_time)
    # 5 点（25 ms）汉宁窗平滑（边缘延拓，避免末尾边界掉零伪影），保留 20 Hz 以内动态
    win = np.hanning(7)
    win = win[1:-1]
    win /= np.sum(win)
    vel_t = np.convolve(np.pad(vel_t, 2, mode="edge"), win, mode="valid")

    # 3. 截取稳态段（去掉起步前 trim_turns 圈过渡）
    travel_t = (pos_t - pos_t[0]) * direction
    trim_rad = trim_turns * 2.0 * math.pi
    steady_mask = travel_t >= trim_rad
    if np.sum(steady_mask) < 50:
        steady_mask = np.arange(len(t_grid)) >= len(t_grid) // 4

    t_st = t_grid[steady_mask]
    pos_st = pos_t[steady_mask]
    vel_st = vel_t[steady_mask]
    out_st = out_t[steady_mask]

    # 4. 时域主频（用于基准 Ki vs 2×Ki 粘滑判别；按窗函数和做相干增益补偿）
    out_ac_t = out_st - np.mean(out_st)
    win_t = np.hanning(len(out_ac_t))
    n_fft_t = 1 << int(math.ceil(math.log2(max(len(out_ac_t) * 4, 256))))
    fft_t = np.abs(np.fft.rfft(out_ac_t * win_t, n=n_fft_t)) * (2.0 / max(np.sum(win_t), 1e-9))
    freqs_t = np.fft.rfftfreq(n_fft_t, d=1.0 / fs_time)
    # 忽略 0.2 Hz 以下直流/慢漂移，找时域主峰
    valid_f = (freqs_t >= 0.2) & (freqs_t <= 40.0)
    if np.any(valid_f):
        idx_f = np.argmax(fft_t[valid_f])
        dom_time_hz = float(freqs_t[valid_f][idx_f])
        dom_time_amp = float(fft_t[valid_f][idx_f])
    else:
        dom_time_hz, dom_time_amp = 0.0, 0.0

    # 5. 角度域均匀重采样（以单调推进角 travel_st 为横轴，每圈输出轴 pts_per_turn 点）
    # 去掉角度倒退的极少数微点，保证 np.interp 单调递增
    travel_st = (pos_st - pos_st[0]) * direction
    keep = [0]
    for i in range(1, len(travel_st)):
        if travel_st[i] > travel_st[keep[-1]] + 1e-6:
            keep.append(i)
    keep = np.array(keep, dtype=int)
    if len(keep) < 60:
        return None

    tr_m = travel_st[keep]
    pos_m = pos_st[keep]
    out_m = out_st[keep]
    vel_m = vel_st[keep]

    dtheta = (2.0 * math.pi) / pts_per_turn
    theta_grid = np.arange(0.0, tr_m[-1], dtheta)
    if len(theta_grid) < pts_per_turn // 2:
        return None

    out_ang = np.interp(theta_grid, tr_m, out_m)
    vel_ang = np.interp(theta_grid, tr_m, vel_m)
    pos_abs_grid = pos_m[0] + direction * theta_grid

    # 阶次 FFT：横轴 order = 次 / 输出轴圈（除以 gear_ratio 即电机轴阶次）；
    # 8 倍补零插值提高峰位定位精度，不改变真实频率分辨率
    n_ang = len(out_ang)
    out_ac_a = out_ang - np.mean(out_ang)
    vel_ac_a = vel_ang - np.mean(vel_ang)
    window_a = np.hanning(n_ang)
    n_fft_a = 1 << int(math.ceil(math.log2(max(n_ang * 8, 2048))))
    scale = 2.0 / max(np.sum(window_a), 1e-9)
    spec_out = np.abs(np.fft.rfft(out_ac_a * window_a, n=n_fft_a)) * scale
    spec_vel = np.abs(np.fft.rfft(vel_ac_a * window_a, n=n_fft_a)) * scale
    orders = np.fft.rfftfreq(n_fft_a, d=1.0 / pts_per_turn)

    def band_peak(spec, center, half_width):
        m = (orders >= max(0.2, center - half_width)) & (orders <= center + half_width)
        if not np.any(m):
            return 0.0, center
        sub = spec[m]
        sub_o = orders[m]
        k = int(np.argmax(sub))
        return float(sub[k]), float(sub_o[k])

    # 按有效采样率估算最高可信阶次（避免把混叠或滤波衰减区当主峰）
    mean_abs_vel = max(float(np.mean(np.abs(vel_st))), 0.1)
    max_reliable_order = min(60.0, (0.35 * sample_hz) / (mean_abs_vel / (2.0 * math.pi)))

    # 找电流阶次谱 Top 5 局部极大峰
    top_peaks = []
    valid_o = (orders >= 0.5) & (orders <= max_reliable_order)
    idxs = np.where(valid_o)[0]
    if len(idxs) >= 3:
        cand = []
        for idx in idxs[1:-1]:
            if spec_out[idx] >= spec_out[idx - 1] and spec_out[idx] >= spec_out[idx + 1]:
                cand.append((float(spec_out[idx]), float(orders[idx]), float(spec_vel[idx])))
        cand.sort(reverse=True)
        # 相距小于 0.6 阶的邻近峰只留最高的一个
        for amp_i, ord_i, amp_v in cand:
            if all(abs(ord_i - p[1]) >= 0.6 for p in top_peaks):
                top_peaks.append((amp_i, ord_i, amp_v))
            if len(top_peaks) >= 5:
                break

    # 6. 输出轴 0~360° 与电机轴 0~360° 折叠平均波形（便于正反对比与绘图）
    out_deg_bins = np.linspace(0.0, 360.0, 181)
    out_deg_centers = 0.5 * (out_deg_bins[:-1] + out_deg_bins[1:])
    ang_out_deg = np.degrees(pos_abs_grid) % 360.0
    ang_mot_deg = np.degrees(pos_abs_grid * gear_ratio) % 360.0

    def fold_profile(ang_deg, values, bins):
        prof = np.full(len(bins) - 1, np.nan)
        for bi in range(len(bins) - 1):
            m = (ang_deg >= bins[bi]) & (ang_deg < bins[bi + 1])
            if np.any(m):
                prof[bi] = float(np.mean(values[m]))
        return prof

    prof_out_i = fold_profile(ang_out_deg, out_ang, out_deg_bins)
    prof_out_v = fold_profile(ang_out_deg, vel_ang, out_deg_bins)
    prof_mot_i = fold_profile(ang_mot_deg, out_ang, out_deg_bins)
    prof_mot_v = fold_profile(ang_mot_deg, vel_ang, out_deg_bins)

    return {
        "phase": phase_rows[0]["phase"],
        "target_vel": target_vel,
        "sample_hz": sample_hz,
        "n_raw": len(phase_rows),
        "n_unique_fb": len(fb_u),
        "dt_fb_med_ms": float(np.median(dt_fb)),
        "dt_fb_max_ms": float(np.max(dt_fb)),
        "dt_fb_gt5": int(np.sum(dt_fb > 5.0)),
        "steady_turns": float(tr_m[-1] / (2.0 * math.pi)),
        "breakaway_a": breakaway_a,
        "mean_out_a": float(np.mean(out_st)),
        "std_out_a": float(np.std(out_st)),
        "p95_p05_out_a": float(np.percentile(out_st, 95) - np.percentile(out_st, 5)),
        "pp_out_a": float(np.max(out_st) - np.min(out_st)),
        "mean_vel": float(np.mean(vel_st)),
        "std_vel": float(np.std(vel_st)),
        "p95_p05_vel": float(np.percentile(vel_st, 95) - np.percentile(vel_st, 5)),
        "dom_time_hz": dom_time_hz,
        "dom_time_amp": dom_time_amp,
        "max_reliable_order": max_reliable_order,
        "key_orders": {
            "out_1x": band_peak(spec_out, 1.0, 0.35),
            "out_2x": band_peak(spec_out, 2.0, 0.35),
            "mot_1x": band_peak(spec_out, gear_ratio, 0.45),
            "mot_2x": band_peak(spec_out, 2.0 * gear_ratio, 0.55),
        },
        "top_peaks": top_peaks,
        "t_grid": t_grid,
        "vel_t": vel_t,
        "out_t": out_t,
        "orders": orders,
        "spec_out": spec_out,
        "spec_vel": spec_vel,
        "deg_centers": out_deg_centers,
        "prof_out_i": prof_out_i,
        "prof_out_v": prof_out_v,
        "prof_mot_i": prof_mot_i,
        "prof_mot_v": prof_mot_v,
    }


def profile_corr(a, b):
    """计算两条同角度折叠波形的相关系数（忽略缺失 bin）。"""
    m = np.isfinite(a) & np.isfinite(b)
    if np.sum(m) < 20:
        return None
    xa = a[m] - np.mean(a[m])
    xb = b[m] - np.mean(b[m])
    denom = float(np.linalg.norm(xa) * np.linalg.norm(xb))
    if denom < 1e-12:
        return None
    return float(np.dot(xa, xb) / denom)


def print_report(results, gear_ratio):
    """打印结构化诊断报告与初步归因提示。"""
    print("\n" + "=" * 72)
    print(f"JM 平顺性 / 顿挫诊断报告（减速比按 {gear_ratio:.2f}:1 换算电机轴阶次）")
    print("=" * 72)

    for res in results:
        ko = res["key_orders"]
        vel_pct = (res["std_vel"] / max(abs(res["mean_vel"]), 0.05)) * 100.0
        print(f"\n【阶段 {res['phase']}】目标速度 {res['target_vel']:+.2f} rad/s，稳态 {res['steady_turns']:.2f} 圈")
        print(
            f"  采样与通信：平均 {res['sample_hz']:.1f} Hz（共 {res['n_raw']} 点 / 唯一反馈 {res['n_unique_fb']} 帧），"
            f"反馈间隔中位数 {res['dt_fb_med_ms']:.1f} ms、最大 {res['dt_fb_max_ms']:.1f} ms（>5 ms 共 {res['dt_fb_gt5']} 次）"
        )
        print(
            f"  摩擦与电流：起转估算 {res['breakaway_a']:.3f} A | 稳态均值 {res['mean_out_a']:+.3f} A | "
            f"波动 std {res['std_out_a']:.3f} A，P95-P05 {res['p95_p05_out_a']:.3f} A，峰峰值 {res['pp_out_a']:.3f} A"
        )
        print(
            f"  差分速度  ：均值 {res['mean_vel']:+.3f} rad/s | 波动 std {res['std_vel']:.3f} rad/s（{vel_pct:.1f}%），"
            f"P95-P05 {res['p95_p05_vel']:.3f} rad/s | 时域主峰 {res['dom_time_hz']:.2f} Hz（{res['dom_time_amp']:.3f} A）"
        )
        print(
            f"  关键阶次（电流幅值）："
            f"输出轴 1x={ko['out_1x'][0]:.3f} A，2x={ko['out_2x'][0]:.3f} A | "
            f"电机轴 1x({gear_ratio:.2f})={ko['mot_1x'][0]:.3f} A，2x({2 * gear_ratio:.2f})={ko['mot_2x'][0]:.3f} A"
        )
        if res["top_peaks"]:
            peaks_txt = "；".join(
                f"输出轴 {o:.2f}x（电机轴 {o / gear_ratio:.2f}x）：{ai:.3f} A / {av:.3f} rad/s"
                for ai, o, av in res["top_peaks"]
            )
            print(f"  电流阶次 Top 5（有效上限 {res['max_reliable_order']:.1f} 阶）：{peaks_txt}")

    by_name = {r["phase"]: r for r in results}
    print("\n【跨段对比与初步诊断】")

    # 1. 通信健康度判断
    max_gap = max(r["dt_fb_max_ms"] for r in results)
    if max_gap > 15.0:
        print(f"  - 通信提示：采样期间出现最大 {max_gap:.1f} ms 的反馈间隔，部分速度/电流毛刺可能受 SWD 或 CAN 抖动影响。")
    else:
        print(f"  - 通信正常：所有阶段最大反馈间隔仅 {max_gap:.1f} ms，可排除 CAN 严重丢帧导致的顿挫。")

    # 2. 正反转对称性与同角度波形相关性
    if "fwd_base" in by_name and "rev_base" in by_name:
        fwd = by_name["fwd_base"]
        rev = by_name["rev_base"]
        fric_diff = abs(abs(fwd["mean_out_a"]) - abs(rev["mean_out_a"]))
        c_out = profile_corr(fwd["prof_out_i"], rev["prof_out_i"])
        c_mot = profile_corr(fwd["prof_mot_i"], rev["prof_mot_i"])
        print(
            f"  - 正反动摩擦：正向 {abs(fwd['mean_out_a']):.3f} A，反向 {abs(rev['mean_out_a']):.3f} A（差 {fric_diff:.3f} A）"
        )
        if c_out is not None and c_mot is not None:
            print(
                f"  - 正反同角度电流相关性：输出轴(0~360°) r={c_out:+.2f}，电机轴(0~360°) r={c_mot:+.2f}"
                "（|r| 接近 1 说明波动强绑定机械角度：同号偏齿槽/固定势能，反号偏周期阻力/编码器非线性）"
            )

    # 3. 基准 Ki vs 2×Ki 粘滑判别
    if "fwd_base" in by_name and "fwd_2ki" in by_name:
        f1 = by_name["fwd_base"]
        f2 = by_name["fwd_2ki"]
        freq_ratio = f2["dom_time_hz"] / max(f1["dom_time_hz"], 1e-3)
        print(
            f"  - 变 Ki 对比（粘滑排查）：基准主峰 {f1['dom_time_hz']:.2f} Hz（std {f1['std_out_a']:.3f} A） → "
            f"2×Ki 主峰 {f2['dom_time_hz']:.2f} Hz（std {f2['std_out_a']:.3f} A），频率比 {freq_ratio:.2f}"
        )
        if f1["std_out_a"] > 0.03 and (freq_ratio >= 1.25 or freq_ratio <= 0.80):
            print("    → 主波动频率随 Ki 明显移动，存在大静摩擦粘滑（stick-slip）或速度环增益偏激成分。")
        else:
            print("    → 主波动频率基本不随 Ki 变化，更偏向绑定角度的机械 / 编码器 / 电磁周期因素。")

    # 4. 关键阶次归因提示
    ref = by_name.get("fwd_base", results[0])
    ko = ref["key_orders"]
    mot_amp = max(ko["mot_1x"][0], ko["mot_2x"][0])
    out_amp = max(ko["out_1x"][0], ko["out_2x"][0])
    if mot_amp >= 0.03 and mot_amp >= out_amp * 1.2:
        print(
            f"  - 阶次重点：电机轴 1x/2x 分量突出（最高 {mot_amp:.3f} A），重点怀疑主 MT6701 磁铁偏心/气隙非线性，"
            "或转子/太阳轮偏心（装到带 BMI088 的云台时对比陀螺仪转速即可把两者彻底分开）。"
        )
    elif out_amp >= 0.03 and out_amp > mot_amp:
        print(
            f"  - 阶次重点：输出轴 1x/2x 分量突出（最高 {out_amp:.3f} A），重点排查行星减速器输出级偏心、轴承摩擦不均或安装偏载。"
        )
    elif ref["std_out_a"] < 0.025:
        print(f"  - 平顺性表现较好：稳态电流波动 std 仅 {ref['std_out_a']:.3f} A，未见明显低频顿挫。")
    else:
        print("  - 波动能量分散在非整数倍或较高阶次，请结合生成的 PNG 频谱图和时域图查看局部卡滞或高频谐波。")


def save_plot(png_path, results, gear_ratio):
    """生成 4 合 1 诊断图（时域、输出轴叠图、电机轴叠图、角度阶次谱）。"""
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("未安装 matplotlib，跳过出图（CSV 和终端分析报告已生成）。")
        return False

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    fig, axes = plt.subplots(2, 2, figsize=(14, 9), dpi=130)
    colors = {"fwd_base": "#1f77b4", "rev_base": "#d62728", "fwd_2ki": "#2ca02c"}

    # 子图 1：时域波形（各段稳态+过渡的电流与差分速度）
    ax1 = axes[0, 0]
    ax1_r = ax1.twinx()
    for res in results:
        c = colors.get(res["phase"], None)
        ax1.plot(res["t_grid"], res["out_t"], label=f"{res['phase']} 电流(A)", color=c, linewidth=1.0, alpha=0.9)
        ax1_r.plot(
            res["t_grid"], res["vel_t"], linestyle="--", color=c, linewidth=0.9, alpha=0.55, label=f"{res['phase']} 速度"
        )
    ax1.set_title("时域波形（实线：电流 A，虚线：位置差分速度 rad/s）")
    ax1.set_xlabel("各段内时间 (s)")
    ax1.set_ylabel("电流 out_a (A)")
    ax1_r.set_ylabel("差分速度 (rad/s)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right", fontsize=8)

    # 子图 2：输出轴角度域叠图（0~360°，正反去均值叠加）
    ax2 = axes[0, 1]
    for res in results:
        c = colors.get(res["phase"], None)
        y = res["prof_out_i"] - np.nanmean(res["prof_out_i"])
        ax2.plot(res["deg_centers"], y, label=f"{res['phase']} (均值 {res['mean_out_a']:+.2f}A)", color=c, linewidth=1.2)
    ax2.set_title("输出轴 0~360° 折叠电流波动（去均值，查减速器/输出级）")
    ax2.set_xlabel("输出轴机械角 (°)")
    ax2.set_ylabel("电流波动 ΔI (A)")
    ax2.set_xlim(0, 360)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8)

    # 子图 3：电机轴角度域叠图（0~360° 电机轴 = 0~46.45° 输出轴）
    ax3 = axes[1, 0]
    for res in results:
        c = colors.get(res["phase"], None)
        y = res["prof_mot_i"] - np.nanmean(res["prof_mot_i"])
        ax3.plot(res["deg_centers"], y, label=res["phase"], color=c, linewidth=1.2)
    ax3.set_title(f"电机轴 0~360° 折叠电流波动（×{gear_ratio:.2f}，查主 MT6701/转子）")
    ax3.set_xlabel("电机轴机械角 (°)")
    ax3.set_ylabel("电流波动 ΔI (A)")
    ax3.set_xlim(0, 360)
    ax3.grid(True, alpha=0.3)
    ax3.legend(fontsize=8)

    # 子图 4：角度域阶次谱
    ax4 = axes[1, 1]
    max_ord_plot = max(25.0, min(50.0, max(r["max_reliable_order"] for r in results)))
    for res in results:
        c = colors.get(res["phase"], None)
        m = (res["orders"] >= 0.3) & (res["orders"] <= max_ord_plot)
        ax4.plot(res["orders"][m], res["spec_out"][m], label=res["phase"], color=c, linewidth=1.1)
    for ord_mark, lbl in [
        (1.0, "输出1x"),
        (2.0, "输出2x"),
        (gear_ratio, f"电机1x({gear_ratio:.2f})"),
        (2.0 * gear_ratio, f"电机2x({2 * gear_ratio:.2f})"),
    ]:
        if ord_mark <= max_ord_plot:
            ax4.axvline(ord_mark, color="#666666", linestyle=":", linewidth=0.9)
            ax4.text(ord_mark + 0.15, ax4.get_ylim()[1] * 0.92, lbl, fontsize=7.5, color="#444444", rotation=90, va="top")
    ax4.set_title("电流角度域阶次谱（横轴：次 / 输出轴圈）")
    ax4.set_xlabel("输出轴阶次 (cycles / output rev)")
    ax4.set_ylabel("电流谐波幅值 (A)")
    ax4.set_xlim(0, max_ord_plot)
    ax4.grid(True, alpha=0.3)
    ax4.legend(fontsize=8)

    fig.tight_layout()
    os.makedirs(os.path.dirname(png_path), exist_ok=True)
    fig.savefig(png_path)
    plt.close(fig)
    return True


def analyze_rows_and_output(rows, gear_ratio, csv_path, make_plot=True):
    """按阶段拆分数据、打印诊断报告并可选生成 PNG 图像。"""
    phase_order = []
    grouped = {}
    for r in rows:
        p = r["phase"]
        if p not in grouped:
            phase_order.append(p)
            grouped[p] = []
        grouped[p].append(r)

    results = []
    for p in phase_order:
        res = analyze_phase(grouped[p], gear_ratio)
        if res is not None:
            results.append(res)

    if not results:
        print("有效稳态数据不足，无法完成阶次分析。")
        return

    print_report(results, gear_ratio)
    if make_plot:
        png_path = os.path.splitext(csv_path)[0] + ".png"
        if save_plot(png_path, results, gear_ratio):
            print(f"\n诊断图已保存：{png_path}")


def main():
    parser = argparse.ArgumentParser(description="JM_test_F405 电机平顺性 / 顿挫诊断脚本")
    parser.add_argument("--id", type=int, default=4, help="目标节点号（默认 4）")
    parser.add_argument("--vel", type=float, default=1.0, help="低速恒速目标输出轴转速 rad/s（默认 1.0）")
    parser.add_argument("--turns", type=float, default=2.0, help="每段输出轴旋转圈数（默认 2.0 圈）")
    parser.add_argument("--gear-ratio", type=float, default=7.75, help="减速比，用于换算电机轴阶次（默认 7.75）")
    parser.add_argument("--kp", type=float, default=0.18, help="速度环 Kp，单位 A/(rad/s)（默认 0.18）")
    parser.add_argument("--ki", type=float, default=0.60, help="速度环 Ki，单位 A/rad（默认 0.60）")
    parser.add_argument("--vel-tau", type=float, default=0.015, help="控制用速度差分滤波时间常数 s（默认 0.015）")
    parser.add_argument("--current-limit", type=float, default=SCRIPT_CURRENT_LIMIT_MAX, help="电流上限 A（默认 0.95，上限 0.95）")
    parser.add_argument("--max-sec", type=float, default=30.0, help="单段最大运行时间 s（默认 30.0）")
    parser.add_argument("--skip-ki-compare", action="store_true", help="跳过第 3 段双倍 Ki 粘滑对比")
    parser.add_argument("--no-plot", action="store_true", help="只保存 CSV 和终端报告，不生成 PNG 图")
    parser.add_argument("--out-dir", default=DEFAULT_OUT_DIR, help="CSV / PNG 输出目录（默认工程下的 logs/）")
    parser.add_argument("--analyze", metavar="CSV", help="不连板子，直接离线分析已有 CSV 文件")
    parser.add_argument("--elf", default=jm_watch.DEFAULT_ELF, help="ELF 路径（默认 build/Debug/JM_test_F405.elf）")
    parser.add_argument("--openocd", default=jm_watch.DEFAULT_OPENOCD, help="openocd.exe 路径")
    parser.add_argument("--cfg", default=jm_watch.DEFAULT_CFG, help="OpenOCD 配置文件路径")
    parser.add_argument("--port", type=int, default=6666, help="OpenOCD TCL 端口（默认 6666）")
    args = parser.parse_args()

    if args.analyze:
        if not os.path.exists(args.analyze):
            sys.exit(f"找不到 CSV：{args.analyze}")
        rows = load_csv(args.analyze)
        analyze_rows_and_output(rows, args.gear_ratio, args.analyze, make_plot=not args.no_plot)
        return

    if not (1 <= args.id <= jm_watch.NODE_ID_MAX):
        sys.exit(f"--id 应在 1~{jm_watch.NODE_ID_MAX}")
    if args.vel <= 0.05 or args.vel > 4.0:
        sys.exit("--vel 建议在 0.05~4.0 rad/s 之间（受固件 6 rad/s 限速保护）")
    if args.turns < 0.5:
        sys.exit("--turns 至少 0.5 圈，建议 2.0 圈以上以分辨低阶频率")
    current_limit = min(abs(args.current_limit), SCRIPT_CURRENT_LIMIT_MAX)

    symbols = jm_watch.find_symbols(args.elf)
    if symbols["jm_motor"][0] % 4 != 0 or symbols["uwTick"][0] % 4 != 0:
        sys.exit("jm_motor 或 uwTick 未按 4 字节对齐，无法使用批量 32 位读取。")

    ocd, proc = jm_watch.connect(args)
    all_rows = []
    try:
        # 1. 核对板子程序与 ELF 一致性，确认 uwTick 在运行
        s1 = jm_watch.read_state(ocd, symbols)
        problems = jm_watch.layout_problems(s1)
        if problems:
            sys.exit("读到的内存与 ELF 对不上，已中止：\n  " + "\n  ".join(problems))
        time.sleep(0.05)
        s2 = jm_watch.read_state(ocd, symbols)
        if s2["tick"] == s1["tick"]:
            sys.exit("uwTick 未增长，F405 程序未运行（卡在 Error_Handler 或被调试器暂停）。")

        # 2. 若板子当前节点号不是目标 ID，先自动切换
        if s2["id"] != args.id:
            print(f"板子当前测节点 {s2['id']}，正在切换到节点 {args.id}...")
            jm_watch.set_node(ocd, symbols, args.id)
            time.sleep(0.25)
            s2 = jm_watch.read_state(ocd, symbols)
            if s2["id"] != args.id:
                sys.exit(f"切换节点 {args.id} 失败，当前仍为节点 {s2['id']}。")

        # 3. 核对电机在线、无故障且处于直接 Iq 模式
        fb_age = jm_watch.age(s2, s2["fb_tick"])
        if fb_age is None or fb_age > FEEDBACK_TIMEOUT_MS:
            sys.exit(f"节点 {args.id} 无近期反馈（{jm_watch.age_text(s2, s2['fb_tick'])}），请先跑 jm_watch.py --once 排查。")
        if s2["fault"] != 0:
            names = jm_watch.bit_names(s2["fault"], jm_watch.FAULT_BITS)
            sys.exit(f"节点 {args.id} 当前有故障 0x{s2['fault']:04X}（{names or '未知'}），请先运行 jm_watch.py clear。")
        if s2["status_tick"] != 0:
            st, _, vbus, temp, _, ctrl, inner = jm_watch.decode_status(s2["status"])
            if st != 2 or ctrl != 0 or inner != 1:
                sys.exit(
                    f"节点 {args.id} 当前状态 {jm_watch.STATE_NAMES.get(st, st)}、"
                    f"{jm_watch.CTRL_NAMES[ctrl]}外环/{'电流' if inner else '电压'}内环，不能直接发 Iq。"
                )
            print(f"节点 {args.id} 就绪：母线 {vbus:.2f} V，板温 {temp:.1f} ℃，当前位置 {s2['pos']:+.4f} rad")

        # 4. 读取设备信息与固件减速比
        jm_watch.cmd_info(ocd, symbols, args.id)
        cfg = query_gear_ratio(ocd, symbols, args.id)
        gear_ratio = args.gear_ratio
        if cfg is not None:
            kt, fw_ratio, _ = cfg
            print(f"固件配置：Kt = {kt:.3f} N·m/A，减速比 = {fw_ratio:.2f}")
            if abs(fw_ratio - gear_ratio) > 0.05:
                print(f"提示：固件减速比（{fw_ratio:.2f}）与 --gear-ratio（{gear_ratio:.2f}）不同，本次分析仍按 {gear_ratio:.2f} 换算。")

        # 5. 安全倒计时（电机即将自动正反转）
        print("\n" + "!" * 64)
        print(f"即将对节点 {args.id} 施加电流并自动正反转（目标 {args.vel:.2f} rad/s，限流 ±{current_limit:.2f} A）")
        print("请确认：1) 电机已固定牢靠  2) 线缆不会缠绕  3) 手已离开旋转部位")
        print("测试期间请勿触碰电机；随时按 Ctrl+C 可立即关桥退出。")
        print("!" * 64)
        for sec in (3, 2, 1):
            print(f"  {sec} 秒后开始转动...")
            time.sleep(1.0)

        t0_host = time.perf_counter()
        phases = [
            ("fwd_base", +args.vel, args.kp, args.ki),
            ("rev_base", -args.vel, args.kp, args.ki),
        ]
        if not args.skip_ki_compare:
            phases.append(("fwd_2ki", +args.vel, args.kp, args.ki * 2.0))

        for name, vel_tgt, kp_v, ki_v in phases:
            rows = run_velocity_phase(
                ocd=ocd,
                symbols=symbols,
                phase_name=name,
                target_vel=vel_tgt,
                turns=args.turns,
                gear_ratio=gear_ratio,
                kp=kp_v,
                ki=ki_v,
                current_limit=current_limit,
                vel_tau=args.vel_tau,
                max_duration=args.max_sec,
                t0_host=t0_host,
            )
            all_rows.extend(rows)
            time.sleep(0.6)

        print("\n测试结束，电机已停桥，正在保存 CSV 并生成诊断报告...")
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，正在停桥退出...")
    finally:
        # 无论正常还是异常退出，务必把 enable 与电流清零
        try:
            safe_disable(ocd, symbols)
        except Exception as exc:
            print(f"警告：退出清零 enable 失败（{exc}），请立即运行 jm_watch.py stop。")
        if proc is not None:
            try:
                ocd.command("shutdown")
            except Exception:
                pass
            try:
                proc.wait(timeout=3)
            except Exception:
                proc.terminate()
        try:
            ocd.sock.close()
        except Exception:
            pass

    if all_rows:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(args.out_dir, f"jm_smooth_id{args.id}_{stamp}.csv")
        save_csv(csv_path, all_rows)
        print(f"原始数据已保存：{csv_path}（共 {len(all_rows)} 行）")
        analyze_rows_and_output(all_rows, args.gear_ratio, csv_path, make_plot=not args.no_plot)
    else:
        print("未采集到数据。")


if __name__ == "__main__":
    main()
