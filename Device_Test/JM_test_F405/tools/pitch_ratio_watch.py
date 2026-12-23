#!/usr/bin/env python3
"""pitch 传动比实时测读脚本（配合不恒温版 Gimbal_F405_JM.elf 使用）。

功能：
    经 OpenOCD 不停核同时读取：
      - pitch 电机（gimbal_pitch.motor，节点 2）的角度与反馈年龄
      - BMI088 姿态解算（ATTITUDE_DATA 四元数 + 欧拉角 roll/pitch/yaw）
      - 加热 PWM 通道（TIM3->CCR3，核对不恒温时为 0）

    用四元数相对转角 d_imu3D = 2 * arccos(|q · q_ref|) 计算炮管实际转角，
    与板子在云台上的安装方向（INS_INSTALL_MATRIX）无关，直接实时输出：
      ratio = d_imu3D / |d_mot|

用法（任意目录下直接执行，绝对路径）：
    python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/pitch_ratio_watch.py --once
    python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/pitch_ratio_watch.py
"""

import argparse
import math
import os
import queue
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time

# 按脚本自身位置导入同目录 jm_watch，不依赖当前工作目录
HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import jm_watch

DEFAULT_ELF = os.path.join(tempfile.gettempdir(), "gimbal_f405_noheat_build", "Gimbal_F405_JM.elf")
TIM3_CCR3_ADDR = 0x4000043C  # F405 加热电阻 PWM 比较寄存器（TIM3_CH3，PB0）

# ATTITUDE_DATA（Attitude.h）：q[4], pitch, yaw, quiet_s = 7 float
ATTITUDE_FORMAT = "<7f"
# InsFeedback_t（ins.h）：valid(u8) + 3 字节对齐 + 4 float
INS_FB_FORMAT = "<Bxxxffff"

REQUIRED_SYMBOLS = {
    "uwTick": 4,
    "ins_init_status": 1,
    "ins_calibrate_count": 4,
    "ins_feedback": struct.calcsize(INS_FB_FORMAT),
    "ATTITUDE_DATA": struct.calcsize(ATTITUDE_FORMAT),
    "gimbal_yaw": None,    # 节点 1（GimbalAxis_t 起始 32 字节即 JM_Motor_t）
    "gimbal_pitch": None,  # 节点 2（GimbalAxis_t 起始 32 字节即 JM_Motor_t）
}


def find_gimbal_symbols(elf):
    """用 arm-none-eabi-nm 解析 Gimbal_F405_JM.elf 中的目标变量地址。"""
    nm = shutil.which("arm-none-eabi-nm")
    if nm is None:
        sys.exit("找不到 arm-none-eabi-nm（要在 PATH 里）")
    if not os.path.exists(elf):
        sys.exit(f"找不到 ELF：{elf}")
    out = subprocess.run([nm, "-S", elf], capture_output=True, text=True, check=True).stdout
    syms = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[3] in REQUIRED_SYMBOLS:
            syms[parts[3]] = (int(parts[0], 16), int(parts[1], 16))
    missing = [k for k in REQUIRED_SYMBOLS if k not in syms]
    if missing:
        sys.exit(f"ELF 缺少符号：{', '.join(missing)}")
    for k, expected in REQUIRED_SYMBOLS.items():
        if expected is not None and syms[k][1] != expected:
            sys.exit(f"符号 {k} 大小不匹配：期望 {expected} B，实际 {syms[k][1]} B")
    if syms["gimbal_pitch"][1] < struct.calcsize(jm_watch.MOTOR_FORMAT):
        sys.exit("gimbal_pitch 大小异常")
    return syms


def tilt_angle_deg(q_ref, q_cur):
    """由四元数提取机体系重力单位向量并求夹角（度）：与安装朝向无关，且完全不受 yaw 漂移影响。"""
    def grav_vec(q):
        q0, q1, q2, q3 = q
        gx = 2.0 * (q1 * q3 - q0 * q2)
        gy = 2.0 * (q2 * q3 + q0 * q1)
        gz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3
        n = math.sqrt(gx * gx + gy * gy + gz * gz)
        return (gx / n, gy / n, gz / n) if n > 1e-9 else (0.0, 0.0, 1.0)

    g1 = grav_vec(q_ref)
    g2 = grav_vec(q_cur)
    dot = max(-1.0, min(1.0, g1[0] * g2[0] + g1[1] * g2[1] + g1[2] * g2[2]))
    return math.degrees(math.acos(dot))


def read_snapshot(ocd, syms, motor_sym="gimbal_pitch"):
    """单次读取 IMU、四元数、加热 CCR3 和指定电机槽位状态。"""
    motor_size = struct.calcsize(jm_watch.MOTOR_FORMAT)
    motor_raw = ocd.read_bytes(syms[motor_sym][0], motor_size)
    motor = struct.unpack(jm_watch.MOTOR_FORMAT, motor_raw)

    att_raw = ocd.read_bytes(*syms["ATTITUDE_DATA"])
    att = struct.unpack(ATTITUDE_FORMAT, att_raw)
    q0, q1, q2, q3 = att[0:4]
    roll = math.degrees(math.atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2)))

    ins_raw = ocd.read_bytes(*syms["ins_feedback"])
    ins_fb = struct.unpack(INS_FB_FORMAT, ins_raw)

    init_st = ocd.read(syms["ins_init_status"][0], 8, 1)[0]
    cal_cnt = ocd.read(syms["ins_calibrate_count"][0], 32, 1)[0]
    tick = ocd.read(syms["uwTick"][0], 32, 1)[0]
    ccr3 = ocd.read(TIM3_CCR3_ADDR, 32, 1)[0]
    esr = ocd.read(jm_watch.CAN1_ESR, 32, 1)[0]

    return {
        "tick": tick,
        "init_status": init_st,
        "cal_count": cal_cnt,
        "ccr3": ccr3,
        "valid": ins_fb[0],
        "ins_yaw": ins_fb[1],
        "ins_pitch": ins_fb[2],
        "q": att[0:4],
        "att_roll": roll,
        "att_pitch": att[4],
        "att_yaw": att[5],
        "mot_id": motor[0],
        "mot_pos_rad": motor[6],
        "mot_pos_deg_cont": math.degrees(motor[6]),
        "mot_pos_deg_wrap": jm_watch.wrap_deg_180(motor[6]),
        "mot_vel": motor[7],
        "mot_fb_tick": motor[8],
        "mot_fault": motor[9],
        "mot_warn": motor[10],
        "tec": (esr >> 16) & 0xFF,
        "rec": (esr >> 24) & 0xFF,
        "lec": (esr >> 4) & 0x7,
    }


def print_once(s):
    """打印完整单次状态，用于验证烧录后 IMU 与 pitch 电机是否正常。"""
    fb_age = "--" if s["mot_fb_tick"] == 0 else f"{max(0, s['tick'] - s['mot_fb_tick'])} ms 前"
    print(f"HAL tick {s['tick']} ms | CAN1 TEC {s['tec']} REC {s['rec']} LEC {s['lec']} | 加热 TIM3_CCR3 = {s['ccr3']}")
    print(
        f"IMU：init_status={s['init_status']}（0=成功），cal_count={s['cal_count']}/5000，valid={s['valid']}"
    )
    print(
        f"  板载欧拉角：Roll {s['att_roll']:+.2f}°  Pitch {s['att_pitch']:+.2f}°  Yaw {s['att_yaw']:+.2f}°"
    )
    print(
        f"pitch 电机（ID {s['mot_id']}）：反馈 {fb_age}，fault 0x{s['mot_fault']:04X}，warn 0x{s['mot_warn']:02X}"
    )
    print(
        f"  pos_deg(回绕) {s['mot_pos_deg_wrap']:+.2f}°（连续 {s['mot_pos_deg_cont']:+.2f}° / {s['mot_pos_rad']:+.4f} rad）"
    )


def start_stdin_watcher(q_cmd):
    """后台监听回车：按回车将当前位置重新设为零基准（d_mot=0, d_imu=0）。"""
    def run():
        while True:
            line = sys.stdin.readline()
            if not line:
                return
            q_cmd.put(line.strip())

    threading.Thread(target=run, daemon=True).start()


def main():
    parser = argparse.ArgumentParser(description="pitch 传动比实时测读脚本（电机编码器 vs BMI088 姿态）")
    parser.add_argument("--once", action="store_true", help="只读一次全部状态后退出")
    parser.add_argument("--motor", choices=("auto", "yaw", "pitch"), default="auto",
                        help="读哪个电机槽位：yaw=节点1，pitch=节点2，auto=自动选在线的（默认 auto）")
    parser.add_argument("--period", type=float, default=0.2, help="刷新间隔 s（默认 0.2）")
    parser.add_argument("--elf", default=DEFAULT_ELF, help="Gimbal_F405_JM.elf 路径")
    parser.add_argument("--openocd", default=jm_watch.DEFAULT_OPENOCD, help="openocd.exe 路径")
    parser.add_argument("--cfg", default=jm_watch.DEFAULT_CFG, help="OpenOCD 配置文件路径")
    parser.add_argument("--port", type=int, default=6666, help="OpenOCD TCL 端口（默认 6666）")
    args = parser.parse_args()

    syms = find_gimbal_symbols(args.elf)
    ocd, proc = jm_watch.connect(args)
    try:
        if args.motor == "yaw":
            motor_sym = "gimbal_yaw"
        elif args.motor == "pitch":
            motor_sym = "gimbal_pitch"
        else:
            # auto：优先选有反馈的槽位（节点 2 优先，否则节点 1）
            sp = read_snapshot(ocd, syms, "gimbal_pitch")
            sy = read_snapshot(ocd, syms, "gimbal_yaw")
            if sp["mot_fb_tick"] != 0:
                motor_sym = "gimbal_pitch"
            elif sy["mot_fb_tick"] != 0:
                motor_sym = "gimbal_yaw"
            else:
                motor_sym = "gimbal_pitch"

        s = read_snapshot(ocd, syms, motor_sym)
        if args.once:
            print(f"读取槽位：{motor_sym}（节点 {s['mot_id']}）")
            print_once(s)
            return

        print(f"实时测 pitch 传动比（当前读 {motor_sym} / 节点 {s['mot_id']}，Ctrl+C 退出）。")
        print("说明：等 valid=1 后，把 pitch 扳到最低端，按【回车】清零基准，再缓慢扳到最高端。")
        print("      d_tilt 用重力向量夹角计算，不受安装朝向和 yaw 漂移影响；ratio = d_tilt / |d_mot|（1.00 即 1:1）。\n")

        q_cmd = queue.Queue()
        start_stdin_watcher(q_cmd)

        ref = None
        max_abs_mot = 0.0
        span_imu = 0.0
        line_cnt = 0

        header = (
            f"{'tick':>8} {'id':>2} {'val':>3} {'fb':>4} | "
            f"{'mot_deg':>8} {'d_mot':>7} | "
            f"{'imu_R':>7} {'imu_P':>7} {'d_tilt':>7} | "
            f"{'ratio':>6} {'最大行程(imu/mot)':>22}"
        )

        while True:
            s = read_snapshot(ocd, syms, motor_sym)

            # 按回车手动重设基准点（推荐扳到最低限位后按一次回车）
            reset_req = False
            while not q_cmd.empty():
                q_cmd.get()
                reset_req = True

            if s["valid"] == 1 and (ref is None or reset_req):
                ref = {
                    "q": s["q"],
                    "mot": s["mot_pos_deg_cont"],
                    "r": s["att_roll"],
                    "p": s["att_pitch"],
                }
                max_abs_mot = 0.0
                span_imu = 0.0
                print(
                    f"--- 已锁定基准点：mot_deg={s['mot_pos_deg_wrap']:+.2f}°，"
                    f"imu R={s['att_roll']:+.2f}° P={s['att_pitch']:+.2f}°（现在可以慢慢扳到另一端） ---",
                    flush=True,
                )
                line_cnt = 0

            if line_cnt % 20 == 0:
                print(header, flush=True)
            line_cnt += 1

            fb_txt = "--" if s["mot_fb_tick"] == 0 else str(max(0, s["tick"] - s["mot_fb_tick"]))
            if ref is None:
                d_mot_txt = "--"
                d_imu_txt = f"c{s['cal_count']:4d}"
                ratio_txt = "--"
                span_txt = "等待静止标定(5s)..."
            else:
                d_mot = s["mot_pos_deg_cont"] - ref["mot"]
                d_imu = tilt_angle_deg(ref["q"], s["q"])
                d_mot_txt = f"{d_mot:+7.2f}"
                d_imu_txt = f"{d_imu:7.2f}"
                if abs(d_mot) >= 3.0:
                    ratio_txt = f"{d_imu / abs(d_mot):6.2f}"
                else:
                    ratio_txt = "   --"
                if abs(d_mot) > max_abs_mot:
                    max_abs_mot = abs(d_mot)
                    span_imu = d_imu
                if max_abs_mot >= 3.0:
                    span_txt = f"{span_imu:5.1f}/{max_abs_mot:5.1f} = {span_imu / max_abs_mot:4.2f}"
                else:
                    span_txt = "--"

            print(
                f"{s['tick']:>8} {s['mot_id']:>2} {s['valid']:>3} {fb_txt:>4} | "
                f"{s['mot_pos_deg_wrap']:+8.2f} {d_mot_txt:>7} | "
                f"{s['att_roll']:+7.2f} {s['att_pitch']:+7.2f} {d_imu_txt:>7} | "
                f"{ratio_txt:>6} {span_txt:>22}",
                flush=True,
            )
            time.sleep(args.period)
    except KeyboardInterrupt:
        print("\n已退出。")
    finally:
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


if __name__ == "__main__":
    main()
