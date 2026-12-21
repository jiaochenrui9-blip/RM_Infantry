#!/usr/bin/env python3
"""Chassis_JM 的监控与在线调参脚本：经 OpenOCD（DAPLink）不停核读 F405 底盘板的板间指令、
云台 yaw 反馈、四个 JM 轮子状态和 CAN1/CAN2 错误，并支持在线改 4 轮速度环 Kp / Ki。

用法（DAPLink 接在 F405 底盘板上，程序在跑）。任意目录运行，路径写全：
    python C:/Project/RM_Infantry/Chassis/Chassis_JM/tools/chassis_watch.py          一直读，每 0.2 s 打一行，Ctrl+C 退出
    python C:/Project/RM_Infantry/Chassis/Chassis_JM/tools/chassis_watch.py --once   读一次，打全部字段与诊断提示
    python C:/Project/RM_Infantry/Chassis/Chassis_JM/tools/chassis_watch.py params   对照板子上的速度和限幅参数与 chassis_config.h
    python C:/Project/RM_Infantry/Chassis/Chassis_JM/tools/chassis_watch.py set speed_kp 0.5
    python C:/Project/RM_Infantry/Chassis/Chassis_JM/tools/chassis_watch.py set speed_ki 2.0

- 一直读的时候可直接在同一窗口敲命令回车：once、params、set speed_kp <值>、set speed_ki <值>。
- 自动按 ELF 中 robot_yaw 的大小识别当前底盘接收的是 RS05（28 B）还是 JM（32 B）云台 yaw 反馈。
- 先连 127.0.0.1:6666（已有 OpenOCD）；连不上就自己起一个，只连不复位、不停核，退出时 shutdown。
"""

import argparse
import math
import os
import queue
import re
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(HERE)
DEFAULT_ELF = os.path.join(PROJECT_DIR, "build", "Debug", "Chassis_JM.elf")
CONFIG_H = os.path.join(PROJECT_DIR, "App", "chassis_config.h")
DEFAULT_OPENOCD = r"D:\DevEnv\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe"
DEFAULT_CFG = r"D:\OpenOCD_Config\DAPLink\stm32f4.cfg"
TCL_TERMINATOR = b"\x1a"

# F405 bxCAN 错误状态寄存器：bit2 BOFF、bit6~4 LEC、bit23~16 TEC、bit31~24 REC
CAN1_ESR = 0x40006418   # CAN1：底盘 4 个 JM 轮子
CAN2_ESR = 0x40006818   # CAN2：板间指令 0x110 + 云台 yaw 反馈

# 结构体布局（arm-none-eabi-gdb ptype /o 核对）
# JM_Motor_t（32 B）：id, enable, current_a, driving, sequence, status_tick, position_rad, velocity_rad_s,
# feedback_tick, fault, warning
JM_MOTOR_FORMAT = "<BBxxfBBxxIffIHBx"
# RS05_Motor_t（28 B）：id, enable, current_a, enable_step, position_rad, velocity_rad_s, state, fault, feedback_tick
RS05_MOTOR_FORMAT = "<BBxxfBxxxffBBxxI"
# PID_t（60 B）：14 个 float + initialized
PID_FORMAT = "<14fB3x"
PID_FIELDS = ("Kp", "Ki", "Kd", "target", "actual", "last_actual", "error0", "error1", "integral", "out",
              "outMax", "outMin", "integralMax", "integralMin", "initialized")
PID_KI_OFFSET = 4
PID_INTEGRAL_OFFSET = 32
# ChassisWheel_t（96 B）：motor(32), direction(1+3pad), speed_pid(60)
WHEEL_FORMAT = "<32sbxxx60s"
WHEEL_SIZE = struct.calcsize(WHEEL_FORMAT)
WHEEL_PID_OFFSET = 36
WHEEL_NAMES = ("FL", "FR", "BR", "BL")
# ChassisCmd_t（16 B）：mode, vx_mps, vy_mps, gimbal_yaw_rel_deg
CMD_FORMAT = "<Bxxxfff"

BASE_SYMBOLS = {
    "uwTick": 4,
    "chassis_wheels": WHEEL_SIZE * 4,
    "chassis_cmd": struct.calcsize(CMD_FORMAT),
    "chassis_mode": 1,
    "chassis_fault": 1,
    "chassis_vx_mps": 4,
    "chassis_vy_mps": 4,
    "chassis_wz_dps": 4,
    "chassis_link_tick": 4,
}

MODE_NAMES = {0: "无力", 1: "不跟随", 2: "跟随", 3: "小陀螺"}
LEC_NAMES = ["无错误", "填充错误", "格式错误", "没有应答", "隐性位错误", "显性位错误", "CRC 错误", "（软件设置）"]
JM_FAULT_BITS = {
    0: "过温", 1: "过流", 2: "过压", 3: "欠压", 4: "编码器", 5: "堵转/过载",
    6: "驱动器", 7: "指令超时", 8: "位置", 9: "相线", 10: "校准", 11: "电流采样",
}
JM_WARN_BITS = {0: "板温>=80C", 1: "母线电压", 2: "限流中", 3: "限力矩中", 4: "多圈未建立"}
RS05_FAULT_BITS = {0: "欠压", 1: "三相电流", 2: "过温", 3: "磁编码", 4: "堵转过载", 5: "未标定"}


def bit_names(mask, table):
    return "、".join(text for bit, text in table.items() if mask & (1 << bit))


def find_symbols(elf):
    """从 ELF 里查变量地址并核对大小，同时自动识别 robot_yaw 是 RS05（28 B）还是 JM（32 B）。"""
    nm = shutil.which("arm-none-eabi-nm")
    if nm is None:
        sys.exit("找不到 arm-none-eabi-nm（要在 PATH 里）")
    if not os.path.exists(elf):
        sys.exit(f"找不到 ELF：{elf}\n先在 CLion 里编译，或者用 --elf 指定")
    out = subprocess.run([nm, "-S", elf], capture_output=True, text=True, check=True).stdout
    symbols = {}
    want = set(BASE_SYMBOLS) | {"robot_yaw"}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[3] in want:
            if parts[3] in symbols:
                sys.exit(f"ELF 里有两个同名变量 {parts[3]}，无法区分")
            symbols[parts[3]] = (int(parts[0], 16), int(parts[1], 16))
    missing = [name for name in want if name not in symbols]
    if missing:
        sys.exit(f"ELF 里缺少变量：{', '.join(missing)}（确认是 Chassis_JM.elf）")
    wrong = [f"{name} {symbols[name][1]} B（脚本按 {size} B 读）"
             for name, size in BASE_SYMBOLS.items() if symbols[name][1] != size]
    yaw_size = symbols["robot_yaw"][1]
    if yaw_size not in (28, 32):
        wrong.append(f"robot_yaw {yaw_size} B（只支持 RS05 28 B 或 JM 32 B）")
    if wrong:
        sys.exit("变量大小和脚本布局对不上：\n  " + "\n  ".join(wrong))
    return symbols, ("jm" if yaw_size == 32 else "rs05")


def read_defines():
    """读取 chassis_config.h 里的数值宏，供 params 对照。"""
    defines = {}
    try:
        text = open(CONFIG_H, encoding="utf-8", errors="replace").read()
    except OSError:
        return defines
    for m in re.finditer(r"^[ \t]*#define[ \t]+([A-Z0-9_]+)[ \t]+\(?([-+]?[0-9.]+)[uUfF]*\)?", text, re.M):
        defines[m.group(1)] = float(m.group(2))
    return defines


class OpenOcd:
    """OpenOCD TCL 端口简单封装（命令和回复均以 0x1a 结尾）。"""

    def __init__(self, sock):
        self.sock = sock
        self.sock.settimeout(3.0)

    def command(self, text):
        self.sock.sendall(text.encode() + TCL_TERMINATOR)
        reply = b""
        while not reply.endswith(TCL_TERMINATOR):
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("OpenOCD 断开了")
            reply += chunk
        return reply[:-1].decode(errors="replace").strip()

    def _checked(self, tcl):
        reply = self.command(f"if {{[catch {{{tcl}}} v]}} {{set v \"ERROR: $v\"}} else {{set v}}")
        if reply.startswith("ERROR:"):
            reason = reply[6:].strip() or "OpenOCD 未返回详细原因"
            raise RuntimeError(f"{tcl}：{reason}")
        return reply

    def read(self, address, width, count):
        reply = self._checked(f"[target current] read_memory 0x{address:08x} {width} {count}")
        values = [int(v, 0) for v in reply.split()]
        if len(values) != count:
            raise RuntimeError(f"read_memory 0x{address:08x} 返回个数异常：{len(values)} != {count}")
        return values

    def read_bytes(self, address, size):
        words = self.read(address, 32, (size + 3) // 4)
        return struct.pack(f"<{len(words)}I", *words)[:size]

    def write(self, address, width, values):
        self._checked(f"[target current] write_memory 0x{address:08x} {width} {{{' '.join(hex(v) for v in values)}}}")


class StartupError(Exception):
    pass


def spawn_openocd(args, exe, log_path):
    """启动独立 OpenOCD，只开 TCL 端口，不复位不停核。"""
    log = open(log_path, "w", encoding="utf-8", errors="replace")
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0
    proc = subprocess.Popen(
        [exe, "-f", args.cfg, "-c", f"tcl_port {args.port}",
         "-c", "gdb_port disabled", "-c", "telnet_port disabled"],
        stdout=log, stderr=subprocess.STDOUT, creationflags=flags,
    )
    proc.log_path = log_path

    def fail(why):
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=3)
        log.close()
        with open(log_path, encoding="utf-8", errors="replace") as f:
            raise StartupError(f"{why}。日志 {log_path} 最后几行：\n{f.read()[-1500:]}")

    deadline = time.time() + 10.0
    while True:
        if proc.poll() is not None:
            fail("OpenOCD 提前退出")
        try:
            ocd = OpenOcd(socket.create_connection(("127.0.0.1", args.port), timeout=1.0))
            break
        except OSError:
            if time.time() > deadline:
                fail("OpenOCD 10 s 内未监听 TCL 端口")
            time.sleep(0.2)
    try:
        ocd.sock.settimeout(15.0)
        ocd.command("target current")
        ocd.sock.settimeout(3.0)
    except (ConnectionError, OSError):
        fail("OpenOCD 未连上目标芯片")
    return ocd, proc


def connect(args):
    """优先连接已在运行的 OpenOCD；连不上则自启。"""
    try:
        return OpenOcd(socket.create_connection(("127.0.0.1", args.port), timeout=1.0)), None
    except OSError:
        pass
    exe = args.openocd if os.path.exists(args.openocd) else shutil.which("openocd")
    if exe is None:
        sys.exit(f"找不到 OpenOCD：{args.openocd}（可用 --openocd 指定）")
    log_path = os.path.join(tempfile.gettempdir(), "chassis_jm_watch_openocd.log")
    try:
        return spawn_openocd(args, exe, log_path)
    except StartupError as first:
        if "command mismatch" not in str(first):
            sys.exit(f"{first}\n（确认 DAPLink 接在 F405 底盘板、板子有电且未被 CLion 占用）")
    try:
        return spawn_openocd(args, exe, log_path)
    except StartupError as second:
        sys.exit(f"{second}\n（重试仍失败，请拔插 DAPLink 再试）")


def unpack_pid(raw):
    return dict(zip(PID_FIELDS, struct.unpack(PID_FORMAT, raw)))


def unpack_jm(raw):
    m = struct.unpack(JM_MOTOR_FORMAT, raw)
    return {
        "id": m[0], "enable": m[1], "iq": m[2], "driving": m[3], "sequence": m[4],
        "status_tick": m[5], "pos": m[6], "vel": m[7], "fb_tick": m[8],
        "fault": m[9], "warning": m[10],
    }


def unpack_rs05(raw):
    m = struct.unpack(RS05_MOTOR_FORMAT, raw)
    return {
        "id": m[0], "enable": m[1], "iq": m[2], "enable_step": m[3],
        "pos": m[4], "vel": m[5], "state": m[6], "fault": m[7], "fb_tick": m[8],
        "warning": 0, "status_tick": m[8],
    }


def unpack_wheel(raw):
    m_raw, direction, pid_raw = struct.unpack(WHEEL_FORMAT, raw)
    m = unpack_jm(m_raw)
    return {
        "motor": m,
        "direction": direction,
        "speed_pid": unpack_pid(pid_raw),
        "vel_logic": direction * m["vel"],
        "current": direction * m["iq"],
    }


def parse_esr(esr):
    return {"tec": (esr >> 16) & 0xFF, "rec": (esr >> 24) & 0xFF, "lec": (esr >> 4) & 0x7, "boff": (esr >> 2) & 1}


def read_state(ocd, symbols, yaw_kind):
    tick = ocd.read(symbols["uwTick"][0], 32, 1)[0]
    w_raw = ocd.read_bytes(*symbols["chassis_wheels"])
    wheels = [unpack_wheel(w_raw[i * WHEEL_SIZE:(i + 1) * WHEEL_SIZE]) for i in range(4)]
    yaw_raw = ocd.read_bytes(*symbols["robot_yaw"])
    yaw = unpack_jm(yaw_raw) if yaw_kind == "jm" else unpack_rs05(yaw_raw)
    cmd = struct.unpack(CMD_FORMAT, ocd.read_bytes(*symbols["chassis_cmd"]))
    link_tick = ocd.read(symbols["chassis_link_tick"][0], 32, 1)[0]
    mode = ocd.read(symbols["chassis_mode"][0], 8, 1)[0]
    fault = ocd.read(symbols["chassis_fault"][0], 8, 1)[0]
    vx = struct.unpack("<f", struct.pack("<I", ocd.read(symbols["chassis_vx_mps"][0], 32, 1)[0]))[0]
    vy = struct.unpack("<f", struct.pack("<I", ocd.read(symbols["chassis_vy_mps"][0], 32, 1)[0]))[0]
    wz = struct.unpack("<f", struct.pack("<I", ocd.read(symbols["chassis_wz_dps"][0], 32, 1)[0]))[0]
    can1 = parse_esr(ocd.read(CAN1_ESR, 32, 1)[0])
    can2 = parse_esr(ocd.read(CAN2_ESR, 32, 1)[0])
    return {
        "tick": tick, "wheels": wheels, "yaw": yaw, "yaw_kind": yaw_kind,
        "cmd_mode": cmd[0], "cmd_vx": cmd[1], "cmd_vy": cmd[2], "cmd_yaw_rel": cmd[3],
        "link_tick": link_tick, "mode": mode, "lock": fault,
        "vx": vx, "vy": vy, "wz": wz, "can1": can1, "can2": can2,
    }


def layout_problems(s):
    checks = [
        (s["mode"] <= 3 and s["lock"] <= 1, f"chassis_mode={s['mode']} chassis_fault={s['lock']}"),
        (s["cmd_mode"] <= 3, f"chassis_cmd.mode={s['cmd_mode']}"),
    ]
    for name, w in zip(WHEEL_NAMES, s["wheels"]):
        m, pid = w["motor"], w["speed_pid"]
        checks += [
            (w["direction"] in (-1, 1), f"{name} direction={w['direction']}"),
            (1 <= m["id"] <= 63, f"{name} node_id={m['id']}"),
            (pid["outMax"] > 0 and pid["outMin"] == -pid["outMax"], f"{name} outMax={pid['outMax']}"),
        ]
    return [msg for ok, msg in checks if not ok]


def age(s, past_tick):
    return max(0, s["tick"] - past_tick)


def age_str(s, past_tick):
    if past_tick == 0:
        return "--"
    dt = age(s, past_tick)
    return str(dt) if dt < 1000 else ">1s"


HEADER = (f"{'tick':>8} | {'0x110':>5} cm md lk | {'y_fb':>4} {'yaw_rel':>7} | "
          f"{'vx':>5} {'vy':>5} {'wz':>6} | "
          f"{'FL(#4) v/I/flt':>17} | {'FR(#1) v/I/flt':>17} | {'BR(#2) v/I/flt':>17} | {'BL(#3) v/I/flt':>17} | C1/C2")


def wheel_cell(w):
    m = w["motor"]
    cur = f"{w['current']:+5.2f}" if m["enable"] else "   --"
    return f"{w['vel_logic']:+5.1f} {cur} {m['fault']:04X}"


def print_line(s, header):
    if header:
        print(HEADER)
    cells = " | ".join(wheel_cell(w) for w in s["wheels"])
    c1, c2 = s["can1"], s["can2"]
    print(f"{s['tick']:>8} | {age_str(s, s['link_tick']):>5} {s['cmd_mode']:>2} {s['mode']:>2} {s['lock']:>2} | "
          f"{age_str(s, s['yaw']['fb_tick']):>4} {s['cmd_yaw_rel']:+7.2f} | "
          f"{s['vx']:+5.2f} {s['vy']:+5.2f} {s['wz']:+6.1f} | {cells} | "
          f"{c1['tec']}/{c1['lec']} {c2['tec']}/{c2['lec']}", flush=True)


def hints(s):
    out = []
    if s["link_tick"] == 0 or age(s, s["link_tick"]) > 50:
        out.append("CAN2 未收到云台板间指令 0x110（超过 50 ms 强制无力）：查云台 C 板是否上电运行、CAN2 线序（F405 第二版 CAN2 接 CN8/CN9）与终端电阻。")
    y = s["yaw"]
    if y["fb_tick"] == 0 or age(s, y["fb_tick"]) > 20:
        if s["yaw_kind"] == "rs05":
            out.append("CAN2 未收到云台 yaw 反馈（当前 Chassis_JM 仍按 RS05 扩展帧收 yaw！若云台已换 Gimbal_test_JM，需把 Chassis_JM 改成收 JM 0x302，否则 20 ms 超时强制 RELAX）。")
        else:
            out.append(f"CAN2 未收到云台 JM yaw（节点 {y['id']}）反馈（超过 20 ms 强制无力）：查云台 CAN1 与底盘 CAN2 是否连通。")
    for name, w in zip(WHEEL_NAMES, s["wheels"]):
        m = w["motor"]
        if m["fb_tick"] == 0 or age(s, m["fb_tick"]) > 100:
            out.append(f"{name} 轮（JM 节点 {m['id']}）离线：查 24 V、CAN1 接线与节点号。")
        elif m["fault"]:
            msg = f"{name} 轮报故障 0x{m['fault']:04X}（{bit_names(m['fault'], JM_FAULT_BITS)}）"
            if m["fault"] & (1 << 7):
                msg += "（指令超时闩锁：给轮子断 24 V 重上或用 jm_watch clear 清）"
            out.append(msg)
        elif m["warning"] & 0x10:
            out.append(f"{name} 轮多圈未建立（warning 0x{m['warning']:02X}）：若底盘轮子用的是单编码器固件不会报此位，双编码器则等待关桥补定圈。")
    if s["lock"]:
        out.append("底盘已锁在 RELAX（chassis_fault=1）：运动中曾有轮子掉线或报故障，需先给一次 mode 0（无力）再重新进运动模式。")
    return out


def print_full(s):
    c1, c2 = s["can1"], s["can2"]
    print(f"HAL tick {s['tick']} ms")
    print(f"CAN1（底盘 4 轮）：TEC {c1['tec']} REC {c1['rec']} LEC {LEC_NAMES[c1['lec']]}" + (" BUS-OFF" if c1["boff"] else ""))
    print(f"CAN2（板间 + yaw）：TEC {c2['tec']} REC {c2['rec']} LEC {LEC_NAMES[c2['lec']]}" + (" BUS-OFF" if c2["boff"] else ""))
    print(f"板间 0x110：上次 {age_str(s, s['link_tick'])} ms 前 | 指令模式 {s['cmd_mode']}（{MODE_NAMES.get(s['cmd_mode'], '?')}）"
          f" vx {s['cmd_vx']:+.2f} vy {s['cmd_vy']:+.2f} m/s | 算得 yaw_rel {s['cmd_yaw_rel']:+.2f}°")
    y = s["yaw"]
    y_flt = bit_names(y["fault"], JM_FAULT_BITS if s["yaw_kind"] == "jm" else RS05_FAULT_BITS) or "无"
    print(f"云台 yaw（{s['yaw_kind'].upper()} ID {y['id']}）：反馈 {age_str(s, y['fb_tick'])} ms 前，"
          f"pos {y['pos']:+.4f} rad，fault 0x{y['fault']:04X}（{y_flt}）")
    print(f"底盘实际：模式 {s['mode']}（{MODE_NAMES.get(s['mode'], '?')}），故障锁 {s['lock']} | "
          f"斜坡后 vx {s['vx']:+.2f} vy {s['vy']:+.2f} m/s，wz {s['wz']:+.1f} °/s")
    for name, w in zip(WHEEL_NAMES, s["wheels"]):
        m, pid = w["motor"], w["speed_pid"]
        cur = f"{w['current']:+.3f} A（电机 {m['iq']:+.3f} A）" if m["enable"] else "关桥"
        flt = bit_names(m["fault"], JM_FAULT_BITS) or "无"
        wn = bit_names(m["warning"], JM_WARN_BITS) or "无"
        print(f"  {name}（节点 {m['id']}，dir {w['direction']:+d}）：tgt {pid['target']:+.2f}  actual {w['vel_logic']:+.2f} rad/s | "
              f"Kp {pid['Kp']:g} Ki {pid['Ki']:g} out {pid['out']:+.3f} A | 发给电机 {cur} | "
              f"fb {age_str(s, m['fb_tick'])} ms | flt 0x{m['fault']:04X}({flt}) wn 0x{m['warning']:02X}({wn})")
    for h in hints(s):
        print(f"提示：{h}")


def print_params(s):
    defines = read_defines()
    p0 = s["wheels"][0]["speed_pid"]
    print("4 轮共用速度环参数（板子当前值 vs chassis_config.h）：")
    for label, key, cur in (
        ("速度环 Kp", "CHASSIS_SPEED_KP", p0["Kp"]),
        ("速度环 Ki", "CHASSIS_SPEED_KI", p0["Ki"]),
        ("电流限幅 (A)", "CHASSIS_CURRENT_LIMIT_A", p0["outMax"]),
        ("积分限幅 (A)", "CHASSIS_SPEED_I_LIMIT_A", p0["integralMax"]),
    ):
        src = defines.get(key)
        mark = " *" if (src is not None and not math.isclose(cur, src, rel_tol=1e-4, abs_tol=1e-6)) else ""
        src_s = f"（源码 {src:g}）" if src is not None else ""
        print(f"  {label:14s}: {cur:g}{mark} {src_s}")
    if defines:
        print(f"源码配置：小陀螺 {defines.get('CHASSIS_SPIN_DPS', 0):g} °/s，"
              f"跟随 Kp {defines.get('CHASSIS_FOLLOW_KP', 0):g}（上限 {defines.get('CHASSIS_FOLLOW_MAX_DPS', 0):g} °/s），"
              f"轮速上限 {defines.get('CHASSIS_WHEEL_MAX_RAD_S', 0):g} rad/s")


def f32_word(v):
    return struct.unpack("<I", struct.pack("<f", v))[0]


def write_speed_gain(ocd, symbols, s, name, value):
    """同时更新 4 个轮子的速度环 Kp 或 Ki；改 Ki 时先按比例缩放各轮积分避免猛甩。"""
    base = symbols["chassis_wheels"][0]
    for i, w in enumerate(s["wheels"]):
        pid_addr = base + i * WHEEL_SIZE + WHEEL_PID_OFFSET
        if name == "speed_ki":
            old_ki = w["speed_pid"]["Ki"]
            integ = w["speed_pid"]["integral"]
            new_integ = 0.0 if (old_ki == 0.0 or value == 0.0) else integ * old_ki / value
            ocd.write(pid_addr + PID_INTEGRAL_OFFSET, 32, [f32_word(new_integ)])
            ocd.write(pid_addr + PID_KI_OFFSET, 32, [f32_word(value)])
        else:
            ocd.write(pid_addr, 32, [f32_word(value)])
    print(f"已写入 4 轮：{name} = {value:g}（复位后恢复 chassis_config.h 中的值）")


def parse_cmd(words):
    if words == ["once"]:
        return ("once", None)
    if words == ["params"]:
        return ("params", None)
    if len(words) == 3 and words[0] == "set" and words[1] in ("speed_kp", "speed_ki"):
        try:
            v = float(words[2])
        except ValueError:
            raise ValueError(f"无效数值：{words[2]}") from None
        if not math.isfinite(v) or v < 0:
            raise ValueError("增益必须为非负有限数")
        return (words[1], v)
    raise ValueError("支持命令：once、params、set speed_kp <值>、set speed_ki <值>")


def start_reader(q):
    def run():
        while True:
            line = sys.stdin.readline()
            if not line:
                return
            words = line.split()
            if not words:
                continue
            try:
                q.put(parse_cmd(words))
            except ValueError as e:
                print(f"  （未执行：{e}）", flush=True)
    threading.Thread(target=run, daemon=True).start()


def main():
    parser = argparse.ArgumentParser(description="Chassis_JM：经 OpenOCD 不停核监控与在线调参")
    parser.add_argument("--elf", default=DEFAULT_ELF, help="底盘 ELF 路径（默认 build/Debug/Chassis_JM.elf）")
    parser.add_argument("--openocd", default=DEFAULT_OPENOCD, help="OpenOCD 路径")
    parser.add_argument("--cfg", default=DEFAULT_CFG, help="OpenOCD 配置文件")
    parser.add_argument("--port", type=int, default=6666, help="OpenOCD TCL 端口")
    parser.add_argument("--period", type=float, default=0.2, help="刷新周期（秒）")
    parser.add_argument("--once", action="store_true", help="读一次全量信息后退出")
    parser.add_argument("command", nargs="*", help="params 或 set speed_kp|speed_ki <值>")
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    args = parser.parse_args()

    cmd = None
    if args.command:
        try:
            cmd = parse_cmd(args.command)
        except ValueError as e:
            parser.error(str(e))

    symbols, yaw_kind = find_symbols(args.elf)
    ocd, proc = connect(args)
    try:
        s = read_state(ocd, symbols, yaw_kind)
        probs = layout_problems(s)
        if probs:
            sys.exit("读到的内存布局与 ELF 对不上：\n  " + "\n  ".join(probs))
        if cmd is not None:
            if cmd[0] == "params":
                print_params(s)
            elif cmd[0] == "once":
                print_full(s)
            else:
                write_speed_gain(ocd, symbols, s, cmd[0], cmd[1])
        elif args.once:
            print_full(s)
        else:
            q = queue.Queue()
            start_reader(q)
            print("持续监控底盘中，Ctrl+C 退出。可直接输入：once、params、set speed_kp <值>、set speed_ki <值>", flush=True)
            line = 0
            while True:
                print_line(read_state(ocd, symbols, yaw_kind), header=(line % 20 == 0))
                line += 1
                while not q.empty():
                    c = q.get()
                    cur_s = read_state(ocd, symbols, yaw_kind)
                    if c[0] == "once":
                        print_full(cur_s)
                    elif c[0] == "params":
                        print_params(cur_s)
                    else:
                        write_speed_gain(ocd, symbols, cur_s, c[0], c[1])
                    line = 0
                time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ConnectionError, OSError) as e:
        hint = f"\nOpenOCD 日志：{proc.log_path}" if proc is not None else ""
        sys.exit(f"读写失败：{e}{hint}")
    finally:
        if proc is not None:
            try:
                ocd.command("shutdown")
            except (ConnectionError, OSError):
                pass
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.terminate()


if __name__ == "__main__":
    main()
