#!/usr/bin/env python3
"""Gimbal_test_JM 的读数脚本：通过 OpenOCD（DAPLink）不停核读写云台、ins 的变量。yaw、pitch 两个轴都读。

用法（程序已经烧进板子在跑）。在哪个目录下运行都行，路径写全：
    python C:/Project/RM_Infantry/Gimbal/Gimbal_test_JM/tools/gimbal_watch.py
下面简写成 gimbal_watch.py：
    gimbal_watch.py                     一直读，每 0.2 s 打一行，Ctrl+C 退出（一行约 130 个字，窗口拉宽一点）
    gimbal_watch.py --once              读一次，打全部字段；有问题时给出该查什么
    gimbal_watch.py set mode 1          写 gimbal_test.gimbal_mode：0 无力 / 1 编码器 / 2 IMU（模式 2 要输入 y 确认）
    gimbal_watch.py set yaw 30          写 gimbal_test.yaw_deg（度）；set pitch 10 写 pitch_deg
    gimbal_watch.py add yaw 5           gimbal_test.yaw_deg 加 5°；add pitch 同理
    gimbal_watch.py set chassis 3       写 gimbal_test.chassis_mode：0 无力 / 1 不跟随 / 2 跟随 / 3 小陀螺（1~3 要输入 y
                                        确认）。2、3 要云台实际在模式 2，否则发给底盘的是 1；ch 列是真正发出去的那个
    gimbal_watch.py set speed_kp 0.016  改 yaw 速度环的 Kp（板子复位后回到 gimbal_config.h 里的值）
    gimbal_watch.py set speed_ki 0.2    改 yaw 速度环的 Ki（同上）。PID 在 Ki = 0 时积分照样在攒，直接改会让 I 项一下顶到
                                        限幅，所以脚本先处理积分：原来 Ki 是 0 就清零，不是 0 就按比例缩放，I 项不跳
    gimbal_watch.py set angle_kp 12     改 yaw 角度环的 Kp（同上）
    gimbal_watch.py set pitch_speed_kp 0.004   pitch 的三个：pitch_speed_kp、pitch_speed_ki、pitch_angle_kp，和 yaw 的一样
    gimbal_watch.py set inertia 0.025   改 yaw 加速度前馈用的转动惯量（kg·m²，0 是不加；同上）；pitch 的是 pitch_inertia
    gimbal_watch.py params              列出上面这些能在线改的参数：板子上的值和 gimbal_config.h 对照，不一样的标 *；
                                        再列只在源码里的（前馈、斜坡），以及板子上和源码对不上的限幅、中值、限位（说明没重新烧）
    gimbal_watch.py save                把板子上和源码不一样的那几个写回 gimbal_config.h（先列出来，输入 y 才写；
                                        只改 #define 后面的数，注释、对齐不动。CLion 里这个文件有没保存的改动时先保存）

- 边看边改：一直读的时候，直接在同一个窗口里输入命令再回车，比如 set mode 1、add yaw 5、set speed_kp 0.002
  （和上面一样，只是不写前面的 python 和路径），还有 once（打全部字段）、params、save。
  输入的字会和刷新的行混在一起，打完回车就行；save 列出要改的以后停止刷新，等输入 y。
  也可以另开一个终端运行完整的命令，它会连上一直读的那个起的 OpenOCD（127.0.0.1:6666）。
- 在 PowerShell 提示符下直接敲 set mode 1 不行：PowerShell 把 set 当成它自己的 Set-Variable，不报错、也不碰板子。
  要么在一直读的窗口里输入，要么写全 python 和脚本路径。
- 切模式和改目标要分两次：切模式后的第一个循环里，yaw_deg 会被同步成新模式下的当前角（gimbal_test_cmd.c），
  和切模式同时写进去的目标会被覆盖。
- 变量地址用 arm-none-eabi-nm 从 ELF 里查，ELF 要和板子里的程序是同一次编译的。开头先核对符号的大小，
  再核对几个一定成立的数（方向是 ±1、两个环的输出限幅正负对称、加热 PID 限在 0~1 等），对不上就报错退出，什么都不写。
- 先连 127.0.0.1:6666（OpenOCD 的 TCL 端口）；连不上就自己起一个 OpenOCD，退出时用 shutdown 关掉。
  脚本起的 OpenOCD 只连不复位、不停核。连接这部分和 Device_Test/RS05_test/tools/rs05_watch.py 一样，改了一边另一边也看一下。
- DAPLink 同时只能给一个 OpenOCD 用：CLion 的调试会话开着时这里起不来，先停掉调试。脚本开着时 CLion 也烧不了，先 Ctrl+C。
- 结构体的布局写死在下面，对应 gimbal_test_cmd.h 的 GimbalTest_t、gimbal.c 的 GimbalAxis_t、ins.h 的 InsFeedback_t、
  PID.h 的 PID_t、jm.h 的 JM_Motor_t；改了要跟着改（变量大小变了，脚本会报错）。
- 提示里用到的几个常数（标定样本数、到温超时等）从工程源码里读。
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
import unicodedata

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(HERE)
DEFAULT_ELF = os.path.join(PROJECT_DIR, "build", "Debug", "Gimbal_test_JM.elf")
CONFIG_H = os.path.join(PROJECT_DIR, "App", "gimbal", "gimbal_config.h")
LOG_DIR = os.path.join(PROJECT_DIR, "logs")     # pid_step.py、pitch_gravity.py、yaw_friction.py 存数据的地方
DEFAULT_OPENOCD = r"D:\DevEnv\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe"
DEFAULT_CFG = r"D:\OpenOCD_Config\DAPLink\stm32f4.cfg"
TCL_TERMINATOR = b"\x1a"
CAN1_ESR = 0x40006418           # bxCAN 错误状态寄存器：bit2 BOFF、bit6~4 LEC、bit23~16 TEC、bit31~24 REC
TIM10_ARR = 0x4001442C          # C 板 IMU 加热 PWM（TIM10_CH1，PF6），占空比 = CCR1 / (ARR + 1)
TIM10_CCR1 = 0x40014434

# 结构体布局（用 arm-none-eabi-gdb 的 ptype /o 核对过）。arm-none-eabi-gcc 默认是短枚举：
# GimbalMode_e、ChassisMode_e 都只占 1 字节，所以 gimbal_mode 要按 8 位写，按 32 位写会把后面 3 个字节一起改掉。
# GimbalTest_t：gimbal_mode, yaw_deg, pitch_deg, chassis_mode, vx_mps, vy_mps, yaw_square_deg, pitch_square_deg, square_period_ms
TEST_FORMAT = "<BxxxffBxxxffffI"
TEST_MODE_OFFSET = 0
TEST_YAW_OFFSET = 4
TEST_PITCH_OFFSET = 8
TEST_CHASSIS_OFFSET = 12        # chassis_mode，也是 1 字节
TEST_VX_OFFSET = 16             # vx_mps，沿枪口为正，m/s
TEST_VY_OFFSET = 20             # vy_mps，枪口左边为正，m/s
CHASSIS_V_MAX = 2.0             # set vx / vy 的安全上限（m/s）
# GimbalAxis_t：motor, direction, zero_rad, min_deg, max_deg, inertia_kgm2, angle_pid, speed_pid, angle_deg, rate_dps,
# target_deg, ramp_dps
AXIS_FORMAT = "<32sbxxxffff60s60sffff"
AXIS_INERTIA_OFFSET = 48
AXIS_ANGLE_PID_OFFSET = 52
AXIS_SPEED_PID_OFFSET = 112
# JM_Motor_t：id, enable, current_a, driving, sequence, status_tick, position_rad, velocity_rad_s, feedback_tick, fault, warning
MOTOR_FORMAT = "<BBxxfBBxxIffIHBx"
# PID_t：14 个 float，再加 initialized
PID_FORMAT = "<14fB3x"
PID_FIELDS = ("Kp", "Ki", "Kd", "target", "actual", "last_actual", "error0", "error1", "integral", "out",
              "outMax", "outMin", "integralMax", "integralMin", "initialized")
# InsFeedback_t：valid, yaw_deg, pitch_deg, yaw_rate_dps, pitch_rate_dps
INS_FORMAT = "<Bxxxffff"

# 要读的变量和它们的大小。nm -S 查到的大小对不上，说明结构体改过了，上面的布局要跟着改
SYMBOLS = {
    "gimbal_test": struct.calcsize(TEST_FORMAT),
    "gimbal_yaw": struct.calcsize(AXIS_FORMAT),
    "gimbal_pitch": struct.calcsize(AXIS_FORMAT),
    "gimbal_mode": 1,
    "gimbal_fault": 1,
    "ins_feedback": struct.calcsize(INS_FORMAT),
    "ins_bmi088_temp_pid": struct.calcsize(PID_FORMAT),
    "ins_calibrate_count": 4,
    "ins_last_tick": 4,
    "ins_init_status": 1,
    "uwTick": 4,
}

# 提示里用的常数：在哪个源文件里、宏叫什么
CONSTANTS = {
    "samples": ("App/ins/ins.c", "INS_CALIBRATE_SAMPLES"),
    "band": ("App/ins/ins.c", "INS_TEMP_BAND_C"),
    "heat_timeout": ("App/ins/ins_config.h", "INS_HEAT_TIMEOUT_MS"),
    "offline": ("App/gimbal/gimbal.c", "GIMBAL_OFFLINE_TIMEOUT_MS"),
}

# set / add 能写的量：名字 → (变量, 偏移, 类型)。PID_t 里 Kp 偏移 0、Ki 偏移 4、integral 偏移 32
PID_KI_OFFSET = 4
PID_INTEGRAL_OFFSET = 32
WRITABLE = {
    "mode": ("gimbal_test", TEST_MODE_OFFSET, "u8"),
    "yaw": ("gimbal_test", TEST_YAW_OFFSET, "f32"),
    "pitch": ("gimbal_test", TEST_PITCH_OFFSET, "f32"),
    "speed_kp": ("gimbal_yaw", AXIS_SPEED_PID_OFFSET, "f32"),
    "speed_ki": ("gimbal_yaw", AXIS_SPEED_PID_OFFSET + PID_KI_OFFSET, "f32"),
    "angle_kp": ("gimbal_yaw", AXIS_ANGLE_PID_OFFSET, "f32"),
    "pitch_speed_kp": ("gimbal_pitch", AXIS_SPEED_PID_OFFSET, "f32"),
    "pitch_speed_ki": ("gimbal_pitch", AXIS_SPEED_PID_OFFSET + PID_KI_OFFSET, "f32"),
    "pitch_angle_kp": ("gimbal_pitch", AXIS_ANGLE_PID_OFFSET, "f32"),
    "inertia": ("gimbal_yaw", AXIS_INERTIA_OFFSET, "f32"),
    "pitch_inertia": ("gimbal_pitch", AXIS_INERTIA_OFFSET, "f32"),
    "chassis": ("gimbal_test", TEST_CHASSIS_OFFSET, "u8"),
    "vx": ("gimbal_test", TEST_VX_OFFSET, "f32"),
    "vy": ("gimbal_test", TEST_VY_OFFSET, "f32"),
}
WRITABLE_NAMES = {"mode": "gimbal_test.gimbal_mode", "yaw": "gimbal_test.yaw_deg", "pitch": "gimbal_test.pitch_deg",
                  "chassis": "gimbal_test.chassis_mode", "vx": "gimbal_test.vx_mps", "vy": "gimbal_test.vy_mps",
                  "speed_kp": "gimbal_yaw.speed_pid.Kp", "speed_ki": "gimbal_yaw.speed_pid.Ki",
                  "angle_kp": "gimbal_yaw.angle_pid.Kp",
                  "pitch_speed_kp": "gimbal_pitch.speed_pid.Kp", "pitch_speed_ki": "gimbal_pitch.speed_pid.Ki",
                  "pitch_angle_kp": "gimbal_pitch.angle_pid.Kp",
                  "inertia": "gimbal_yaw.inertia_kgm2", "pitch_inertia": "gimbal_pitch.inertia_kgm2"}
INERTIA_MAX = 0.1               # set inertia 的上限（kg·m²）：yaw 车上估的约 0.02，多写一个 0 会让加速度前馈大 10 倍

# params / save：能在线改的量。gimbal_config.h 里的宏是 GIMBAL_YAW_ / GIMBAL_PITCH_ 加第一项
TUNABLES = (("SPEED_KP", "速度环 Kp", lambda a: a["speed_pid"]["Kp"]),
            ("SPEED_KI", "速度环 Ki", lambda a: a["speed_pid"]["Ki"]),
            ("ANGLE_KP", "角度环 Kp", lambda a: a["angle_pid"]["Kp"]),
            ("INERTIA_KGM2", "J（kg·m²）", lambda a: a["inertia"]))
# 初始化时从源码抄进 RAM、脚本不改的量：和源码对不上说明板子上的程序不是现在的源码编的。(说明, 宏, 取值)
BUILD_CHECKS = (("电流限幅", "GIMBAL_CURRENT_LIMIT", lambda a, n: a["speed_pid"]["outMax"]),
                ("角速度限幅", "GIMBAL_SPEED_LIMIT_DPS", lambda a, n: a["angle_pid"]["outMax"]),
                ("方向", "GIMBAL_{N}_DIRECTION", lambda a, n: a["direction"]),
                ("中值", "GIMBAL_{N}_ZERO_RAD", lambda a, n: a["zero_rad"]),
                ("限位下", "GIMBAL_{N}_MIN_DEG", lambda a, n: a["min_deg"]),
                ("限位上", "GIMBAL_{N}_MAX_DEG", lambda a, n: a["max_deg"]),
                ("节点号", "GIMBAL_{N}_CAN_ID", lambda a, n: a["motor_id"]))
# 只在源码里（编译进去的常数，运行中改不了）：(说明, 宏, 单位, 显示时乘的系数)
SOURCE_ONLY = (("pitch 重力前馈", "GIMBAL_PITCH_GRAVITY_FF", "A", 1.0),
               ("pitch 摩擦前馈", "GIMBAL_PITCH_FRICTION_FF", "A", 1.0),
               ("yaw 摩擦前馈库仑项", "GIMBAL_YAW_FRICTION_FF", "A", 1.0),
               ("粘滞项", "GIMBAL_YAW_VISCOUS_FF", "A/(°/s)", 1.0),
               ("斜坡最大速度", "GIMBAL_RAMP_DEG_PER_MS", "°/s", 1000.0),
               ("最大加速度", "GIMBAL_RAMP_ACCEL_DPS2", "°/s²", 1.0),
               ("速度前馈系数", "GIMBAL_SPEED_FF_RATIO", "", 1.0))

MODE_NAMES = {0: "无力", 1: "编码器闭环", 2: "IMU 闭环"}
CHASSIS_MODE_NAMES = {0: "无力", 1: "不跟随", 2: "跟随", 3: "小陀螺"}   # chassis_link.h 的 ChassisMode_e
POSITIVE = {"yaw": "俯视逆时针", "pitch": "抬头"}       # 两个轴的正方向（gimbal_config.h 开头）
BMI088_NAMES = {0: "正常", 1: "加速度计 ID 不对", 2: "陀螺仪 ID 不对", 4: "SPI 出错",
                5: "配置回读不对", 6: "还没初始化"}
FAULT_BITS = {0: "过温", 1: "过流", 2: "过压", 3: "欠压", 4: "编码器", 5: "堵转/过载", 6: "驱动器",
              7: "指令超时", 8: "位置", 9: "相线", 10: "校准", 11: "电流采样"}
FAULT_LEASE = 1 << 7
WARN_HOT = 0x01
WARN_ABS_UNKNOWN = 0x10
WARN_BITS = {0: "板温>=80C", 1: "母线电压", 2: "限流中", 3: "限力矩中", 4: "多圈未建立"}
LEC_NAMES = ["无错误", "填充错误", "格式错误", "没有应答", "隐性位错误", "显性位错误", "CRC 错误", "（软件设置）"]


def find_symbols(elf):
    nm = shutil.which("arm-none-eabi-nm")
    if nm is None:
        sys.exit("找不到 arm-none-eabi-nm（要在 PATH 里）")
    if not os.path.exists(elf):
        sys.exit(f"找不到 ELF：{elf}\n先在 CLion 里编译，或者用 --elf 指定（CLion 的输出目录可能是 cmake-build-debug）")
    out = subprocess.run([nm, "-S", elf], capture_output=True, text=True, check=True).stdout
    symbols = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4 and parts[3] in SYMBOLS:
            if parts[3] in symbols:
                sys.exit(f"ELF 里有两个 {parts[3]}（两个文件各有一个同名的 static 变量），脚本分不清用哪个")
            symbols[parts[3]] = (int(parts[0], 16), int(parts[1], 16))
    missing = [name for name in SYMBOLS if name not in symbols]
    if missing:
        sys.exit(f"ELF 里没有这些变量：{', '.join(missing)}（是不是 Gimbal_test_JM 的 ELF？是不是旧版本？）")
    wrong = [f"{name} {symbols[name][1]} 字节（脚本按 {size} 字节读）"
             for name, size in SYMBOLS.items() if symbols[name][1] != size]
    if wrong:
        sys.exit("这些变量的大小和脚本里的布局对不上，结构体改过了，脚本开头的 *_FORMAT 要跟着改：\n  "
                 + "\n  ".join(wrong))
    return symbols


def read_constants():
    """从工程源码里读提示要用的几个宏（去掉括号和 U / f 后缀），读不到的是 None，提示里就不写那个数。"""
    values = {}
    for key, (path, name) in CONSTANTS.items():
        values[key] = None
        try:
            with open(os.path.join(PROJECT_DIR, path), encoding="utf-8", errors="replace") as f:
                text = f.read()
        except OSError:
            continue
        match = re.search(rf"^[ \t]*#define[ \t]+{name}[ \t]+\(?([-+]?[0-9.]+)[uUfF]*\)?", text, re.M)
        if match:
            values[key] = float(match.group(1))
    return values


# #define 名字  数（可以带括号、负号、指数、U / f 后缀），后面只能是注释或行尾：值是表达式的宏不算
DEFINE_RE = r"^([ \t]*#define[ \t]+{name}[ \t]+)(\(?[-+]?[0-9.]+(?:[eE][-+]?[0-9]+)?[uUfF]*\)?)([ \t]*)(?=//|/\*|\r?$)"


def read_defines(path=CONFIG_H):
    """源码里所有 GIMBAL_ 开头、值是一个数的宏：{名字: 数}。读不到文件返回空字典。"""
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        return {}
    values = {}
    for match in re.finditer(DEFINE_RE.format(name=r"(GIMBAL_\w+)"), text, re.M):
        values[match.group(2)] = float(match.group(3).strip("()").rstrip("uUfF"))
    return values


def read_define(relpath, name):
    """工程里某个文件的一个宏，读不到返回 None。"""
    return read_defines(os.path.join(PROJECT_DIR, relpath)).get(name)


def text_width(text):
    """终端里占几格：中文和全角符号占两格。"""
    return sum(2 if unicodedata.east_asian_width(ch) in "WF" else 1 for ch in text)


def pad(text, width, right=False):
    """按终端格数补空格对齐（中文占两格）。"""
    fill = " " * max(0, width - text_width(text))
    return fill + text if right else text + fill


def same_value(a, b):
    """板子上的 float32 和源码里写的数是不是同一个（float32 只有 7 位有效数字）。"""
    return math.isclose(a, b, rel_tol=1e-5, abs_tol=1e-9)


def config_changes(s, defines=None):
    """能在线改的量里，板子上和 gimbal_config.h 不一样的：[(宏, 板子上的值, 源码的值)]。源码里没有的宏不算。"""
    defines = read_defines() if defines is None else defines
    changes = []
    for name, a in axes(s):
        for suffix, _, get in TUNABLES:
            macro = f"GIMBAL_{name.upper()}_{suffix}"
            if macro in defines and not same_value(get(a), defines[macro]):
                changes.append((macro, get(a), defines[macro]))
    return changes


def build_mismatches(s, defines):
    """板子上和源码对不上、脚本又不改的量（限幅、方向、中值、限位、节点号）：说明板子上的程序是旧的。"""
    out = []
    for name, a in axes(s):
        for text, macro, get in BUILD_CHECKS:
            macro = macro.format(N=name.upper())
            if macro in defines and not same_value(get(a, name), defines[macro]):
                out.append(f"{name} {text} {get(a, name):g}（源码 {defines[macro]:g}）")
    return out


def print_params(s):
    defines = read_defines()
    if not defines:
        print(f"读不到 {CONFIG_H}，只列板子上的值")
    changed = {macro for macro, _, _ in config_changes(s, defines)}
    print("能在线改的参数，板子上的值（* 是和 gimbal_config.h 不一样的，括号里是源码的）：")
    print(f"  {pad('', 12)}{pad('yaw', 26)}pitch")
    for suffix, label, get in TUNABLES:
        cells = []
        for name, a in axes(s):
            macro = f"GIMBAL_{name.upper()}_{suffix}"
            cells.append(f"{get(a):g}" + (f" *（{defines[macro]:g}）" if macro in changed else ""))
        print(f"  {pad(label, 12)}{pad(cells[0], 26)}{cells[1]}")
    source = [f"{label} {defines[macro] * scale:g}{(' ' + unit) if unit else ''}"
              for label, macro, unit, scale in SOURCE_ONLY if macro in defines]
    if source:
        print("只在源码里、改了要重新编译烧录：" + "，".join(source))
    stale = build_mismatches(s, defines)
    if stale:
        print("板子上的程序和现在的源码对不上（脚本不改这些，是没重新烧）：" + "，".join(stale))
    if changed:
        print("要把带 * 的写回 gimbal_config.h：save")


def c_float(value):
    """写进源码的样子：6 位有效数字、带 f，负数加括号（和源码里的写法一样）。"""
    text = f"{value:.6g}"
    if "e" not in text and "." not in text:
        text += ".0"
    text += "f"
    return f"({text})" if value < 0 else text


def write_config(changes, path=CONFIG_H):
    """把 changes 里的值写进 gimbal_config.h：只换 #define 后面那个数，后面注释的起始列尽量不动；换行符照原样。"""
    with open(path, encoding="utf-8", newline="") as f:
        text = f.read()
    for macro, value, _ in changes:
        def replace(m):
            new = c_float(value)
            # 数后面跟着空格和注释时，空格跟着增减，注释还从原来那一列开始（最少留一个空格）；
            # 中间有 tab 时算不准列，照原样留着
            spaces = m.group(3)
            if spaces and "\t" not in spaces and m.end() < len(m.string) and m.string[m.end()] not in "\r\n":
                spaces = " " * max(1, len(m.group(2)) + len(spaces) - len(new))
            return m.group(1) + new + spaces
        text, count = re.subn(DEFINE_RE.format(name=macro), replace, text, count=1, flags=re.M)
        if count != 1:
            raise RuntimeError(f"gimbal_config.h 里找不到 {macro}")
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write(text)


def print_changes(changes):
    print("板子上和 gimbal_config.h 不一样的：")
    for macro, board, source in changes:
        print(f"  {pad(macro, 30)}{source:g} → {c_float(board)}")


def save_config(changes):
    write_config(changes)
    print(f"写进去了（{len(changes)} 个）：{CONFIG_H}。板子上已经是这组值，不用为它重新烧；下次编译烧录也是这组。")


class OpenOcd:
    """OpenOCD 的 TCL 端口：发一条命令加 0x1a，回一个结果加 0x1a。"""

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
        # catch 住错误，失败时结果以 ERROR: 开头，和正常结果区分开。
        # 很多错误 OpenOCD 只写进它自己的日志，这里拿到的原因是空的
        reply = self.command(f"if {{[catch {{{tcl}}} v]}} {{set v \"ERROR: $v\"}} else {{set v}}")
        if reply.startswith("ERROR:"):
            reason = reply[6:].strip() or "OpenOCD 没给原因，看它的日志"
            raise RuntimeError(f"{tcl}：{reason}")
        return reply

    # OpenOCD 0.12.0 只有 target 下的 read_memory / write_memory（stm32f4x.cpu read_memory ...），没有全局的
    def read(self, address, width, count):
        reply = self._checked(f"[target current] read_memory 0x{address:08x} {width} {count}")
        values = [int(v, 0) for v in reply.split()]
        if len(values) != count:
            raise RuntimeError(f"read_memory 0x{address:08x} 只回了 {len(values)} 个值：{reply}")
        return values

    def read_bytes(self, address, size):
        words = self.read(address, 32, (size + 3) // 4)
        return struct.pack(f"<{len(words)}I", *words)[:size]

    def write(self, address, width, values):
        self._checked(f"[target current] write_memory 0x{address:08x} {width} {{{' '.join(hex(v) for v in values)}}}")


class StartupError(Exception):
    pass


def spawn_openocd(args, exe, log_path):
    """起一个 OpenOCD，等它连上板子。失败时抛 StartupError（带日志最后几行）。"""
    log = open(log_path, "w", encoding="utf-8", errors="replace")
    # 只要 TCL 端口；gdb、telnet 端口关掉，免得和别的 OpenOCD 抢 3333 / 4444。
    # 单独一个进程组：控制台里按 Ctrl+C 只到脚本，由脚本发 shutdown 让 OpenOCD 正常退出。
    # 不这样的话 OpenOCD 会跟着被打断，DAPLink 里留下没收的应答，下一次连会报 "CMSIS-DAP command mismatch"
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if os.name == "nt" else 0
    proc = subprocess.Popen([exe, "-f", args.cfg, "-c", f"tcl_port {args.port}",
                             "-c", "gdb_port disabled", "-c", "telnet_port disabled"],
                            stdout=log, stderr=subprocess.STDOUT, creationflags=flags)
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
            fail("OpenOCD 退出了")
        try:
            ocd = OpenOcd(socket.create_connection(("127.0.0.1", args.port), timeout=1.0))
            break
        except OSError:
            if time.time() > deadline:
                fail("OpenOCD 10 s 内没开 TCL 端口")
            time.sleep(0.2)
    # OpenOCD 先开端口、后连 DAPLink（init），init 做完才处理命令：第一条命令多等一会儿
    try:
        ocd.sock.settimeout(15.0)
        ocd.command("target current")
        ocd.sock.settimeout(3.0)
    except (ConnectionError, OSError):
        fail("OpenOCD 没连上板子")
    return ocd, proc


def connect(args):
    """先连已经在跑的 OpenOCD；没有就自己起一个，返回 (OpenOcd, 自己起的进程或 None)。"""
    try:
        return OpenOcd(socket.create_connection(("127.0.0.1", args.port), timeout=1.0)), None
    except OSError:
        pass

    exe = args.openocd if os.path.exists(args.openocd) else shutil.which("openocd")
    if exe is None:
        sys.exit(f"找不到 OpenOCD：{args.openocd}（用 --openocd 指定）")
    log_path = os.path.join(tempfile.gettempdir(), "gimbal_jm_watch_openocd.log")
    try:
        return spawn_openocd(args, exe, log_path)
    except StartupError as first:
        # 上一个 OpenOCD 被半路打断时，DAPLink 里会留一个没收的应答，第一次连会报 command mismatch，
        # 这一次把它收掉了，再连一次一般就好
        if "command mismatch" not in str(first):
            sys.exit(f"{first}\n（DAPLink 没插好、板子没电，或者被 CLion 占着？）")
    try:
        return spawn_openocd(args, exe, log_path)
    except StartupError as second:
        sys.exit(f"{second}\n（连了两次都不行：拔插一下 DAPLink 再试）")


# ---------- 读 ----------

def unpack_pid(raw):
    return dict(zip(PID_FIELDS, struct.unpack(PID_FORMAT, raw)))


def unpack_axis(raw):
    """GimbalAxis_t（gimbal_yaw / gimbal_pitch）拆成字典。"""
    axis = struct.unpack(AXIS_FORMAT, raw)
    motor = struct.unpack(MOTOR_FORMAT, axis[0])
    a = {
        "direction": axis[1], "zero_rad": axis[2], "min_deg": axis[3], "max_deg": axis[4], "inertia": axis[5],
        "angle_pid": unpack_pid(axis[6]), "speed_pid": unpack_pid(axis[7]),
        "angle": axis[8], "rate": axis[9], "target": axis[10], "ramp": axis[11],
        "motor_id": motor[0], "enable": motor[1], "iq": motor[2], "driving": motor[3],
        "sequence": motor[4], "status_tick": motor[5], "pos": motor[6], "vel": motor[7],
        "fb_tick": motor[8], "fault": motor[9], "warning": motor[10],
    }
    # 发给电机的是 direction × 电流（gimbal.c 的 Gimbal_AxisOutput），再乘一次方向就是按云台正方向的电流
    a["current"] = a["direction"] * a["iq"]
    return a


def read_state(ocd, symbols):
    """yaw 的字段放在最外层（yaw_friction.py 也这样用），pitch 的在 s["pitch"] 里，键名和 yaw 一样。"""
    # 先读 tick，紧接着读两个电机（在 gimbal_yaw、gimbal_pitch 里）和 ins 的最后样本时间。经 DAPLink 每读一次要 1~2 ms，
    # 中间隔的读越多，算出来的“几毫秒前”就越大（最后才读 tick 的话，正常时也显示 19~20 ms）。
    # 时间戳比 tick 新时按 0 算（tick_age）
    tick = ocd.read(symbols["uwTick"][0], 32, 1)[0]
    s = unpack_axis(ocd.read_bytes(*symbols["gimbal_yaw"]))
    s["pitch"] = unpack_axis(ocd.read_bytes(*symbols["gimbal_pitch"]))
    ins_last = ocd.read(symbols["ins_last_tick"][0], 32, 1)[0]
    test = struct.unpack(TEST_FORMAT, ocd.read_bytes(*symbols["gimbal_test"]))
    ins = struct.unpack(INS_FORMAT, ocd.read_bytes(*symbols["ins_feedback"]))
    s.update({
        "cmd_mode": test[0], "yaw_cmd": test[1], "pitch_cmd": test[2],
        "chassis_cmd": test[3], "vx_cmd": test[4], "vy_cmd": test[5],
        "valid": ins[0], "imu_yaw": ins[1], "imu_pitch": ins[2], "imu_yaw_rate": ins[3], "imu_pitch_rate": ins[4],
        "temp_pid": unpack_pid(ocd.read_bytes(*symbols["ins_bmi088_temp_pid"])),
        "mode": ocd.read(symbols["gimbal_mode"][0], 8, 1)[0],
        "lock": ocd.read(symbols["gimbal_fault"][0], 8, 1)[0],
        "ins_status": ocd.read(symbols["ins_init_status"][0], 8, 1)[0],
        "cal": ocd.read(symbols["ins_calibrate_count"][0], 32, 1)[0],
        "ins_last": ins_last, "tick": tick,
    })
    esr = ocd.read(CAN1_ESR, 32, 1)[0]
    arr = ocd.read(TIM10_ARR, 32, 1)[0]
    ccr = ocd.read(TIM10_CCR1, 32, 1)[0]
    s.update(tec=(esr >> 16) & 0xFF, rec=(esr >> 24) & 0xFF, lec=(esr >> 4) & 0x7, boff=(esr >> 2) & 1,
             heat=(ccr / (arr + 1)) if arr else 0.0)
    return s


def axes(s):
    return (("yaw", s), ("pitch", s["pitch"]))


def chassis_sent(s):
    """发给底盘的模式：跟随、小陀螺要云台实际在模式 2，不然 gimbal_test_cmd.c 降成 1（不跟随）。"""
    if s["chassis_cmd"] in (2, 3) and s["mode"] != 2:
        return 1
    return s["chassis_cmd"]


def layout_problems(s):
    """ELF 不是板子里那次编译的时候地址是错的，这几条基本不可能同时成立。返回不成立的那几条。"""
    temp = s["temp_pid"]
    checks = []
    for name, a in axes(s):
        angle, speed = a["angle_pid"], a["speed_pid"]
        checks += [
            (a["direction"] in (-1, 1), f"gimbal_{name}.direction = {a['direction']}（应为 1 或 -1）"),
            (1 <= a["motor_id"] <= 63, f"gimbal_{name}.motor.id = {a['motor_id']}（JM 节点号应在 1~63）"),
            (a["min_deg"] < a["max_deg"], f"{name} 限位 {a['min_deg']:g} ~ {a['max_deg']:g}"),
            (0.0 <= a["inertia"] <= INERTIA_MAX, f"gimbal_{name}.inertia_kgm2 = {a['inertia']:g}（应在 0~{INERTIA_MAX:g}）"),
            (angle["outMax"] > 0 and angle["outMin"] == -angle["outMax"],
             f"{name} 角度环输出限幅 {angle['outMin']:g} ~ {angle['outMax']:g}（应正负对称）"),
            (speed["outMax"] > 0 and speed["outMin"] == -speed["outMax"],
             f"{name} 速度环输出限幅 {speed['outMin']:g} ~ {speed['outMax']:g}（应正负对称）"),
        ]
    checks += [
        ((temp["outMin"], temp["outMax"], temp["integralMin"], temp["integralMax"]) == (0.0, 1.0, 0.0, 1.0),
         f"加热 PID 限幅 {temp['outMin']:g} ~ {temp['outMax']:g}（应为 0 ~ 1）"),
        (s["mode"] <= 2 and s["lock"] <= 1, f"gimbal_mode = {s['mode']}、gimbal_fault = {s['lock']}"),
    ]
    return [text for ok, text in checks if not ok]


# ---------- 显示 ----------

def tick_age(s, past_tick):
    return max(0, s["tick"] - past_tick)


def feedback_age(s, a):
    """a 是一个轴（s 本身是 yaw，s["pitch"] 是 pitch）。"""
    if a["fb_tick"] == 0:
        return "--"
    age = tick_age(s, a["fb_tick"])
    return str(age) if age < 1000 else ">1s"


# 每个轴：编码器角、斜坡后的目标、电流（都按云台正方向），反馈几毫秒前、电机 state、fault。
# 指令里的 yaw_deg / pitch_deg 不在这一行（--once 里有），这一行看的是斜坡后的目标
HEADER = (f"{'tick':>8} | {'T_C':>5} {'cal':>5} v {'imu_y':>7} {'imu_p':>7} | cmd md lk ch | "
          f"{'yaw':>7} {'y_tgt':>7} {'y_I':>6} {'fb':>3}  flt wn | {'pitch':>7} {'p_tgt':>7} {'p_I':>6} {'fb':>3}  flt wn | TEC LEC")


def bit_names(mask, table):
    return "、".join(text for bit, text in table.items() if mask & (1 << bit))


def axis_cells(s, a):
    cur = f"{a['current']:+6.3f}" if a['enable'] else "    --"
    return (f"{a['angle']:+7.2f} {a['target']:+7.2f} {cur} "
            f"{feedback_age(s, a):>3} {a['fault']:04X} {a['warning']:02X}")


def print_line(s, header):
    temp = s["temp_pid"]
    if header:
        print(HEADER)
    print(f"{s['tick']:>8} | {temp['actual']:5.1f} {s['cal']:>5} {s['valid']} {s['imu_yaw']:+7.2f} {s['imu_pitch']:+7.2f} | "
          f"{s['cmd_mode']:>3} {s['mode']:>2} {s['lock']:>2} {chassis_sent(s):>2} | "
          f"{axis_cells(s, s)} | {axis_cells(s, s['pitch'])} | "
          f"{s['tec']:>3} {s['lec']:>3}" + ("  BUS-OFF" if s["boff"] else ""), flush=True)


def hints(s, const):
    """按读到的状态给出该查什么、该怎么做。"""
    out = []
    temp = s["temp_pid"]
    samples, band, heat_timeout, offline = const["samples"], const["band"], const["heat_timeout"], const["offline"]

    if s["ins_status"] != 0:
        out.append(f"BMI088 初始化失败（{BMI088_NAMES.get(s['ins_status'], s['ins_status'])}），IMU 用不了，"
                   "模式 2 进不去。复位一次，还不行查 SPI。")
    elif not s["valid"]:
        if samples is not None and s["cal"] >= samples:
            out.append(f"ins 标定完了，但 valid 是 0：{tick_age(s, s['ins_last'])} ms 没有新样本（SPI / DMA 出错？）")
        elif (s["cal"] == 0 and band is not None and abs(temp["actual"] - temp["target"]) > band
              and (heat_timeout is None or s["tick"] < heat_timeout)):
            wait = "" if heat_timeout is None else f"；只插 USB 时加热没电，要等到上电 {heat_timeout / 1000:.0f} s 才不管温度直接标定"
            out.append(f"ins 在等温度：{temp['actual']:.2f} ℃，目标 {temp['target']:.1f} ℃，进到 ±{band:g} ℃ 以内才开始标定"
                       f"（要接 24 V 才加热{wait}）。C 板别动（装在车上时整车别动）。")
        else:
            total = "" if samples is None else f" / {samples:.0f}"
            out.append(f"ins 在标定：{s['cal']}{total}，C 板别动（装在车上时整车别动）。")

    limit = 100 if offline is None else offline
    silent = [(name, a) for name, a in axes(s) if a["fb_tick"] == 0 or tick_age(s, a["fb_tick"]) > limit]
    if silent:
        who = "、".join(name for name, _ in silent)
        if s["tec"] >= 128 or s["boff"] or s["lec"] in (4, 5):
            out.append(f"{who} 电机没回话，CAN1 发不出去（TEC 大 / 位错误）：查 C 板有没有 24 V 或 USB"
                       "（只接 DAPLink 时收发器没有 5 V）、CAN 线。")
        elif s["lec"] == 3:
            out.append(f"{who} 电机没回话，发出去的帧没人应答：查电机有没有电、CANH / CANL 有没有接反。")
        else:
            ids = "、".join(f"{name} {a['motor_id']}（GIMBAL_{name.upper()}_CAN_ID）" for name, a in silent)
            out.append(f"{who} 电机没回话，但帧发出去了、有人应答：查电机节点号（程序里是 {ids}），"
                       "可用 Device_Test/JM_test 的 jm_watch.py scan 查总线上有哪些节点。")
    for name, a in axes(s):
        if a["fault"]:
            msg = f"{name} 电机报故障（{bit_names(a['fault'], FAULT_BITS)}），算掉线。给电机断电重上，或用 JM_test/jm_watch.py clear 清。"
            if a["fault"] & FAULT_LEASE:
                msg += "指令超时是 1.8 固件 50 ms 租约：出力时板子停过（断点/复位/烧录）就会报。"
            out.append(msg)
        elif a["warning"] & WARN_ABS_UNKNOWN and a["fb_tick"] != 0:
            out.append(f"{name} 电机多圈位置未建立（warning 0x{a['warning']:02X}），关桥状态下等待自动定圈。")
    if s["lock"]:
        out.append("云台锁在 RELAX：闭环时有电机掉过线（yaw、pitch 都在线才算在线），或者模式 2 时 IMU 无效。"
                   "先 set mode 0，再切回去。")
    zero = [name for name, a in axes(s) if a["zero_rad"] == 0.0]
    if zero:
        out.append(f"{'、'.join(zero)} 的中值还是占位的 0（gimbal_config.h 的 GIMBAL_*_ZERO_RAD）：第一次闭环以前，"
                   "先在模式 0 下扶到正前方 / 水平，读下面的 position_rad 填进去。")
    if s["cmd_mode"] > 2:
        out.append(f"gimbal_mode = {s['cmd_mode']} 不是 0~2（测试用的模式 3 已经删了），改回 0~2。")
    if chassis_sent(s) != s["chassis_cmd"]:
        out.append(f"底盘指令是 {s['chassis_cmd']}（{CHASSIS_MODE_NAMES[s['chassis_cmd']]}），但云台实际不在模式 2，"
                   "发给底盘的是 1（不跟随）：云台进了模式 2 自动恢复。")
    return out


def print_axis(s, name, a):
    print(f"{name} 轴：angle_deg {a['angle']:+.2f}  rate_dps {a['rate']:+.2f}  target_deg {a['target']:+.2f}"
          f"  ramp_dps {a['ramp']:+.1f}"
          f"（方向 {a['direction']:+d}，中值 {a['zero_rad']:.4f} rad，限位 {a['min_deg']:g} ~ {a['max_deg']:g}，"
          f"加速度前馈的 J {a['inertia']:g} kg·m²）")
    for loop, pid, unit in (("角度环", a["angle_pid"], "°/s"), ("速度环（target 含前馈）", a["speed_pid"], "A")):
        print(f"  {loop} Kp {pid['Kp']:g} Ki {pid['Ki']:g} Kd {pid['Kd']:g}：target {pid['target']:+.3f}  "
              f"actual {pid['actual']:+.3f}  out {pid['out']:+.4f} {unit}（限幅 ±{pid['outMax']:g}）")
    if a["enable"]:
        print(f"  发给电机的电流：{a['current']:+.3f} A（{POSITIVE[name]}为正；按电机自己的方向是 {a['iq']:+.3f} A）")
    else:
        print("  发给电机的电流：关桥（enable 0，不出力）")
    print(f"{name} 电机（JM 节点 {a['motor_id']}）：fault 0x{a['fault']:04X} {bit_names(a['fault'], FAULT_BITS) or '无'}，"
          f"warning 0x{a['warning']:02X} {bit_names(a['warning'], WARN_BITS) or '无'}，反馈 {feedback_age(s, a)} ms 前"
          f"{'（还没收到过）' if a['fb_tick'] == 0 else ''}，driving {a['driving']}")
    print(f"  position_rad {a['pos']:+.4f}（{math.degrees(a['pos']):+.2f}°）   velocity_rad_s {a['vel']:+.1f}")


def print_full(s, const):
    temp = s["temp_pid"]
    total = "" if const["samples"] is None else f" / {const['samples']:.0f}"
    print(f"HAL tick {s['tick']} ms；CAN1 TEC {s['tec']}、REC {s['rec']}、最近一次错误：{LEC_NAMES[s['lec']]}"
          + ("，BUS-OFF" if s["boff"] else ""))
    print(f"ins：BMI088 初始化 {s['ins_status']}（{BMI088_NAMES.get(s['ins_status'], '?')}）；"
          f"温度 {temp['actual']:.2f} ℃（目标 {temp['target']:.1f}），加热占空比 {s['heat'] * 100:.0f}%（TIM10 CCR1，PID {temp['out'] * 100:.0f}%）；"
          f"标定 {s['cal']}{total}，valid {s['valid']}；最后一个样本 {tick_age(s, s['ins_last'])} ms 前")
    print(f"  C 板 yaw {s['imu_yaw']:+.2f}°  pitch {s['imu_pitch']:+.2f}°  "
          f"yaw 角速度 {s['imu_yaw_rate']:+.2f} °/s  pitch 角速度 {s['imu_pitch_rate']:+.2f} °/s")
    print(f"指令（gimbal_test）：gimbal_mode {s['cmd_mode']} {MODE_NAMES.get(s['cmd_mode'], '（不认识）')}；"
          f"yaw_deg {s['yaw_cmd']:+.2f}  pitch_deg {s['pitch_cmd']:+.2f}")
    print(f"云台：实际模式 {s['mode']} {MODE_NAMES.get(s['mode'], '?')}，"
          + ("锁住了（gimbal_fault 1）" if s["lock"] else "没锁"))
    sent = chassis_sent(s)
    print(f"底盘指令（gimbal_test）：chassis_mode {s['chassis_cmd']} "
          f"{CHASSIS_MODE_NAMES.get(s['chassis_cmd'], '（不认识，底盘当无力）')}，"
          f"发出去的是 {sent} {CHASSIS_MODE_NAMES.get(sent, '（底盘当无力）')}；"
          f"vx {s['vx_cmd']:+.2f}  vy {s['vy_cmd']:+.2f} m/s（小陀螺转速在底盘的 chassis_config.h 里）")
    for name, a in axes(s):
        print_axis(s, name, a)
    for text in hints(s, const):
        print(f"提示：{text}")


# ---------- 写 ----------

USAGE = ("命令：set mode <0~2>、set yaw|pitch <度>、add yaw|pitch <度>、set speed_kp|speed_ki|angle_kp <值>（yaw）、"
         "set pitch_speed_kp|pitch_speed_ki|pitch_angle_kp <值>、set inertia|pitch_inertia <kg·m²>、"
         "set chassis <0~3>、set vx|vy <m/s>")


def parse_command(command):
    """检查命令（拆好的几个词），返回 (名字, 是不是加, 值)；不对时抛 ValueError，带说明。"""
    if len(command) != 3 or command[0] not in ("set", "add") or command[1] not in WRITABLE:
        raise ValueError(USAGE)
    action, name, text = command
    if action == "add" and name not in ("yaw", "pitch"):
        raise ValueError("add 只能用在 yaw、pitch 上：add yaw <度>、add pitch <度>")
    if name == "mode":
        if text not in ("0", "1", "2"):
            raise ValueError("mode 是 0~2：0 无力 / 1 编码器闭环 / 2 IMU 闭环")
        return name, False, int(text)
    if name == "chassis":
        if text not in ("0", "1", "2", "3"):
            raise ValueError("chassis 是 0~3：0 无力 / 1 不跟随 / 2 跟随 / 3 小陀螺")
        return name, False, int(text)
    try:
        value = float(text)
    except ValueError:
        raise ValueError(f"{name} 要是一个数：{text}") from None
    if not math.isfinite(value):
        raise ValueError(f"{name} 要是一个有限的数：{text}")
    if name.endswith(("_kp", "_ki")) and value < 0:
        raise ValueError("增益不能是负的（方向由 gimbal_config.h 的 GIMBAL_YAW_DIRECTION、GIMBAL_PITCH_DIRECTION 管）")
    if name.endswith("inertia") and not 0.0 <= value <= INERTIA_MAX:
        raise ValueError(f"转动惯量要在 0 ~ {INERTIA_MAX:g} kg·m²（0 是不加加速度前馈）")
    if name in ("vx", "vy") and not -CHASSIS_V_MAX <= value <= CHASSIS_V_MAX:
        raise ValueError(f"{name} 要在 -{CHASSIS_V_MAX:g} ~ +{CHASSIS_V_MAX:g} m/s 之间")
    return name, action == "add", value


def read_stdin_line():
    """读一行键盘输入；没有输入了（输入被重定向且读完）返回 None。"""
    line = sys.stdin.readline()
    return line if line else None


def confirm_mode2():
    print("模式 2（IMU 闭环）用 C 板的角度和角速度做反馈，C 板要装在云台上，跟着 yaw、pitch 一起转。\n"
          "第一次进模式 2 以前，先在模式 0 下手转云台：yaw 俯视逆时针转、pitch 往上抬时，imu_y、imu_p 要和\n"
          "yaw、pitch 一起变大。不一起变（C 板的朝向和 ins_config.h 的 INS_INSTALL_MATRIX 没对上），或者 C 板\n"
          "没装在云台上，进模式 2 时环是反的或者开的，电机会一直加速。")
    print("确定切到模式 2？输入 y 回车：", end="", flush=True)
    answer = read_stdin_line()
    return answer is not None and answer.strip().lower() == "y"


def confirm_chassis(value):
    """底盘 1~3 都会让四个轮子闭环：方向错的轮子哪怕目标是 0 也会自己越转越快。"""
    print(f"底盘切到 {value}（{CHASSIS_MODE_NAMES[value]}）：底盘的电机方向还没在车上核对过（chassis_config.h 里是推出来的"
          "四个 -1），方向错的轮子一闭环就会自己越转越快。第一次先把底盘架空、轮子离地，看四个轮子转向对了再落地；\n"
          "落地前确认周围没人、底盘板上没插线（小陀螺时会绕线）。要停：set chassis 0（立刻无力，滑着停）、"
          "set chassis 1（按斜坡停下）。")
    print("确定？输入 y 回车：", end="", flush=True)
    answer = read_stdin_line()
    return answer is not None and answer.strip().lower() == "y"


def confirmed(command):
    """要确认的命令先问；不用确认的直接 True。"""
    if command == ("mode", False, 2):
        return confirm_mode2()
    if command[0] == "chassis" and command[2] != 0:
        return confirm_chassis(command[2])
    return True


WORD_COMMANDS = ("once", "params", "save")     # 一个词的命令


class Prompt:
    """主循环要键盘确认（save）时用：键盘线程读到的下一行当回答，不当命令。主循环在等回答时不刷新。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.waiting = None

    def ask(self, tag):
        with self.lock:
            self.waiting = tag

    def take(self):
        with self.lock:
            tag, self.waiting = self.waiting, None
            return tag

    def active(self):
        with self.lock:
            return self.waiting is not None


def start_command_reader(commands, prompt):
    """一直读时另开一个线程读键盘：每行一条命令，检查好放进 commands 队列，由主循环在两次读数之间执行。
    这个线程只碰键盘，不碰 OpenOCD。"""
    def run():
        while True:
            line = read_stdin_line()
            if line is None:
                return
            tag = prompt.take()
            if tag is not None:
                commands.put(("answer", tag, line.strip().lower() == "y"))
                continue
            words = line.split()
            if not words:
                continue
            if len(words) == 1 and words[0] in WORD_COMMANDS:
                commands.put(words[0])
                continue
            try:
                command = parse_command(words)
            except ValueError as e:
                print(f"  （没执行：{e}；还能输入 once（全部字段）、params（参数对照）、save（写回源码））", flush=True)
                continue
            if not confirmed(command):
                print("  （没改）", flush=True)
                continue
            commands.put(command)

    threading.Thread(target=run, daemon=True).start()


def write_value(ocd, symbols, s, const, name, add, value, full=True):
    symbol, offset, kind = WRITABLE[name]
    address = symbols[symbol][0] + offset
    if name.endswith("speed_ki"):
        # PID 在 Ki = 0 时积分照样在攒（I 项乘出来是 0，不限幅），直接改 Ki 会让 I 项一下顶到限幅、电机猛甩。
        # 原来 Ki 是 0（或改成 0）就把积分清零；都不是 0 就按比例缩放，Ki × 积分不变。先写积分、再写 Ki
        pid = (s["pitch"] if symbol == "gimbal_pitch" else s)["speed_pid"]
        old_ki, integral = pid["Ki"], pid["integral"]
        integral = 0.0 if (old_ki == 0.0 or value == 0.0) else integral * old_ki / value
        ocd.write(symbols[symbol][0] + AXIS_SPEED_PID_OFFSET + PID_INTEGRAL_OFFSET, 32,
                  [struct.unpack("<I", struct.pack("<f", integral))[0]])
    if kind == "u8":
        ocd.write(address, 8, [value])
    else:
        if add:
            value += s[f"{name}_cmd"]
        ocd.write(address, 32, [struct.unpack("<I", struct.pack("<f", value))[0]])
    print(f"写进去了：{WRITABLE_NAMES[name]} = {value:g}")
    if name == "chassis" and value in (2, 3) and s["mode"] != 2:
        print(f"注意：云台现在不在模式 2，发给底盘的是 1（不跟随）；云台进了模式 2 自动变成 {value}。")
    if name in ("yaw", "pitch") and s["mode"] == 0:
        print(f"注意：云台现在是无力（实际模式 0），改了 {name}_deg 也不动；切模式时它会被同步成当前角，这次改的会被覆盖。")
    if name.endswith(("_kp", "_ki", "inertia")):
        print("注意：板子复位后回到 gimbal_config.h 里的值，调好了用 gimbal_watch.py 的 save 写回去。")
    if full:
        # 等程序跑几个周期（切模式时目标同步、JM 进闭环），再读一遍
        time.sleep(0.05)
        print()
        print_full(read_state(ocd, symbols), const)


def main():
    parser = argparse.ArgumentParser(description="Gimbal_test_JM：OpenOCD 不停核读写云台、ins 的变量")
    parser.add_argument("--elf", default=DEFAULT_ELF, help="烧进板子的那个 ELF（默认 build/Debug/Gimbal_test_JM.elf）")
    parser.add_argument("--openocd", default=DEFAULT_OPENOCD, help="没有在跑的 OpenOCD 时用来起一个")
    parser.add_argument("--cfg", default=DEFAULT_CFG, help="OpenOCD 的板子配置")
    parser.add_argument("--port", type=int, default=6666, help="OpenOCD 的 TCL 端口")
    parser.add_argument("--period", type=float, default=0.2, help="一直读时每行间隔，秒")
    parser.add_argument("--once", action="store_true", help="读一次，打全部字段")
    parser.add_argument("command", nargs="*", help="set mode|yaw|pitch|speed_kp|speed_ki|angle_kp|pitch_speed_kp|"
                        "pitch_speed_ki|pitch_angle_kp|inertia|pitch_inertia|chassis|vx|vy <值>、add yaw|pitch <度>、"
                        "params、save")
    # 固定 UTF-8：输出走管道（Git Bash 等）时 Python 默认用 GBK，中文会乱码。报错（sys.exit）走 stderr
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    args = parser.parse_args()

    command = None
    word = None
    if args.command:
        if len(args.command) == 1 and args.command[0] in ("params", "save"):
            word = args.command[0]
        else:
            try:
                command = parse_command(args.command)
            except ValueError as e:
                parser.error(str(e))
    if command is not None and not confirmed(command):
        sys.exit("没改。")
    symbols = find_symbols(args.elf)
    const = read_constants()
    ocd, proc = connect(args)
    try:
        state = read_state(ocd, symbols)
        problems = layout_problems(state)
        if problems:
            time.sleep(0.05)
            running = ocd.read(symbols["uwTick"][0], 32, 1)[0] != state["tick"]
            sys.exit("读到的数和 ELF 对不上，什么都没写：\n  " + "\n  ".join(problems) + "\n"
                     + ("ELF 和板子里的程序可能不是同一次编译的：重新烧一遍，或者用 --elf 指定烧进去的那个。" if running else
                        "uwTick 不涨，程序没在跑：可能卡在 Error_Handler（Robot_Init 里配置出错，比如两个电机 ID 一样）"
                        "或者 HardFault，也可能被调试器停住了。"))
        if command is not None:
            write_value(ocd, symbols, state, const, *command)
        elif word == "params":
            print_params(state)
        elif word == "save":
            changes = config_changes(state)
            if not changes:
                print("能在线改的参数，板子上的和 gimbal_config.h 一样，不用写。")
            else:
                print_changes(changes)
                print("写进 gimbal_config.h？输入 y 回车：", end="", flush=True)
                answer = read_stdin_line()
                if answer is not None and answer.strip().lower() == "y":
                    save_config(changes)
                else:
                    print("没写。")
        elif args.once:
            print_full(state, const)
        else:
            commands = queue.Queue()
            prompt = Prompt()
            start_command_reader(commands, prompt)
            print("一直读，Ctrl+C 退出。可以直接在这里输入命令再回车，比如 set mode 1、add yaw 5、once、params、save"
                  "（输入的字会和刷新的行混在一起，打完回车就行）", flush=True)
            line = 0
            pending = None                      # save 列出来、等输入 y 的那几个
            while True:
                if not prompt.active():         # 等 save 的回答时不刷新，列出来的改动不会被冲掉
                    print_line(read_state(ocd, symbols), header=(line % 20 == 0))
                    line += 1
                while not commands.empty():
                    command = commands.get()
                    if command == "once":
                        print_full(read_state(ocd, symbols), const)
                    elif command == "params":
                        print_params(read_state(ocd, symbols))
                    elif command == "save":
                        pending = config_changes(read_state(ocd, symbols))
                        if pending:
                            print_changes(pending)
                            print("写进 gimbal_config.h？输入 y 回车（别的都算不写；等回答时不刷新）：", flush=True)
                            prompt.ask("save")
                        else:
                            print("能在线改的参数，板子上的和 gimbal_config.h 一样，不用写。")
                    elif command[0] == "answer":
                        try:
                            if command[2] and pending:
                                save_config(pending)
                            else:
                                print("没写。")
                        except (RuntimeError, OSError) as e:
                            print(f"没写成：{e}")
                        pending = None
                    else:
                        write_value(ocd, symbols, read_state(ocd, symbols), const, *command, full=False)
                    sys.stdout.flush()                  # 输出接到管道时也马上出来
                    line = 0                            # 下一行重新打表头
                time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ConnectionError, OSError) as e:
        log_hint = f"\nOpenOCD 日志：{proc.log_path}" if proc is not None else ""
        sys.exit(f"读写失败：{e}{log_hint}")
    finally:
        if proc is not None:
            # 自己起的 OpenOCD：shutdown 只退出 OpenOCD，板子上的程序照常跑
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
