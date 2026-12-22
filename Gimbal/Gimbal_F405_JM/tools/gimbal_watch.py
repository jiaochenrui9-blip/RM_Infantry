#!/usr/bin/env python3
"""Gimbal_F405_JM 的读数脚本：经 OpenOCD（DAPLink）不停核读 IMU、两个 JM 云台电机和云台的状态。只读，不写板子。

用法（程序已经烧进板子在跑）。在哪个目录下运行都行，路径写全：
    python C:/Project/RM_Infantry/Gimbal/Gimbal_F405_JM/tools/gimbal_watch.py          一直读，每 0.2 s 打一行，Ctrl+C 退出
    python C:/Project/RM_Infantry/Gimbal/Gimbal_F405_JM/tools/gimbal_watch.py --once   读一次，打全部字段，不对时给出该查什么

- 一直读的时候，在同一个窗口里输入 once 回车，打一次全部字段（输入的字会和刷新的行混在一起，打完回车就行）。
  一行约 140 个字，窗口拉宽一点。
- 一直读那一行：T_C 温度（℃）、heat 加热占空比（TIM3 CCR3）、cal 标定计数、v ins 的 valid、imu_y / imu_p IMU 的
  yaw、pitch（°）；cm robot_cmd 给的模式、md 实际模式（0 无力 / 1 编码器 / 2 IMU）、lk 锁住（gimbal_fault）、
  on 两个电机都在线；每个轴（表头 # 后面是程序里的节点号）：编码器角（°，相对中值，按云台正方向）、斜坡后的目标、
  发给电机的电流（A，按云台正方向，-- 是关桥）、反馈几毫秒前、JM 的故障位和警告位（十六进制）；最后是 CAN1 的 TEC、LEC。
- 只读：这个固件的指令来自上位机（robot_cmd，USART1 收 ESP32 / Pi 转来的控制帧），没有编 gimbal_test，
  切模式、给目标用 RM-Link。Gimbal_test_RS05/tools/gimbal_watch.py 的 set / add 这里没有。
- 变量地址用 arm-none-eabi-nm 从 ELF 里查，ELF 要和板子里的程序是同一次编译的（默认 build/Debug/Gimbal_F405_JM.elf，
  CLion 编译下载的就是它）。开头先核对变量大小，再核对几个一定成立的数（方向 ±1、节点号 1~63 且不同、PID 限幅等），
  对不上就报错退出。开头打出 ELF 的修改时间和板子里程序的两个节点号，和 gimbal_config.h 不一样时提示重新烧。
- 先连 127.0.0.1:6666（OpenOCD 的 TCL 端口）；连不上就自己起一个，只连不复位、不停核，退出时 shutdown。
  自己起的那个读失败时（DAPLink 从 USB 上掉了又自己回来，原来的 OpenOCD 就再也读不回来），关掉重起，接着读。
- DAPLink 同时只能给一个 OpenOCD 用：CLion 调试开着时起不来；脚本开着时 CLion 烧不了，先 Ctrl+C。
- 每一轮的 read_memory 拼成一条 TCL 命令发，一来一回读完。
- 结构体布局写死在下面，对应 gimbal.c 的 GimbalAxis_t、jm.h 的 JM_Motor_t、PID.h 的 PID_t、ins.h 的 InsFeedback_t、
  gimbal.h 的 GimbalCmd_t、pc_link.h 的 PcLink_RobotCmd_t；改了要跟着改（变量大小变了，脚本会报错）。
- 提示里用的常数（标定样本数、到温超时、掉线时间、节点号、安装矩阵等）从工程源码里读。
"""

import argparse
import math
import os
import queue
import re
import shutil
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(HERE)
DEFAULT_ELF = os.path.join(PROJECT_DIR, "build", "Debug", "Gimbal_F405_JM.elf")
DEFAULT_OPENOCD = r"D:\DevEnv\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe"
DEFAULT_CFG = r"D:\OpenOCD_Config\DAPLink\stm32f4.cfg"
TCL_TERMINATOR = b"\x1a"

# 外设寄存器（F405 和 F407 地址一样）
CAN1_ESR = 0x40006418           # bxCAN 错误状态：bit2 BOFF、bit6~4 LEC、bit23~16 TEC、bit31~24 REC
TIM3_ARR = 0x4000042C           # IMU 加热 PWM 是 TIM3_CH3（PB0 → Q1），占空比 = CCR3 / (ARR + 1)
TIM3_CCR3 = 0x4000043C

# 结构体布局。arm-none-eabi-gcc 默认短枚举，GimbalMode_e 只占 1 字节。
# JM_Motor_t：id, enable, current_a, driving, sequence, status_tick, position_rad, velocity_rad_s, feedback_tick,
# fault, warning
MOTOR_FORMAT = "<BBxxfBBxxIffIHBx"
# PID_t：14 个 float，再加 initialized
PID_FORMAT = "<14fB3x"
PID_FIELDS = ("Kp", "Ki", "Kd", "target", "actual", "last_actual", "error0", "error1", "integral", "out",
              "outMax", "outMin", "integralMax", "integralMin", "initialized")
# GimbalAxis_t：motor, direction, zero_rad, min_deg, max_deg, inertia_kgm2, angle_pid, speed_pid,
# angle_deg, rate_dps, target_deg, ramp_dps
AXIS_FORMAT = "<32sbxxxffff60s60sffff"
# InsFeedback_t：valid, yaw_deg, pitch_deg, yaw_rate_dps, pitch_rate_dps
INS_FORMAT = "<Bxxxffff"
# GimbalCmd_t：mode, yaw_deg, pitch_deg
CMD_FORMAT = "<Bxxxff"
# PcLink_RobotCmd_t（packed）：mode, flags, vx, vy, wz, yaw, pitch, speed_level, shoot, reserved
PC_CMD_FORMAT = "<BBhhhhhBBH"
# BMI088 的 DMA 接收缓冲：ACC_RX[2..7]、GYRO_RX[1..6] 是 X、Y、Z 的 int16 小端（前面是 SPI 读出来的哑字节），
# 板子坐标系。按 BMI088.h 的默认量程换算（这个工程没改）：±6 g、±2000 °/s 对应 32768
G_PER_LSB = 1.5 * (2 << 1) / 32768.0
DPS_PER_LSB = 2000.0 / 32768.0

# 每一轮要读的变量和大小（nm -S 查到的大小对不上，说明结构体改过了）。按这个顺序读：先 tick，紧接着两个电机，
# 算“反馈几毫秒前”时中间隔得最少
SYMBOLS = {
    "uwTick": 4,
    "gimbal_yaw": struct.calcsize(AXIS_FORMAT),
    "gimbal_pitch": struct.calcsize(AXIS_FORMAT),
    "gimbal_cmd": struct.calcsize(CMD_FORMAT),
    "gimbal_mode": 1,
    "gimbal_fault": 1,
    "gimbal_online": 1,
    "ins_feedback": struct.calcsize(INS_FORMAT),
    "ins_bmi088_temp_pid": struct.calcsize(PID_FORMAT),
    "ins_calibrate_count": 4,
    "ins_last_tick": 4,
    "ins_init_status": 1,
    "ins_gyro_offset": 12,
    "BMI088_ACC_RX": 8,
    "BMI088_GYRO_RX": 7,
    "pc_link_robot_cmd": struct.calcsize(PC_CMD_FORMAT),
    "pc_link_robot_tick": 4,
    "pc_link_estop": 1,
}
REGISTERS = {"can1_esr": CAN1_ESR, "tim3_arr": TIM3_ARR, "tim3_ccr3": TIM3_CCR3}
RAW_IMU = ("BMI088_ACC_RX", "BMI088_GYRO_RX")

# 提示里用的常数：在哪个源文件里（相对工程目录）、宏叫什么
CONSTANTS = {
    "samples": ("App/ins/ins.c", "INS_CALIBRATE_SAMPLES"),
    "band": ("App/ins/ins.c", "INS_TEMP_BAND_C"),
    "heat_timeout": ("App/ins/ins_config.h", "INS_HEAT_TIMEOUT_MS"),
    "offline": ("App/gimbal/gimbal.c", "GIMBAL_OFFLINE_TIMEOUT_MS"),
    "yaw_id": ("App/gimbal/gimbal_config.h", "GIMBAL_YAW_CAN_ID"),
    "pitch_id": ("App/gimbal/gimbal_config.h", "GIMBAL_PITCH_CAN_ID"),
    "pc_timeout": ("../../Shared/Link/pc_link.h", "PC_LINK_TIMEOUT_MS"),
}

INERTIA_MAX = 0.1               # 核对用：转动惯量（kg·m²）超过这个就当读错了
MODE_NAMES = {0: "无力", 1: "编码器闭环", 2: "IMU 闭环"}
PC_MODE_NAMES = {0: "无力", 1: "跟随", 2: "小陀螺", 3: "独立", 4: "精准", 5: "自动（本板当无力）"}
PC_FLAG_BITS = {0: "使能", 1: "摩擦轮", 2: "开火", 3: "自瞄", 4: "急停"}
PC_FLAG_ENABLE = 0x01
POSITIVE = {"yaw": "俯视逆时针", "pitch": "抬头"}       # 两个轴的正方向（gimbal_config.h 开头）
BMI088_NAMES = {0: "正常", 1: "加速度计 ID 不对", 2: "陀螺仪 ID 不对", 4: "SPI 出错",
                5: "配置回读不对", 6: "还没初始化"}
# JM 状态帧 0x380 的故障位（固件 1.8，都是闩锁的）和警告位（驱动只存 bit0~4）
FAULT_BITS = {0: "过温", 1: "过流", 2: "过压", 3: "欠压", 4: "编码器", 5: "堵转 / 过载", 6: "驱动器",
              7: "指令超时", 8: "位置", 9: "相线", 10: "校准", 11: "电流采样"}
FAULT_LEASE = 1 << 7
WARN_HOT = 0x01
WARN_ABS_UNKNOWN = 0x10
WARN_BITS = {0: "板温 ≥ 80 ℃", 1: "母线电压", 2: "限流中", 3: "限力矩中", 4: "多圈位置未建立"}
LEC_NAMES = ["无错误", "填充错误", "格式错误", "没有应答", "隐性位错误", "显性位错误", "CRC 错误", "（软件设置）"]


def find_symbols(elf):
    nm = shutil.which("arm-none-eabi-nm")
    if nm is None:
        sys.exit("找不到 arm-none-eabi-nm（要在 PATH 里）")
    if not os.path.exists(elf):
        sys.exit(f"找不到 ELF：{elf}\n先在 CLion 里编译，或者用 --elf 指定")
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
        sys.exit(f"ELF 里没有这些变量：{', '.join(missing)}（是不是 Gimbal_F405_JM 的 ELF？是不是旧版本？）")
    wrong = [f"{name} {symbols[name][1]} 字节（脚本按 {size} 字节读）"
             for name, size in SYMBOLS.items() if symbols[name][1] != size]
    if wrong:
        sys.exit("这些变量的大小和脚本里的布局对不上，结构体改过了，脚本开头的 *_FORMAT 要跟着改：\n  "
                 + "\n  ".join(wrong))
    return symbols


def read_source(path):
    try:
        with open(os.path.normpath(os.path.join(PROJECT_DIR, path)), encoding="utf-8", errors="replace") as f:
            return f.read()
    except OSError:
        return None


def read_constants():
    """从工程源码里读提示要用的宏（去掉括号和 U / f 后缀），读不到的是 None，提示里就不写那个数。
    安装矩阵 install 是 3×3 的列表（编进固件后是常量，ELF 里没有符号，只能读源码）。"""
    values = {}
    for key, (path, name) in CONSTANTS.items():
        text = read_source(path) or ""
        match = re.search(rf"^[ \t]*#define[ \t]+{name}[ \t]+\(?([-+]?[0-9.]+)[uUfF]*\)?", text, re.M)
        values[key] = float(match.group(1)) if match else None
    text = read_source("App/ins/ins_config.h") or ""
    match = re.search(r"^[ \t]*#define[ \t]+INS_INSTALL_MATRIX[ \t]+(\{.*\})", text, re.M)
    numbers = re.findall(r"[-+]?[0-9]*\.?[0-9]+", match.group(1)) if match else []
    values["install"] = [[float(v) for v in numbers[i:i + 3]] for i in (0, 3, 6)] if len(numbers) == 9 else None
    return values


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
            raise RuntimeError(f"{tcl[:120]}：{reason}")
        return reply

    # OpenOCD 0.12.0 只有 target 下的 read_memory（stm32f4x.cpu read_memory ...），没有全局的
    def read_many(self, items):
        """items 是 [(地址, 位宽 8 / 32, 个数)]：拼成一条 TCL 命令依次读，各段结果之间用 | 隔开。返回每段的值列表。"""
        reply = self._checked("concat " + " | ".join(
            f"[[target current] read_memory 0x{address:08x} {width} {count}]" for address, width, count in items))
        groups = reply.split("|")
        if len(groups) != len(items):
            raise RuntimeError(f"一次读 {len(items)} 段，回了 {len(groups)} 段：{reply[:200]}")
        result = []
        for (address, _, count), text in zip(items, groups):
            values = [int(v, 0) for v in text.split()]
            if len(values) != count:
                raise RuntimeError(f"read_memory 0x{address:08x} 要 {count} 个值，回了 {len(values)} 个")
            result.append(values)
        return result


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
    log_path = os.path.join(tempfile.gettempdir(), "gimbal_f405_watch_openocd.log")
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


class Link:
    """连着的 OpenOCD。proc 是脚本自己起的那个，连的是别人起的（CLion 等）时为 None，退出时不动它。"""

    def __init__(self, args):
        self.args = args
        self.ocd, self.proc = connect(args)

    def close(self):
        if self.proc is not None:
            # 自己起的 OpenOCD：shutdown 只退出 OpenOCD，板子上的程序照常跑
            try:
                self.ocd.sock.settimeout(1.0)
                self.ocd.command("shutdown")
            except (ConnectionError, OSError):
                pass
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=3)
        self.ocd.sock.close()

    def restart(self):
        self.close()
        time.sleep(1.0)
        self.ocd, self.proc = connect(self.args)

    def log_hint(self):
        return f"\nOpenOCD 日志：{self.proc.log_path}" if self.proc is not None else ""


# ---------- 读 ----------

def make_plan(symbols):
    """每一轮读什么：[(名字, 地址, 位宽, 个数, 字节数)]。4 字节对齐的按字读（传输次数少），不对齐的按字节读。"""
    plan = []
    for name in SYMBOLS:
        address, size = symbols[name]
        if address % 4 == 0:
            plan.append((name, address, 32, (size + 3) // 4, size))
        else:
            plan.append((name, address, 8, size, size))
    for name, address in REGISTERS.items():
        plan.append((name, address, 32, 1, 4))
    return plan


def read_raw(ocd, plan):
    """按 plan 读一轮，返回 名字 → bytes。"""
    values = ocd.read_many([(address, width, count) for _, address, width, count, _ in plan])
    raw = {}
    for (name, _, width, count, size), v in zip(plan, values):
        data = struct.pack(f"<{count}I", *v) if width == 32 else bytes(v)
        raw[name] = data[:size]
    return raw


def u32(data):
    return struct.unpack("<I", data[:4])[0]


def unpack_pid(raw):
    return dict(zip(PID_FIELDS, struct.unpack(PID_FORMAT, raw)))


def unpack_axis(raw):
    """GimbalAxis_t（gimbal_yaw / gimbal_pitch）拆成字典，电机（JM_Motor_t）的字段也放在同一层。"""
    f = struct.unpack(AXIS_FORMAT, raw)
    m = struct.unpack(MOTOR_FORMAT, f[0])
    return {
        "id": m[0], "enable": m[1], "current_a": m[2], "driving": m[3], "sequence": m[4], "status_tick": m[5],
        "pos": m[6], "vel": m[7], "fb_tick": m[8], "fault": m[9], "warning": m[10],
        "direction": f[1], "zero_rad": f[2], "min_deg": f[3], "max_deg": f[4], "inertia": f[5],
        "angle_pid": unpack_pid(f[6]), "speed_pid": unpack_pid(f[7]),
        "angle": f[8], "rate": f[9], "target": f[10], "ramp": f[11],
    }


def read_state(ocd, plan):
    raw = read_raw(ocd, plan)
    ins = struct.unpack(INS_FORMAT, raw["ins_feedback"])
    cmd = struct.unpack(CMD_FORMAT, raw["gimbal_cmd"])
    pc = struct.unpack(PC_CMD_FORMAT, raw["pc_link_robot_cmd"])
    esr = u32(raw["can1_esr"])
    return {
        "tick": u32(raw["uwTick"]),
        "axes": {"yaw": unpack_axis(raw["gimbal_yaw"]), "pitch": unpack_axis(raw["gimbal_pitch"])},
        "cmd_mode": cmd[0], "cmd_yaw": cmd[1], "cmd_pitch": cmd[2],
        "mode": raw["gimbal_mode"][0], "lock": raw["gimbal_fault"][0], "online": raw["gimbal_online"][0],
        "valid": ins[0], "imu_yaw": ins[1], "imu_pitch": ins[2], "imu_yaw_rate": ins[3], "imu_pitch_rate": ins[4],
        "temp_pid": unpack_pid(raw["ins_bmi088_temp_pid"]),
        "cal": u32(raw["ins_calibrate_count"]), "ins_last": u32(raw["ins_last_tick"]),
        "ins_status": raw["ins_init_status"][0],
        "gyro_offset": struct.unpack("<3f", raw["ins_gyro_offset"]),
        "pc_mode": pc[0], "pc_flags": pc[1], "pc_yaw": pc[5] * 0.01, "pc_pitch": pc[6] * 0.01,
        "pc_tick": u32(raw["pc_link_robot_tick"]), "estop": raw["pc_link_estop"][0],
        "tec": (esr >> 16) & 0xFF, "rec": (esr >> 24) & 0xFF, "lec": (esr >> 4) & 0x7, "boff": (esr >> 2) & 1,
        "heat": u32(raw["tim3_ccr3"]) / (u32(raw["tim3_arr"]) + 1),
    }


def raw_imu(acc_rx, gyro_rx):
    acc = [struct.unpack_from("<h", acc_rx, 2 + 2 * i)[0] * G_PER_LSB for i in range(3)]
    gyro = [struct.unpack_from("<h", gyro_rx, 1 + 2 * i)[0] * DPS_PER_LSB for i in range(3)]
    return acc, gyro


def median_raw_imu(ocd, plan, times=9):
    """BMI088 的原始数据（板子系）读几次取中位数：DMA 每个样本都改写缓冲区，偶尔会读到写了一半的。"""
    sub = [p for p in plan if p[0] in RAW_IMU]
    accs, gyros = [], []
    for _ in range(times):
        raw = read_raw(ocd, sub)
        acc, gyro = raw_imu(raw["BMI088_ACC_RX"], raw["BMI088_GYRO_RX"])
        accs.append(acc)
        gyros.append(gyro)
    return ([statistics.median(row[i] for row in accs) for i in range(3)],
            [statistics.median(row[i] for row in gyros) for i in range(3)])


def layout_problems(s):
    """ELF 不是板子里那次编译的（或者板子里是别的工程）时地址是错的，这几条基本不可能同时成立。返回不成立的那几条。"""
    temp = s["temp_pid"]
    yaw, pitch = s["axes"]["yaw"], s["axes"]["pitch"]
    checks = [(yaw["id"] != pitch["id"], f"两个电机的节点号都是 {yaw['id']}")]
    for name, a in s["axes"].items():
        angle, speed = a["angle_pid"], a["speed_pid"]
        checks += [
            (a["direction"] in (-1, 1), f"gimbal_{name}.direction = {a['direction']}（应为 1 或 -1）"),
            (1 <= a["id"] <= 63, f"gimbal_{name}.motor.id = {a['id']}（应在 1~63）"),
            (a["enable"] in (0, 1), f"gimbal_{name}.motor.enable = {a['enable']}（应为 0 或 1）"),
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
        (s["mode"] <= 2 and s["cmd_mode"] <= 2 and s["lock"] <= 1 and s["online"] <= 1,
         f"gimbal_mode = {s['mode']}、gimbal_cmd.mode = {s['cmd_mode']}、gimbal_fault = {s['lock']}、"
         f"gimbal_online = {s['online']}"),
        (s["ins_status"] in BMI088_NAMES, f"ins_init_status = {s['ins_status']}"),
    ]
    return [text for ok, text in checks if not ok]


# ---------- 显示 ----------

def age(s, past_tick):
    """离 past_tick 几毫秒。时间戳比先读的 tick 还新时按 0 算（32 位有符号差）。"""
    diff = (s["tick"] - past_tick) & 0xFFFFFFFF
    return 0 if diff >= 0x80000000 else diff


def offline_ms(const):
    return 100 if const["offline"] is None else const["offline"]


def axis_online(s, a, const):
    """和 gimbal.c 里 JM_IsOnline 的判据一样：收到过反馈且没超时、没有故障、多圈位置已建立。"""
    return (a["fb_tick"] != 0 and a["fault"] == 0 and not a["warning"] & WARN_ABS_UNKNOWN
            and age(s, a["fb_tick"]) <= offline_ms(const))


def bit_names(value, names):
    return "、".join(names.get(bit, f"bit{bit}") for bit in range(16) if value & (1 << bit))


def vec(v, digits):
    return "(" + ", ".join(f"{x:+.{digits}f}" for x in v) + ")"


def rotate(matrix, v):
    return [sum(matrix[i][j] * v[j] for j in range(3)) for i in range(3)]


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def fb_cell(s, a):
    if a["fb_tick"] == 0:
        return "--"
    d = age(s, a["fb_tick"])
    return str(d) if d < 1000 else ">1s"


def header(s):
    def axis(name):
        label = f"{name}#{s['axes'][name]['id']}"
        return f"{label:>7} {'tgt':>7} {'I_A':>6} {'fb':>3} {'flt':>4} wn"
    return (f"{'tick':>8} | {'T_C':>5} {'heat':>4} {'cal':>4} v {'imu_y':>7} {'imu_p':>7} | cm md lk on | "
            f"{axis('yaw')} | {axis('pitch')} | TEC LEC")


def axis_cells(s, a):
    current = f"{a['direction'] * a['current_a']:+6.3f}" if a["enable"] else "--"
    return (f"{a['angle']:+7.2f} {a['target']:+7.2f} {current:>6} {fb_cell(s, a):>3} "
            f"{a['fault']:04X} {a['warning']:02X}")


def print_line(s, show_header, stalled):
    if show_header:
        print(header(s))
    temp = s["temp_pid"]
    print(f"{s['tick']:>8} | {temp['actual']:5.1f} {s['heat'] * 100:3.0f}% {s['cal']:>4} {s['valid']} "
          f"{s['imu_yaw']:+7.2f} {s['imu_pitch']:+7.2f} | "
          f"{s['cmd_mode']:>2} {s['mode']:>2} {s['lock']:>2} {s['online']:>2} | "
          f"{axis_cells(s, s['axes']['yaw'])} | {axis_cells(s, s['axes']['pitch'])} | {s['tec']:>3} {s['lec']:>3}"
          + ("  BUS-OFF" if s["boff"] else "") + ("  （uwTick 没涨：程序停住了）" if stalled else ""), flush=True)


def id_mismatch(s, const):
    """板子里程序的节点号和 gimbal_config.h 不一样时返回说明，一样（或读不到源码）返回 None。"""
    want = (const["yaw_id"], const["pitch_id"])
    have = (s["axes"]["yaw"]["id"], s["axes"]["pitch"]["id"])
    if None in want or want == have:
        return None
    return (f"板子里的程序是 yaw 节点 {have[0]}、pitch 节点 {have[1]}，gimbal_config.h 现在是 yaw {want[0]:.0f}、"
            f"pitch {want[1]:.0f}：板子里不是按现在的源码编的，重新编译、烧录（--elf 也要指那一次编出来的）。")


def pc_relax_reason(s, const):
    """robot_cmd 给云台无力的原因（robot_cmd.c 第 2 步的条件），按先后查。"""
    timeout = 100 if const["pc_timeout"] is None else const["pc_timeout"]
    if s["pc_tick"] == 0:
        return "一帧上位机控制帧都没收到过（上位机没开，或者 ESP32 / Pi 到 USART1 这一路没通）"
    if age(s, s["pc_tick"]) > timeout:
        return f"上位机控制帧 {age(s, s['pc_tick'])} ms 没来了（超过 {timeout:.0f} ms 算掉线）"
    if s["estop"]:
        return "急停锁存着，上位机发解除急停才清"
    if not s["pc_flags"] & PC_FLAG_ENABLE:
        return "上位机没使能"
    if not 1 <= s["pc_mode"] <= 4:
        return f"上位机的模式是 {s['pc_mode']}（{PC_MODE_NAMES.get(s['pc_mode'], '不认识')}），1~4 才动"
    if not s["valid"]:
        return "IMU 还没好（valid 0）"
    return None


def hints(s, const):
    """按读到的状态给出该查什么、该怎么做。"""
    out = []
    temp = s["temp_pid"]
    samples, band, heat_timeout = const["samples"], const["band"], const["heat_timeout"]

    text = id_mismatch(s, const)
    if text:
        out.append(text)

    if s["ins_status"] != 0:
        out.append(f"BMI088 初始化失败（{BMI088_NAMES.get(s['ins_status'], s['ins_status'])}），IMU 用不了；"
                   "这个固件只有 IMU 闭环，云台动不了。复位一次，还不行查 BMI088 的 SPI 和焊接。")
    elif not s["valid"]:
        if samples is not None and s["cal"] >= samples:
            out.append(f"ins 标定完了，但 valid 是 0：{age(s, s['ins_last'])} ms 没有新样本（陀螺仪 DRDY、SPI DMA 停了？）。")
        elif (s["cal"] == 0 and band is not None and abs(temp["actual"] - temp["target"]) > band
              and (heat_timeout is None or s["tick"] < heat_timeout)):
            wait = "" if heat_timeout is None else f"；上电 {heat_timeout / 1000:.0f} s 还没到温就不管温度直接标定"
            out.append(f"ins 在等温度：{temp['actual']:.2f} ℃，目标 {temp['target']:.1f} ℃，进到 ±{band:g} ℃ 以内才开始标定"
                       f"（加热要接 24 V{wait}）。板子别动。")
        else:
            total = "" if samples is None else f" / {samples:.0f}"
            out.append(f"ins 在标定：{s['cal']}{total}，板子别动（装在车上时整车别动）。")

    silent = [name for name, a in s["axes"].items()
              if a["fb_tick"] == 0 or age(s, a["fb_tick"]) > offline_ms(const)]
    if silent:
        who = "、".join(silent)
        # 没人应答时 bxCAN 一直重发，TEC 照样涨到 128 以上，所以先看 LEC
        if s["lec"] == 3:
            out.append(f"{who} 电机不回话，CAN1 发出去的帧没人应答：查电机有没有 24 V、CANH / CANL 有没有接反、线插紧没有。")
        elif s["boff"] or s["tec"] >= 128 or s["lec"] in (4, 5):
            out.append(f"{who} 电机不回话，CAN1 发不出去（TEC 大 / 位错误 / BUS-OFF）：查 F405 板有没有接 24 V（USB 不供电，"
                       "只接 DAPLink 时 CAN 收发器没有 5 V）、CAN1 收发器和 CAN 线。")
        else:
            ids = "、".join(f"{name} {s['axes'][name]['id']}" for name in silent)
            out.append(f"{who} 电机不回话，但总线上有别的节点应答：查这台电机有没有电、节点号是不是程序里的（{ids}）。"
                       "总线上有哪些节点可以烧 Device_Test/JM_test_F405，用它的 jm_watch.py scan 查。")
    for name, a in s["axes"].items():
        if a["fault"]:
            text = (f"{name} 电机报故障（{bit_names(a['fault'], FAULT_BITS)}），算掉线。故障是闩锁的，云台这边的驱动不发 "
                    "CLEAR_FAULT：给电机断电重上，或者烧 JM_test_F405 用 jm_watch.py clear 清。")
            if a["fault"] & FAULT_LEASE:
                text += "指令超时是 1.8 固件的 50 ms 指令租约：出力时板子停过（断点、复位、烧录）就会报。"
            out.append(text)
        elif a["warning"] & WARN_ABS_UNKNOWN and a["fb_tick"] != 0:
            out.append(f"{name} 电机多圈位置未建立（或者还没收到过它的状态帧 0x{0x380 + a['id']:03X}），算掉线：双编码器固件上电后"
                       "关桥、没有电流指令时自己补定圈（读游标连续 20 次一致）。一直不撤销，就是第二颗编码器读得不对，"
                       "看根目录 notes 的 JM 那节。")
        if a["warning"] & WARN_HOT:
            out.append(f"{name} 电机板温 ≥ 80 ℃。")

    if s["lock"]:
        out.append("云台锁在 RELAX（gimbal_fault 1）：闭环时有电机掉过线（两个都在线才算在线），或者 IMU 无效。"
                   "上位机给一次无力（取消使能、切无力，或者停发超过掉线时间）才解开。")
    if s["cmd_mode"] == 0:
        reason = pc_relax_reason(s, const)
        if reason:
            out.append(f"robot_cmd 给云台的是无力：{reason}。")
    zero = [name for name, a in s["axes"].items() if a["zero_rad"] == 0.0]
    if zero:
        out.append(f"{'、'.join(zero)} 的中值是 0（gimbal_config.h 的 GIMBAL_*_ZERO_RAD）：编码器角就是 JM 自己的零点"
                   "（yfoc-host 标零的位置）。没在正前方 / 炮管水平标过零的话，无力时扶到那里，读上面的 position_rad 填进去。")
    return out


def print_axis(s, name, a, const):
    print(f"{name} 轴：angle_deg {a['angle']:+.2f}  rate_dps {a['rate']:+.1f}  target_deg {a['target']:+.2f}  "
          f"ramp_dps {a['ramp']:+.1f}（{POSITIVE[name]}为正；方向 {a['direction']:+d}，中值 {a['zero_rad']:.4f} rad，"
          f"限位 {a['min_deg']:g} ~ {a['max_deg']:g}，加速度前馈的 J {a['inertia']:g} kg·m²）")
    for loop, pid, unit in (("角度环", a["angle_pid"], "°/s"), ("速度环（target 含前馈）", a["speed_pid"], "A")):
        print(f"  {loop} Kp {pid['Kp']:g} Ki {pid['Ki']:g} Kd {pid['Kd']:g}：target {pid['target']:+.3f}  "
              f"actual {pid['actual']:+.3f}  out {pid['out']:+.4f} {unit}（限幅 ±{pid['outMax']:g}）")
    if a["enable"]:
        print(f"  发给电机：{a['direction'] * a['current_a']:+.3f} A（{POSITIVE[name]}为正；"
              f"按电机自己的方向是 {a['current_a']:+.3f} A）")
    else:
        print("  发给电机：关桥（enable 0，不出力）")
    feedback = f"{age(s, a['fb_tick'])} ms 前" if a["fb_tick"] else "还没收到过"
    status = f"{age(s, a['status_tick'])} ms 前" if a["status_tick"] else "还没问过"
    print(f"{name} 电机（JM 节点 {a['id']}）：{'在线' if axis_online(s, a, const) else '不在线'}；"
          f"反馈 0x{0x300 + a['id']:03X} {feedback}；故障 0x{a['fault']:04X} {bit_names(a['fault'], FAULT_BITS) or '无'}；"
          f"警告 0x{a['warning']:02X} {bit_names(a['warning'], WARN_BITS) or '无'}；上次问状态 {status}；driving {a['driving']}")
    print(f"  position_rad {a['pos']:+.4f}（{math.degrees(a['pos']):+.2f}°，折到 ±180° 是 {wrap180(math.degrees(a['pos'])):+.2f}°）"
          f"   velocity_rad_s {a['vel']:+.1f}")


def print_full(ocd, plan, s, const):
    temp = s["temp_pid"]
    total = "" if const["samples"] is None else f" / {const['samples']:.0f}"
    last = f"{age(s, s['ins_last'])} ms 前" if s["ins_last"] else "还没有"
    print(f"HAL tick {s['tick']} ms；CAN1 TEC {s['tec']}、REC {s['rec']}、最近一次错误：{LEC_NAMES[s['lec']]}"
          + ("，BUS-OFF" if s["boff"] else ""))
    print(f"IMU：BMI088 初始化 {s['ins_status']}（{BMI088_NAMES.get(s['ins_status'], '?')}）；"
          f"温度 {temp['actual']:.2f} ℃（目标 {temp['target']:.1f}）；加热占空比 {s['heat'] * 100:.0f}%"
          f"（TIM3 CCR3，PID 算的是 {temp['out'] * 100:.0f}%）；标定 {s['cal']}{total}，valid {s['valid']}；最后一个样本 {last}")
    acc, gyro = median_raw_imu(ocd, plan)
    print(f"  加速度（板子系，BMI088 原始，读 9 次取中位数）{vec(acc, 3)} g，模 {math.sqrt(sum(v * v for v in acc)):.3f} g")
    if const["install"] is not None:
        print(f"  乘 ins_config.h 现在的 INS_INSTALL_MATRIX，到云台头系是 {vec(rotate(const['install'], acc), 3)} g"
              "（炮管水平静止时应是 (0, 0, +1)，抬炮口 x 变正）")
    print(f"  角速度（板子系，没减零偏）{vec(gyro, 2)} °/s；零偏（标定完才有）{vec(s['gyro_offset'], 3)} °/s")
    print(f"  姿态（云台头系）：yaw {s['imu_yaw']:+.2f}°  pitch {s['imu_pitch']:+.2f}°  "
          f"yaw 角速度 {s['imu_yaw_rate']:+.2f} °/s  pitch 角速度 {s['imu_pitch_rate']:+.2f} °/s")
    if s["pc_tick"] == 0:
        link = "一帧都没收到过"
    else:
        link = (f"最后一帧 {age(s, s['pc_tick'])} ms 前，模式 {s['pc_mode']}（{PC_MODE_NAMES.get(s['pc_mode'], '不认识')}），"
                f"flags 0x{s['pc_flags']:02X}（{bit_names(s['pc_flags'], PC_FLAG_BITS) or '无'}），"
                f"目标 yaw {s['pc_yaw']:+.2f}°  pitch {s['pc_pitch']:+.2f}°")
    print(f"上位机控制帧：{link}；急停锁存 {s['estop']}")
    print(f"云台：robot_cmd 给的模式 {s['cmd_mode']}（{MODE_NAMES.get(s['cmd_mode'], '?')}），"
          f"目标 yaw {s['cmd_yaw']:+.2f}°  pitch {s['cmd_pitch']:+.2f}°；实际模式 {s['mode']}（{MODE_NAMES.get(s['mode'], '?')}），"
          + ("锁住了（gimbal_fault 1）" if s["lock"] else "没锁") + f"；两个电机都在线 {s['online']}")
    for name, a in s["axes"].items():
        print_axis(s, name, a, const)
    for text in hints(s, const):
        print(f"提示：{text}")


def print_banner(elf, s):
    stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(os.path.getmtime(elf)))
    print(f"ELF：{elf}（{stamp} 编译的）；板子里的程序：yaw 节点 {s['axes']['yaw']['id']}、"
          f"pitch 节点 {s['axes']['pitch']['id']}")


# ---------- 一直读 ----------

def start_stdin_reader(commands):
    """另开一个线程读键盘，只认 once，放进队列由主循环在两次读数之间处理。这个线程不碰 OpenOCD。"""
    def run():
        while True:
            line = sys.stdin.readline()
            if not line:
                return
            word = line.strip()
            if word == "once":
                commands.put(word)
            elif word:
                print("  （只认 once：打一次全部字段。这个脚本只读，切模式、给目标用 RM-Link）", flush=True)

    threading.Thread(target=run, daemon=True).start()


def watch(link, plan, const, period):
    commands = queue.Queue()
    start_stdin_reader(commands)
    print("一直读，Ctrl+C 退出；输入 once 回车，打一次全部字段。", flush=True)
    line, last_tick, failures = 0, None, 0
    while True:
        try:
            s = read_state(link.ocd, plan)
            print_line(s, line % 20 == 0, s["tick"] == last_tick)
            line, last_tick = line + 1, s["tick"]
            while not commands.empty():
                commands.get()
                print_full(link.ocd, plan, s, const)
                line = 0                                # 下一行重新打表头
        except (RuntimeError, ConnectionError, OSError) as e:
            failures += 1
            if link.proc is None or failures > 3:
                raise
            print(f"读失败：{e}\n关掉自己起的 OpenOCD，重起再接着读（连着第 {failures} 次）……", flush=True)
            link.restart()
            line, last_tick = 0, None
            continue
        failures = 0
        time.sleep(period)


def main():
    parser = argparse.ArgumentParser(description="Gimbal_F405_JM：经 OpenOCD 不停核读 IMU、两个 JM 云台电机和云台的状态（只读）")
    parser.add_argument("--elf", default=DEFAULT_ELF, help="烧进板子的那个 ELF（默认 build/Debug/Gimbal_F405_JM.elf）")
    parser.add_argument("--openocd", default=DEFAULT_OPENOCD, help="没有在跑的 OpenOCD 时用来起一个")
    parser.add_argument("--cfg", default=DEFAULT_CFG, help="OpenOCD 的板子配置")
    parser.add_argument("--port", type=int, default=6666, help="OpenOCD 的 TCL 端口")
    parser.add_argument("--period", type=float, default=0.2, help="一直读时每行间隔，秒")
    parser.add_argument("--once", action="store_true", help="读一次，打全部字段")
    # 固定 UTF-8：输出走管道（Git Bash 等）时 Python 默认用 GBK，中文会乱码。报错（sys.exit）走 stderr
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    args = parser.parse_args()

    symbols = find_symbols(args.elf)
    plan = make_plan(symbols)
    const = read_constants()
    link = Link(args)
    try:
        s = read_state(link.ocd, plan)
        problems = layout_problems(s)
        if problems:
            time.sleep(0.05)
            running = read_state(link.ocd, plan)["tick"] != s["tick"]
            sys.exit("读到的数和 ELF 对不上：\n  " + "\n  ".join(problems) + "\n"
                     + ("程序在跑，但板子里的不是这个 ELF（不是同一次编译的，或者烧的是别的工程，比如 JM_test_F405）："
                        "重新烧一遍，或者用 --elf 指定烧进去的那个。" if running else
                        "uwTick 不涨，程序没在跑：可能卡在 Error_Handler（Robot_Init 里出错，比如两个电机节点号一样、"
                        "CAN 启动超时）或者 HardFault，也可能被调试器停住了。"))
        print_banner(args.elf, s)
        if args.once:
            print_full(link.ocd, plan, s, const)        # 节点号和源码对不上时，末尾的提示里有
        else:
            text = id_mismatch(s, const)
            if text:
                print(f"注意：{text}")
            watch(link, plan, const, args.period)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ConnectionError, OSError) as e:
        sys.exit(f"读失败：{e}{link.log_hint()}")
    finally:
        link.close()


if __name__ == "__main__":
    main()
