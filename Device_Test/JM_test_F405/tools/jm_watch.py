#!/usr/bin/env python3
"""JM_test_F405 的读数脚本：通过 OpenOCD（DAPLink）不停核读写 App/robot.c 里的测试变量。

用法（程序已经烧进板子在跑）。在哪个目录下运行都行，路径写全：
    python C:/Project/RM_Infantry/Device_Test/JM_test_F405/tools/jm_watch.py
下面简写成 jm_watch.py：
    jm_watch.py                  一直读，每 0.2 s 打一行，收到新帧（ACK 等）另起一行打出来；Ctrl+C 退出
    jm_watch.py --once           读一次，打全部字段（状态帧逐项解开、最近收到的帧；不对时给出该查什么）
    jm_watch.py set enable 1     写 jm_test_enable：0 关桥（没力），1 出力
    jm_watch.py set current 0.2  写 jm_test_current_a（A；程序里限到 ±1 A，输出轴超过 6 rad/s 给 0）
    jm_watch.py set id 2         换成测节点 2（1~63）：程序先关原来那个、再从头注册新的，jm_test_enable 清 0；不用重新烧
    jm_watch.py stop             广播 DISABLE（0x200，不回 ACK）：总线上所有节点关桥，同时 jm_test_enable 清 0
    jm_watch.py info             GET_DEVICE_INFO：板号、固件版本、能力位（第二编码器、NTC 等）
    jm_watch.py config           GET_CURRENT_CONFIG 第 0~2 页：电流 / 电压上限、电流环、Kt、减速比
    jm_watch.py iq               GET_CURRENT_STATE 连问 5 次：实测 Id、Iq，Iq 目标，Vq
    jm_watch.py clear            CLEAR_FAULT：清闩锁的故障（条件没恢复清不掉，回 FAULT_ACTIVE）
    jm_watch.py scan             给节点 1~63 各发一次 GET_STATUS，列出回话的
    jm_watch.py log              一直打印新收到的帧（驱动用掉的除外），Ctrl+C 退出
    jm_watch.py send 0x201 22 05 02 00 00 00 00 00   发一帧标准帧（ID，0~8 个十六进制字节），再打印 0.2 s 内收到的帧
                                 （这一帧是问节点 1 的 GET_CURRENT_CONFIG 第 2 页，Sequence 5）

- 边看边改：一直读的时候，直接在同一个窗口里输入命令再回车，比如 set enable 1、set current 0.2、stop、iq
  （和上面一样，只是不写前面的 python 和路径；log 除外），还有 once（打全部字段）。输入的字会和刷新的行混在一起，
  打完回车就行。也可以另开一个终端运行完整的命令，它会连上一直读的那个起的 OpenOCD（127.0.0.1:6666）。
- 在 PowerShell 提示符下直接敲 set enable 1 不行：PowerShell 把 set 当成它自己的 Set-Variable，不报错、也不碰板子。
- 1.6 原生固件没有指令超时（1.8 有 50 ms 租约）：F405 板停住（断点、暂停、烧录、复位）时 1.6 电机一直保持最后一条电流，程序里的限速也管不到。
  一直读的时候按 Ctrl+C 退出，jm_test_enable 是 1 就先清 0；直接关窗口、或者用别的命令退出不会。停 F405 板之前先 set enable 0。
- 管理帧（info、config、iq、clear、scan）的 Sequence 每发一帧加 1：电机对 Command + Sequence 都和上一条一样的管理帧
  只重发缓存的应答、不执行。开头的值是随机的。
- 变量地址用 arm-none-eabi-nm 从 ELF 里查，ELF 要和板子里的程序是同一次编译的。开头先核对变量的大小，
  再核对几个一定成立的数（节点号 1~63、enable 只有 0 / 1 等），对不上就报错退出，什么都不写。
- 先连 127.0.0.1:6666（OpenOCD 的 TCL 端口）；连不上就自己起一个 OpenOCD，退出时用 shutdown 关掉。
  脚本起的 OpenOCD 只连不复位、不停核。连接这部分和 RS05_test/tools/rs05_watch.py 一样，改了一边另一边也看一下。
- DAPLink 同时只能给一个 OpenOCD 用：CLion 的调试会话开着时这里起不来，先停掉调试。脚本开着时 CLion 也烧不了，先 Ctrl+C。
- 结构体的布局写死在下面（jm.h 的 JM_Motor_t、robot.c 的 TestFrame_t），改了要跟着改（变量大小变了，脚本会报错）。
"""

import argparse
import math
import os
import queue
import random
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
DEFAULT_ELF = os.path.join(PROJECT_DIR, "build", "Debug", "JM_test_F405.elf")
DEFAULT_OPENOCD = r"D:\DevEnv\DevEnv\DevEnv\openocd-v0.12.0-i686-w64-mingw32\bin\openocd.exe"
DEFAULT_CFG = r"D:\OpenOCD_Config\DAPLink\stm32f4.cfg"
TCL_TERMINATOR = b"\x1a"

NODE_ID_MAX = 63                # 原生固件的节点号 1~63
CURRENT_LIMIT_A = 1.0           # robot.c 的 JM_TEST_CURRENT_LIMIT_A
ONLINE_TIMEOUT_MS = 100         # 按 JM_IsOnline(…, 100) 算在不在线
CAN1_ESR = 0x40006418           # bxCAN 错误状态寄存器：bit2 BOFF、bit6~4 LEC、bit23~16 TEC、bit31~24 REC

# 功能基址（ID = 基址 + 节点号，节点号是低 6 位）
ID_MGMT, ID_ACK, ID_FEEDBACK, ID_STATUS = 0x200, 0x280, 0x300, 0x380
ID_CURRENT_STATE, ID_CURRENT_CONFIG = 0x400, 0x440
NODE_MASK = 0x3F
REALTIME_BASES = {0x100: "运控指令", 0x140: "速度指令", 0x1C0: "位置指令", 0x4C0: "Iq 指令"}
OTHER_BASES = {0x180: "增益帧", 0x3C0: "旧版编码器校准上报", 0x480: "校准扩展应答",
               0x500: "组同步应答", 0x540: "组同步每轴反馈"}

# 管理帧：Byte0 Command、Byte1 Sequence
CMD_DISABLE, CMD_CLEAR_FAULT, CMD_GET_DEVICE_INFO, CMD_GET_STATUS = 0x02, 0x04, 0x09, 0x10
CMD_GET_CURRENT_CONFIG, CMD_GET_CURRENT_STATE = 0x22, 0x23
CMD_NAMES = {0x02: "DISABLE", 0x03: "SET_ZERO", 0x04: "CLEAR_FAULT", 0x06: "SET_MODE", 0x07: "SET_NODE_ID",
             0x08: "SAVE_USER_PARAMS", 0x09: "GET_DEVICE_INFO", 0x0A: "SET_INNER_LOOP", 0x10: "GET_STATUS",
             0x11: "GET_FEEDBACK", 0x20: "SET_GAINS", 0x21: "GET_GAINS", 0x22: "GET_CURRENT_CONFIG",
             0x23: "GET_CURRENT_STATE"}
RESULT_NAMES = {0: "OK", 1: "INVALID_COMMAND", 2: "INVALID_STATE", 3: "OUT_OF_RANGE", 4: "FAULT_ACTIVE",
                5: "BUSY", 6: "INTERNAL_ERROR"}

# 状态帧 0x380：Byte0 状态（本固件只用 2~4）、Byte1~2 故障、Byte3~4 母线 0.01 V、Byte5~6 板温 0.1 ℃、
# Byte7 bit0~4 警告、bit5~6 外环、bit7 内环（1 电流）
STATE_NAMES = {0: "DISABLED", 1: "READY", 2: "RUNNING", 3: "FAULT", 4: "CALIBRATING"}
STATE_SHORT = {2: "RUN", 3: "FLT", 4: "CAL"}
FAULT_BITS = {0: "过温", 1: "过流", 2: "过压", 3: "欠压", 4: "编码器", 5: "堵转 / 过载", 6: "驱动器",
              7: "指令超时（1.8 租约到期，clear 清）", 8: "位置",
              9: "相线", 10: "校准", 11: "电流采样"}
WARN_ABS_UNKNOWN = 0x10
WARN_BITS = {0: "板温 ≥ 80 ℃", 1: "母线电压", 2: "限流中", 3: "限力矩中", 4: "多圈位置未建立"}
CTRL_NAMES = ["运控", "速度", "位置", "?"]
CTRL_SHORT = ["MOT", "VEL", "POS", "?"]
# GET_DEVICE_INFO 的能力位（Byte5）
CAPS_BITS = ["第二编码器", "电流采样", "工厂固件", "电流协议（直接 Iq、内环）", "DISABLE / GET_FEEDBACK / 主动上报",
             "状态 bit4 = 多圈位置未建立", "NTC 在位（板温有效）", "校准与辨识扩展"]
BOARD_NAMES = {1: "YH_JM"}
LEC_NAMES = ["无错误", "填充错误", "格式错误", "没有应答", "隐性位错误", "显性位错误", "CRC 错误", "（软件设置）"]

# JM_Motor_t（jm.h）：id, enable, current_a, driving, sequence, status_tick, position_rad, velocity_rad_s,
# feedback_tick, fault, warning
MOTOR_FORMAT = "<BBxxfBBxxIffIHBx"
# TestFrame_t（robot.c）：id, dlc, data[8]，共 12 字节
FRAME_FORMAT = "<HB8sx"
RX_LOG_SIZE = 16

SYMBOLS = {
    "jm_motor": struct.calcsize(MOTOR_FORMAT),
    "jm_test_enable": 1,
    "jm_test_current_a": 4,
    "jm_test_new_id": 1,
    "jm_test_status": 8,
    "jm_test_status_tick": 4,
    "jm_test_rx_log": RX_LOG_SIZE * struct.calcsize(FRAME_FORMAT),
    "jm_test_rx_count": 4,
    "jm_test_tx_frame": struct.calcsize(FRAME_FORMAT),
    "jm_test_tx_pending": 1,
    "uwTick": 4,
}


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
        sys.exit(f"ELF 里没有这些变量：{', '.join(missing)}（是不是 JM_test_F405 的 ELF？是不是旧版本？）")
    wrong = [f"{name} {symbols[name][1]} 字节（脚本按 {size} 字节读）"
             for name, size in SYMBOLS.items() if symbols[name][1] != size]
    if wrong:
        sys.exit("这些变量的大小和脚本里的布局对不上，结构体改过了，脚本开头的 *_FORMAT 要跟着改：\n  "
                 + "\n  ".join(wrong))
    return symbols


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

    def write(self, address, width, values):
        self._checked(f"[target current] write_memory 0x{address:08x} {width} {{{' '.join(hex(v) for v in values)}}}")

    # 按地址对齐挑位宽：TestFrame_t 只按 2 字节对齐，jm_test_status 按 1 字节
    @staticmethod
    def _width(address, size):
        for nbytes in (4, 2, 1):
            if address % nbytes == 0 and size % nbytes == 0:
                return nbytes
        return 1

    def read_bytes(self, address, size):
        nbytes = self._width(address, size)
        values = self.read(address, nbytes * 8, size // nbytes)
        return b"".join(v.to_bytes(nbytes, "little") for v in values)

    def write_bytes(self, address, data):
        nbytes = self._width(address, len(data))
        values = [int.from_bytes(data[i:i + nbytes], "little") for i in range(0, len(data), nbytes)]
        self.write(address, nbytes * 8, values)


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
    log_path = os.path.join(tempfile.gettempdir(), "jm_watch_openocd.log")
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


# ---------- 读变量 ----------

def as_float(raw):
    return struct.unpack("<f", struct.pack("<I", raw))[0]


def read_state(ocd, symbols):
    # 先读电机、状态帧，后读 tick：时间戳不会比 tick 新
    motor = struct.unpack(MOTOR_FORMAT, ocd.read_bytes(*symbols["jm_motor"]))
    status = ocd.read_bytes(*symbols["jm_test_status"])
    status_tick = ocd.read(symbols["jm_test_status_tick"][0], 32, 1)[0]
    tick = ocd.read(symbols["uwTick"][0], 32, 1)[0]
    enable = ocd.read(symbols["jm_test_enable"][0], 8, 1)[0]
    current_raw = ocd.read(symbols["jm_test_current_a"][0], 32, 1)[0]
    new_id = ocd.read(symbols["jm_test_new_id"][0], 8, 1)[0]
    rx_count = ocd.read(symbols["jm_test_rx_count"][0], 32, 1)[0]
    esr = ocd.read(CAN1_ESR, 32, 1)[0]
    return {
        "id": motor[0], "drv_enable": motor[1], "out_a": motor[2], "driving": motor[3], "sequence": motor[4],
        "pos": motor[6], "vel": motor[7], "fb_tick": motor[8], "fault": motor[9], "warning": motor[10],
        "status": status, "status_tick": status_tick, "tick": tick, "enable": enable,
        "cmd_a": as_float(current_raw), "new_id": new_id, "rx_count": rx_count,
        "tec": (esr >> 16) & 0xFF, "rec": (esr >> 24) & 0xFF, "lec": (esr >> 4) & 0x7, "boff": (esr >> 2) & 1,
    }


def layout_problems(s):
    """ELF 不是板子里那次编译的时候地址是错的，这几条基本不可能同时成立。返回不成立的那几条。"""
    checks = [
        (1 <= s["id"] <= NODE_ID_MAX, f"jm_motor.id = {s['id']}（应在 1~{NODE_ID_MAX}）"),
        (s["drv_enable"] in (0, 1), f"jm_motor.enable = {s['drv_enable']}（应为 0 或 1）"),
        (s["driving"] in (0, 1), f"jm_motor.driving = {s['driving']}（应为 0 或 1）"),
        (s["warning"] <= 0x1F, f"jm_motor.warning = 0x{s['warning']:02X}（只用低 5 位）"),
        (s["fb_tick"] <= s["tick"], f"jm_motor.feedback_tick = {s['fb_tick']}，比 uwTick {s['tick']} 还新"),
        (s["status_tick"] <= s["tick"], f"jm_test_status_tick = {s['status_tick']}，比 uwTick {s['tick']} 还新"),
    ]
    return [text for ok, text in checks if not ok]


def decode_status(data):
    """0x380 的 8 个字节 → (状态, 故障, 母线 V, 板温 ℃, 警告, 外环, 内环)"""
    return (data[0], data[1] | (data[2] << 8), (data[3] | (data[4] << 8)) * 0.01,
            struct.unpack("<h", bytes(data[5:7]))[0] * 0.1, data[7] & 0x1F, (data[7] >> 5) & 0x3, data[7] >> 7)


def bit_names(value, names):
    return "、".join(name for bit, name in sorted(names.items()) if value & (1 << bit))


def age(s, past_tick):
    return None if past_tick == 0 else max(0, s["tick"] - past_tick)


def age_cell(s, past_tick):
    a = age(s, past_tick)
    return "--" if a is None else (str(a) if a < 1000 else ">1s")


def age_text(s, past_tick):
    a = age(s, past_tick)
    return "还没收到过" if a is None else f"{a} ms 前"


def is_online(s):
    """和 JM_IsOnline 一样，用驱动里的数：收到过反馈、没超时、没有故障、多圈位置已建立。"""
    a = age(s, s["fb_tick"])
    return (a is not None and a <= ONLINE_TIMEOUT_MS and s["fault"] == 0
            and not s["warning"] & WARN_ABS_UNKNOWN)


# ---------- 收帧记录、发一帧 ----------

def rx_count(ocd, symbols):
    return ocd.read(symbols["jm_test_rx_count"][0], 32, 1)[0]


def read_log(ocd, symbols, since, count=None):
    """返回 (现在的总数, since 以后记下的帧)。记录只留最近 16 帧，太多时前面的会丢。"""
    if count is None:
        count = rx_count(ocd, symbols)
    if count <= since:
        return count, []
    addr, size = symbols["jm_test_rx_log"]
    entries = list(struct.iter_unpack(FRAME_FORMAT, ocd.read_bytes(addr, size)))
    first = max(since, count - len(entries))
    return count, [entries[n % len(entries)] for n in range(first, count)]


def send_frame(ocd, symbols, frame_id, data):
    """填 jm_test_tx_frame、置 pending，等程序发进邮箱（pending 变 0）。"""
    tx_addr = symbols["jm_test_tx_frame"][0]
    pending_addr = symbols["jm_test_tx_pending"][0]

    def wait_not_pending():
        deadline = time.time() + 0.5
        while True:
            pending = ocd.read(pending_addr, 8, 1)[0]
            if pending != 1:
                return pending
            if time.time() > deadline:
                raise RuntimeError("0.5 s 还没发出去：CAN1 是不是发不出去？先 --once 看 TEC / LEC")
            time.sleep(0.002)

    wait_not_pending()
    ocd.write_bytes(tx_addr, struct.pack(FRAME_FORMAT, frame_id, len(data), bytes(data).ljust(8, b"\0")))
    ocd.write(pending_addr, 8, [1])
    if wait_not_pending() == 2:
        raise RuntimeError("程序说这一帧不合法（ID 超过 0x7FF，或者超过 8 个字节）")


_sequence = random.randrange(256)


def send_mgmt(ocd, symbols, node, command, arg=0):
    """发一帧管理帧，返回用的 Sequence。每次换一个 Sequence，免得电机只重发缓存的应答"""
    global _sequence
    seq = _sequence
    _sequence = (_sequence + 1) & 0xFF
    send_frame(ocd, symbols, ID_MGMT + node, [command, seq, arg, 0, 0, 0, 0, 0])
    return seq


def wait_frame(ocd, symbols, since, match, timeout=0.2):
    """从第 since 帧往后等 match(帧) 为真的一帧，返回那一帧；timeout 秒内没等到返回 None。"""
    deadline = time.time() + timeout
    while True:
        since, new = read_log(ocd, symbols, since)
        for frame in new:
            if match(frame):
                return frame
        if time.time() > deadline:
            return None
        time.sleep(0.005)


def is_ack(frame, node, command, seq):
    raw_id, dlc, data = frame
    return raw_id == ID_ACK + node and dlc == 8 and data[0] == command and data[1] == seq


# ---------- 解帧 ----------

def status_text(data):
    state, fault, vbus, temp, warning, ctrl, inner = decode_status(data)
    faults = bit_names(fault, FAULT_BITS)
    warns = bit_names(warning, WARN_BITS)
    return (f"{STATE_NAMES.get(state, state)}，故障 0x{fault:04X}{'（' + faults + '）' if faults else ''}，"
            f"母线 {vbus:.2f} V，板温 {temp:.1f} ℃，警告 0x{warning:02X}{'（' + warns + '）' if warns else ''}，"
            f"{CTRL_NAMES[ctrl]}外环 + {'电流' if inner else '电压'}内环")


def ack_text(node, data):
    command, seq, result, state = data[0], data[1], data[2], data[3]
    name = CMD_NAMES.get(command, f"0x{command:02X}")
    if command == CMD_GET_DEVICE_INFO and result == 0:
        return (f"节点 {node} ACK：GET_DEVICE_INFO，Sequence {seq}，板号 {data[4]}，能力 0x{data[5]:02X}，"
                f"固件 {data[6]}.{data[7]}")
    fault = data[4] | (data[5] << 8)
    text = (f"节点 {node} ACK：{name}，Sequence {seq}，{RESULT_NAMES.get(result, result)}，"
            f"状态 {STATE_NAMES.get(state, state)}，故障 0x{fault:04X}")
    return text + (f"，参数 {data[6]}" if data[6] else "")


def current_state_text(data):
    id_ma, iq_ma, iq_ref_ma, vq = struct.unpack("<hhhh", bytes(data))
    return f"Id {id_ma:+6d} mA，Iq {iq_ma:+6d} mA，Iq 目标 {iq_ref_ma:+6d} mA，Vq {vq * 0.0001:+.4f} pu"


def frame_guess(frame):
    """猜一帧是什么，只用来给人看。"""
    raw_id, dlc, data = frame
    if raw_id == 0x080:
        return "组同步（多轴同步位置控制）"
    if raw_id == ID_MGMT:
        return "0x200：广播 DISABLE（也是大疆电调 1~4 的控制帧）"
    base, node = raw_id & ~NODE_MASK, raw_id & NODE_MASK
    if node == 0:
        return "标准帧"
    if dlc == 8:
        if base == ID_ACK:
            return ack_text(node, data)
        if base == ID_FEEDBACK:
            pos, vel, torque = struct.unpack("<ihh", bytes(data))
            return (f"节点 {node} 运动反馈：位置 {pos * 0.0001:+.4f} rad，速度 {vel * 0.1:+.1f} rad/s，"
                    f"指令力矩 {torque * 0.001:+.3f} N·m")
        if base == ID_STATUS:
            return f"节点 {node} 状态：{status_text(data)}"
        if base == ID_CURRENT_STATE:
            return f"节点 {node} 电流：{current_state_text(data)}"
        if base == ID_CURRENT_CONFIG:
            return f"节点 {node} GET_CURRENT_CONFIG 第 {data[0]} 页应答，Sequence {data[1]}"
    if base == ID_MGMT:
        text = f"发给节点 {node} 的管理帧：总线上还有别的主机（yfoc-host、PCAN 等）"
        if dlc >= 2:
            text = (f"发给节点 {node} 的管理帧（{CMD_NAMES.get(data[0], f'0x{data[0]:02X}')}，Sequence {data[1]}）："
                    "总线上还有别的主机（yfoc-host、PCAN 等）")
        if raw_id <= 0x20B:
            text += "；也可能是大疆电调 / GM6020 的反馈"
        return text
    if base in REALTIME_BASES:
        return f"发给节点 {node} 的{REALTIME_BASES[base]}：总线上还有别的主机"
    if base in OTHER_BASES:
        return f"节点 {node} 的{OTHER_BASES[base]}"
    return "标准帧"


def frame_text(frame):
    """把一帧写成一行：ID、数据，再加上猜的是什么。"""
    raw_id, dlc, data = frame
    hexdata = " ".join(f"{b:02X}" for b in data[:min(dlc, 8)])
    return f"0x{raw_id:03X} [{dlc}] {hexdata:<23}  {frame_guess(frame)}"


def print_frames_since(ocd, symbols, since, title):
    count, new = read_log(ocd, symbols, since)
    print(title)
    for frame in new:
        print(f"  {frame_text(frame)}")
    if count - since > len(new):
        print(f"  （更早的 {count - since - len(new)} 帧被冲掉了：记录只留 16 帧）")
    if not new:
        print("  （没有）")
    return count


# ---------- 显示 ----------

def wrap_deg_180(pos_rad):
    """将连续多圈弧度换算为角度并回绕到 [-180°, +180°)，与 Math_WrapDeg180 一致。"""
    return ((math.degrees(pos_rad) + 180.0) % 360.0) - 180.0


HEADER = (f"{'tick':>9} {'id':>2} {'fb':>4} {'sa':>4} {'st':>3} {'Vbus':>6} {'temp':>5} {'fault':>5} {'wn':>2} "
          f"{'mode':>5} | {'pos_deg':>8} {'vel':>5} | {'en':>2} {'cmd_A':>6} {'out_A':>6} {'dv':>2} | "
          f"{'rx':>4} {'TEC':>3} {'REC':>3} {'LEC':>3}")


def print_line(s, header, stalled):
    if header:
        print(HEADER)
    if s["status_tick"] == 0:
        st = vbus = temp = fault = wn = mode = "--"
    else:
        state, fault_bits, vbus_v, temp_c, warning, ctrl, inner = decode_status(s["status"])
        st = STATE_SHORT.get(state, str(state))
        vbus, temp = f"{vbus_v:.2f}", f"{temp_c:.1f}"
        fault, wn = f"{fault_bits:04X}", f"{warning:02X}"
        mode = f"{CTRL_SHORT[ctrl]}/{'I' if inner else 'V'}"
    out = f"{s['out_a']:+6.3f}" if s["drv_enable"] else "--"
    print(f"{s['tick']:>9} {s['id']:>2} {age_cell(s, s['fb_tick']):>4} {age_cell(s, s['status_tick']):>4} {st:>3} "
          f"{vbus:>6} {temp:>5} {fault:>5} {wn:>2} {mode:>5} | {wrap_deg_180(s['pos']):+8.2f} {s['vel']:+5.1f} | "
          f"{s['enable']:>2} {s['cmd_a']:+6.3f} {out:>6} {s['driving']:>2} | "
          f"{s['rx_count']:>4} {s['tec']:>3} {s['rec']:>3} {s['lec']:>3}"
          + ("  BUS-OFF" if s["boff"] else "") + ("  （uwTick 没涨：程序停住了）" if stalled else ""), flush=True)


def hints(s):
    """不对劲时该查什么。"""
    out = []
    node = s["id"]
    fb_age, status_age = age(s, s["fb_tick"]), age(s, s["status_tick"])
    fb_ok = fb_age is not None and fb_age <= ONLINE_TIMEOUT_MS
    status_ok = status_age is not None and status_age <= 3 * 100      # 驱动每 100 ms 问一次
    if not fb_ok and not status_ok:
        # 没人应答时自动重发，TEC 照样涨到 128（错误被动），所以先看 LEC
        if s["lec"] == 3:
            out.append("发出去的帧没人应答（总线上没有别的节点）。查电机有没有上电（24 V）、CANH / CANL 有没有接反、"
                       "线有没有插紧。")
        elif s["boff"] or s["tec"] >= 128 or s["lec"] in (4, 5):
            out.append("CAN1 发不出去（TEC 大 / 位错误 / BUS-OFF）。查 F405 板有没有 24 V 供电（只插 USB 不供电，只接 DAPLink 时"
                       "CAN 收发器没有 5 V）、CAN1_STB（PC1）及收发器/CAN 线。")
        else:
            out.append(f"帧发出去了、总线上有人应答，但节点 {node} 不回话：节点号可能不是 {node}，跑一次 scan。"
                       "scan 也没人回的话，电机烧的可能是兼容镜像（rs05、c620 等，不认原生协议）。")
        return out
    # 故障、警告按最近一帧状态帧（过期了也用）；还没收到过就不提（驱动里的 warning 初值置着 bit4）
    have_status = s["status_tick"] != 0
    state, fault, _, _, warning, ctrl, inner = decode_status(s["status"]) if have_status else (0, 0, 0, 0, 0, 0, 1)
    if fb_ok and not status_ok:
        out.append("有 0x300 反馈、状态帧超过 300 ms 没来：驱动每 100 ms 发一次 GET_STATUS，电机该回 0x380。"
                   "看 log 里有没有 ACK 报错。")
    if status_ok and not fb_ok:
        if not s["drv_enable"]:
            out.append("状态帧有、0x300 反馈没有：不出力时驱动发 GET_FEEDBACK，电机应该每次都回。看 log 里有没有 ACK 报错。")
        elif state == 3:
            out.append("电机在 FAULT，电流帧整帧丢掉、不回 0x300：clear 清故障；清不掉看下面的故障位。")
        elif ctrl != 0 or inner != 1:
            out.append(f"现在是{CTRL_NAMES[ctrl]}外环 + {'电流' if inner else '电压'}内环（被上位机改过？），直接 Iq 帧"
                       "整帧丢掉、不回 0x300。这两个只存在 RAM 里，电机断电重上就回到运控 + 电流。")
        else:
            out.append("状态 RUNNING、模式也对，电流帧还是没有 0x300：多半是没校准（清过校准故障后状态显示 RUNNING，"
                       "伺服其实没起来），用 yfoc-host 校准。")
    if fault & (1 << 3):
        out.append("欠压：母线低于 8 V 或者没测到，看 Vbus、24 V 电源。")
    if fault & (1 << 10):
        out.append("校准故障：没有有效的校准记录（或者校准失败），用 yfoc-host 校准。")
    if fault & ((1 << 1) | (1 << 4) | (1 << 11)):
        out.append("过流 / 编码器 / 电流采样故障是闩锁的：条件恢复后 clear 才清得掉（过流要三相电流都在 1 A 以内）。")
    if fault & 1:
        out.append("过温：板温 ≥ 100 ℃ 闩锁，降到 75 ℃ 以下才清得掉。")
    if warning & WARN_ABS_UNKNOWN:
        out.append("多圈位置未建立（双编码器固件上电没定出圈数）：关桥、没有电流指令时固件每 1 ms 读一次游标，"
                   "连续 20 次一致就补上。不出力还一直不撤销，就是第二颗编码器读得不对，看 RM_Infantry/notes.md 的 JM 那节。"
                   "这期间位置只在零点所在那一圈电机轴里对，JM_IsOnline 一直是 0。")
    return out


def print_full(s):
    print(f"HAL tick {s['tick']} ms；CAN1 TEC {s['tec']}、REC {s['rec']}、最近一次错误：{LEC_NAMES[s['lec']]}"
          + ("，BUS-OFF" if s["boff"] else ""))
    print(f"节点 {s['id']}：反馈 {age_text(s, s['fb_tick'])}，状态帧 {age_text(s, s['status_tick'])}；"
          f"按 JM_IsOnline（{ONLINE_TIMEOUT_MS} ms）{'在线' if is_online(s) else '不在线'}")
    if s["status_tick"] != 0:
        state, fault, vbus, temp, warning, ctrl, inner = decode_status(s["status"])
        status_age = age(s, s["status_tick"])
        if ctrl != 0 or inner != 1:
            direct_iq = "（直接 Iq 帧会被丢掉：要运控外环 + 电流内环）"
        elif state != 2:
            direct_iq = "（模式对，但不在 RUNNING，电流帧会被丢掉）"
        else:
            direct_iq = "（直接 Iq 能用）"
        print(f"  状态 {STATE_NAMES.get(state, '?')}（{state}）；故障 0x{fault:04X} {bit_names(fault, FAULT_BITS) or '无'}；"
              f"警告 0x{warning:02X} {bit_names(warning, WARN_BITS) or '无'}"
              + (f"（过期了：这是 {status_age} ms 前那一帧）" if status_age > 300 else ""))
        print(f"  {CTRL_NAMES[ctrl]}外环 + {'电流' if inner else '电压'}内环{direct_iq}；"
              f"母线 {vbus:.2f} V；板温 {temp:.1f} ℃（没有 NTC 时是 0）")
    else:
        print("  还没收到过状态帧（0x380）")
    print(f"  pos_deg {wrap_deg_180(s['pos']):+.2f}°（回绕 -180~+180；原始 position_rad {s['pos']:+.4f}，{math.degrees(s['pos']):+.2f}°）   "
          f"velocity_rad_s {s['vel']:+.1f}")
    print(f"  驱动里：enable {s['drv_enable']}、current_a {s['out_a']:+.3f} A（限流、限速以后，出力时实际发的）、"
          f"driving {s['driving']}、下一个 Sequence {s['sequence']}；"
          f"从状态帧存的故障 0x{s['fault']:04X}、警告 0x{s['warning']:02X}")
    print(f"指令：jm_test_enable {s['enable']}，jm_test_current_a {s['cmd_a']:+.3f} A"
          + (f"；jm_test_new_id {s['new_id']}（还没换过去）" if s["new_id"] else ""))
    for text in hints(s):
        print(f"提示：{text}")


# ---------- 命令 ----------

USAGE = ("命令：set enable <0|1>、set current <A>、set id <1~63>、stop、info、config、iq、clear、scan、log、"
         "send <ID> <字节…>")
SIMPLE_COMMANDS = ("stop", "info", "config", "iq", "clear", "scan", "log")


def parse_command(words):
    """检查命令（拆好的几个词），返回一个元组；不对时抛 ValueError，带说明。"""
    name = words[0]
    if name in SIMPLE_COMMANDS and len(words) == 1:
        return (name,)
    if name == "send":
        if len(words) < 2:
            raise ValueError("send 的写法：send <ID> [最多 8 个十六进制字节]，比如 send 0x201 22 05 02 00 00 00 00 00")
        try:
            frame_id = int(words[1], 0)
            data = [int(b, 16) for b in words[2:]]
        except ValueError:
            raise ValueError("ID 写成 0x201 或 513，字节写成十六进制（22）") from None
        if not 0 <= frame_id <= 0x7FF:
            raise ValueError("标准帧 ID 是 0~0x7FF（原生协议只用标准帧）")
        if len(data) > 8 or any(not 0 <= b <= 0xFF for b in data):
            raise ValueError("最多 8 个字节，每个 00~FF")
        return ("send", frame_id, data)
    if name == "set" and len(words) == 3:
        key, text = words[1], words[2]
        if key == "enable":
            if text not in ("0", "1"):
                raise ValueError("enable 只能是 0 或 1")
            return ("enable", int(text))
        if key == "current":
            try:
                value = float(text)
            except ValueError:
                raise ValueError(f"current 要是一个数（A）：{text}") from None
            if not math.isfinite(value):
                raise ValueError(f"current 要是一个有限的数：{text}")
            return ("current", value)
        if key == "id":
            if not text.isdigit() or not 1 <= int(text) <= NODE_ID_MAX:
                raise ValueError(f"id 是 1~{NODE_ID_MAX}")
            return ("id", int(text))
    raise ValueError(USAGE)


def set_node(ocd, symbols, node):
    """写 jm_test_new_id，等程序换过去（它先等驱动给原来那个发出 DISABLE）。"""
    address = symbols["jm_test_new_id"][0]
    ocd.write(address, 8, [node])
    deadline = time.time() + 0.5
    while ocd.read(address, 8, 1)[0] != 0:
        if time.time() > deadline:
            print("0.5 s 还没换过去：原来那个节点的 DISABLE 一直进不了邮箱（CAN1 发不出去？看 TEC / LEC）。"
                  "jm_test_new_id 还留着，发出去以后程序自己换；jm_test_enable 已经清 0。")
            return
        time.sleep(0.005)
    now = ocd.read(symbols["jm_motor"][0], 8, 1)[0]
    if now == node:
        print(f"换成节点 {node} 了，jm_test_enable 清 0 了。驱动从头来：先问状态，再发 DISABLE。")
    else:
        print(f"没换：程序只认 1~{NODE_ID_MAX}，现在还是节点 {now}")


def cmd_stop(ocd, symbols):
    # 先停程序这边，免得驱动接着发电流；广播 DISABLE 不进重发缓存，Sequence 填什么都执行
    ocd.write(symbols["jm_test_enable"][0], 8, [0])
    send_frame(ocd, symbols, ID_MGMT, [CMD_DISABLE, 0, 0, 0, 0, 0, 0, 0])
    print("jm_test_enable 清 0 了，广播 DISABLE（0x200）也发出去了：总线上所有节点关桥（这一帧不回 ACK）。")


def cmd_info(ocd, symbols, node):
    since = rx_count(ocd, symbols)
    seq = send_mgmt(ocd, symbols, node, CMD_GET_DEVICE_INFO)
    frame = wait_frame(ocd, symbols, since, lambda f: is_ack(f, node, CMD_GET_DEVICE_INFO, seq))
    if frame is None:
        print(f"节点 {node} 0.2 s 内没回 GET_DEVICE_INFO 的 ACK（0x{ID_ACK + node:03X}）。")
        return
    data = frame[2]
    if data[2] != 0:
        print(ack_text(node, data))
        return
    caps = [name for bit, name in enumerate(CAPS_BITS) if data[5] & (1 << bit)]
    print(f"节点 {node}：板号 {data[4]}（{BOARD_NAMES.get(data[4], '?')}），固件 {data[6]}.{data[7]}，"
          f"状态 {STATE_NAMES.get(data[3], data[3])}")
    print(f"  能力 0x{data[5]:02X}：{'、'.join(caps) if caps else '无'}")
    if not data[5] & 0x01:
        print("  没有第二编码器：单编码器固件，上电位置只在零点附近对，不报「多圈位置未建立」。")


def cmd_config(ocd, symbols, node):
    for page in (0, 1, 2):
        since = rx_count(ocd, symbols)
        seq = send_mgmt(ocd, symbols, node, CMD_GET_CURRENT_CONFIG, page)

        def match(f):
            return ((f[0] == ID_CURRENT_CONFIG + node and f[1] == 8 and f[2][0] == page and f[2][1] == seq)
                    or is_ack(f, node, CMD_GET_CURRENT_CONFIG, seq))

        frame = wait_frame(ocd, symbols, since, match)
        if frame is None:
            print(f"第 {page} 页：节点 {node} 0.2 s 内没回（0x{ID_CURRENT_CONFIG + node:03X}）。")
            return
        if frame[0] == ID_ACK + node:
            print(f"第 {page} 页：{ack_text(node, frame[2])}")
            return
        a, b, c = struct.unpack("<HHH", bytes(frame[2][2:8]))
        if page == 0:
            print(f"第 0 页：电流上限 {a * 0.001:.3f} A，电压上限 {b * 0.0001:.4f}（× 母线，相电压幅值），"
                  f"电流环设计带宽 {c} Hz")
        elif page == 1:
            print(f"第 1 页：电流环 Kp {a * 0.001:.3f} V/A，Ki {b} V/(A·s)，执行频率 {c} Hz")
        else:
            print(f"第 2 页：Kt {a * 0.001:.3f} N·m/A（固件里的常数：电机轴、相电流峰值），减速比 {b * 0.01:.2f}，"
                  f"扩展能力 0x{c:04X}{'（支持直接 Iq）' if c & 1 else '（不支持直接 Iq）'}")
            print("  RS02 本体：减速比 7.75，电机轴约 0.111 N·m/A。卖家固件填的 Kt 1.2；直接给电流不受 Kt 影响。")


def cmd_iq(ocd, symbols, node, times=5):
    print(f"节点 {node} GET_CURRENT_STATE（Id、Iq 是最近一次有效采样；关桥时不更新，看个大概）：")
    for _ in range(times):
        since = rx_count(ocd, symbols)
        seq = send_mgmt(ocd, symbols, node, CMD_GET_CURRENT_STATE)
        frame = wait_frame(ocd, symbols, since,
                           lambda f: (f[0] == ID_CURRENT_STATE + node and f[1] == 8)
                           or is_ack(f, node, CMD_GET_CURRENT_STATE, seq))
        if frame is None:
            print(f"  0.2 s 内没回（0x{ID_CURRENT_STATE + node:03X}）")
            return
        if frame[0] == ID_ACK + node:
            print(f"  {ack_text(node, frame[2])}")
            return
        print(f"  {current_state_text(frame[2])}")
        time.sleep(0.05)


def cmd_clear(ocd, symbols, node):
    since = rx_count(ocd, symbols)
    seq = send_mgmt(ocd, symbols, node, CMD_CLEAR_FAULT)
    frame = wait_frame(ocd, symbols, since, lambda f: is_ack(f, node, CMD_CLEAR_FAULT, seq))
    if frame is None:
        print(f"节点 {node} 0.2 s 内没回 CLEAR_FAULT 的 ACK。")
        return
    print(ack_text(node, frame[2]))
    if frame[2][2] == 4:
        print("FAULT_ACTIVE：故障条件还在，清不掉（看 --once 的故障位和提示）。")
    elif frame[2][2] == 0:
        print("清了（本来没故障也回 OK）。驱动下一次问状态（100 ms 内）才更新故障位。")


def cmd_scan(ocd, symbols):
    s = read_state(ocd, symbols)
    current = s["id"]
    status_age = age(s, s["status_tick"])
    if status_age is not None and status_age <= 300:
        print(f"节点 {current}（现在测的，驱动每 100 ms 问一次）：{status_age} ms 前回过状态帧，{status_text(s['status'])}")
    else:
        print(f"节点 {current}（现在测的）：状态帧{age_text(s, s['status_tick'])}，不回话。")
    print(f"给节点 1~{NODE_ID_MAX} 发 GET_STATUS（跳过 {current}：它的状态帧被程序直接用掉，不进记录）…", flush=True)
    since = rx_count(ocd, symbols)
    replies, others, lost = {}, [], 0
    for node in [n for n in range(1, NODE_ID_MAX + 1) if n != current] + [None]:   # 最后多读一次，收最后一个的应答
        if node is not None:
            send_mgmt(ocd, symbols, node, CMD_GET_STATUS)
        else:
            time.sleep(0.05)
        count, new = read_log(ocd, symbols, since)
        lost += count - since - len(new)
        since = count
        for frame in new:
            if (frame[0] & ~NODE_MASK) == ID_STATUS and frame[1] == 8 and frame[0] & NODE_MASK:
                replies.setdefault(frame[0] & NODE_MASK, []).append(frame)
            else:
                others.append(frame)
    for node, frames in sorted(replies.items()):
        print(f"  节点 {node}：{status_text(frames[-1][2])}"
              + (f"（回了 {len(frames)} 帧：可能有几个电机都是这个节点号）" if len(frames) > 1 else ""))
    seen = {}
    for frame in others:
        text = frame_text(frame)
        seen[text] = seen.get(text, 0) + 1
    if seen:
        print("  别的帧：")
        for text, times in seen.items():
            print(f"    {text}" + (f"  ×{times}" if times > 1 else ""))
    if lost:
        print(f"  （另外漏了 {lost} 帧：来得太快，记录只留 16 帧）")
    if replies:
        first = min(replies)
        print(f"要换成测节点 {first}：set id {first}")
    elif status_age is not None and status_age <= 300:
        print(f"没有别的节点回话，总线上只有节点 {current}。")
    else:
        print("谁都没回话。TEC、LEC 都是 0（帧有人应答）的话，电机烧的可能是兼容镜像（rs05、c620 等，不认原生协议）；"
              "否则先查供电和 CAN 线（--once 有提示）。")


def cmd_send(ocd, symbols, frame_id, data):
    since = rx_count(ocd, symbols)
    send_frame(ocd, symbols, frame_id, data)
    print(f"发了：0x{frame_id:03X} [{len(data)}] {' '.join(f'{b:02X}' for b in data)}")
    if (frame_id & ~NODE_MASK) in REALTIME_BASES and frame_id & NODE_MASK:
        print("注意：这是实时指令，原生固件没有超时，电机会一直保持它，程序里的限流、限速也管不到。停：stop。")
    time.sleep(0.2)
    print_frames_since(ocd, symbols, since, "0.2 s 内收到的帧：")


def run_command(ocd, symbols, command, interactive):
    """执行一条命令。interactive：一直读的时候输入的，执行完不打全部字段（下一行接着刷）。"""
    name = command[0]
    s = read_state(ocd, symbols)
    node = s["id"]
    if name == "enable":
        ocd.write(symbols["jm_test_enable"][0], 8, [command[1]])
        print(f"写进去了：jm_test_enable = {command[1]}")
        if command[1] == 1 and s["status_tick"] != 0:
            state, _, _, _, _, ctrl, inner = decode_status(s["status"])
            if state != 2 or ctrl != 0 or inner != 1:
                print(f"注意：电机现在是 {status_text(s['status'])}，电流帧会被整帧丢掉（--once 有提示）。")
    elif name == "current":
        value = command[1]
        ocd.write(symbols["jm_test_current_a"][0], 32, [struct.unpack("<I", struct.pack("<f", value))[0]])
        print(f"写进去了：jm_test_current_a = {value:g} A"
              + (f"（程序里限到 ±{CURRENT_LIMIT_A:g} A）" if abs(value) > CURRENT_LIMIT_A else ""))
    elif name == "id":
        set_node(ocd, symbols, command[1])
    elif name == "stop":
        cmd_stop(ocd, symbols)
    elif name == "info":
        cmd_info(ocd, symbols, node)
    elif name == "config":
        cmd_config(ocd, symbols, node)
    elif name == "iq":
        cmd_iq(ocd, symbols, node)
    elif name == "clear":
        cmd_clear(ocd, symbols, node)
    elif name == "scan":
        cmd_scan(ocd, symbols)
    elif name == "send":
        cmd_send(ocd, symbols, command[1], command[2])
    if not interactive and name in ("enable", "current", "id", "stop", "clear"):
        # 等程序跑几个周期（DISABLE、第一帧反馈；清故障要等驱动下一次问状态），再读一遍
        time.sleep(0.15 if name == "clear" else 0.05)
        print()
        print_full(read_state(ocd, symbols))


def read_stdin_line():
    """读一行键盘输入；没有输入了（输入被重定向且读完）返回 None。"""
    line = sys.stdin.readline()
    return line if line else None


def start_command_reader(commands):
    """一直读时另开一个线程读键盘：每行一条命令，检查好放进 commands 队列，由主循环在两次读数之间执行。
    这个线程只碰键盘，不碰 OpenOCD。"""
    def run():
        while True:
            line = read_stdin_line()
            if line is None:
                return
            words = line.split()
            if not words:
                continue
            if words == ["once"]:
                commands.put(("once",))
                continue
            try:
                command = parse_command(words)
            except ValueError as e:
                print(f"  （没执行：{e}；还能输入 once 打全部字段）", flush=True)
                continue
            if command == ("log",):
                print("  （log 只能单独运行：jm_watch.py log）", flush=True)
                continue
            commands.put(command)

    threading.Thread(target=run, daemon=True).start()


def watch(ocd, symbols, period):
    commands = queue.Queue()
    start_command_reader(commands)
    print("一直读，Ctrl+C 退出（jm_test_enable 是 1 的话退出前清 0）。可以直接在这里输入命令再回车，比如 set enable 1、"
          "set current 0.2、stop、iq、once（输入的字会和刷新的行混在一起，打完回车就行）。\n"
          "fb / sa：反馈 / 状态帧几毫秒前收到的；st、Vbus、temp、fault、wn（警告）、mode（外环 / 内环）来自状态帧；"
          "en、cmd_A 是写的指令，out_A 是驱动实际发的；dv：驱动的 driving；rx：记过的帧数（新的另起一行打）。\n"
          "1.6 原生固件没有指令超时（1.8 有 50 ms 租约）：主控板停住（断点、暂停、烧录、复位）时 1.6 电机保持最后一条电流，停板子之前先 set enable 0。",
          flush=True)
    s = read_state(ocd, symbols)
    since = s["rx_count"]
    line, last_tick = 0, None
    while True:
        print_line(s, header=(line % 20 == 0), stalled=(s["tick"] == last_tick))
        last_tick = s["tick"]
        line += 1
        count, new = read_log(ocd, symbols, since, s["rx_count"])
        for frame in new[:8]:
            print(f"  收到 {frame_text(frame)}")
        skipped = count - since - min(len(new), 8)
        if skipped > 0:
            print(f"  （另外 {skipped} 帧没打出来，用 log 看）")
        since = count
        while not commands.empty():
            command = commands.get()
            if command == ("once",):
                print_full(read_state(ocd, symbols))
            else:
                run_command(ocd, symbols, command, interactive=True)
            since = rx_count(ocd, symbols)       # 命令自己打过它等的应答，不再重打
            sys.stdout.flush()                          # 输出接到管道时也马上出来
            line = 0                                    # 下一行重新打表头
        time.sleep(period)
        s = read_state(ocd, symbols)


def disable_on_exit(port, symbols):
    """一直读按 Ctrl+C 退出时：jm_test_enable 是 1 就清 0（原生没有超时，接下来停 C 板的话电机会一直保持最后一条电流）。
    另开一个连接：Ctrl+C 可能打断在一条命令中间，原来那个连接里会留着没收的应答。"""
    try:
        ocd = OpenOcd(socket.create_connection(("127.0.0.1", port), timeout=1.0))
        try:
            address = symbols["jm_test_enable"][0]
            if ocd.read(address, 8, 1)[0] == 1:
                ocd.write(address, 8, [0])
                print("退出前把 jm_test_enable 清 0 了（驱动下一帧发 DISABLE）。")
        finally:
            ocd.sock.close()
    except (RuntimeError, ConnectionError, OSError) as e:
        print(f"退出前想把 jm_test_enable 清 0，没写成：{e}。电机可能还在出力：再运行 jm_watch.py stop。")


def main():
    parser = argparse.ArgumentParser(description="JM_test_F405：OpenOCD 不停核读写测试变量")
    parser.add_argument("--elf", default=DEFAULT_ELF, help="烧进板子的那个 ELF（默认 build/Debug/JM_test_F405.elf）")
    parser.add_argument("--openocd", default=DEFAULT_OPENOCD, help="没有在跑的 OpenOCD 时用来起一个")
    parser.add_argument("--cfg", default=DEFAULT_CFG, help="OpenOCD 的板子配置")
    parser.add_argument("--port", type=int, default=6666, help="OpenOCD 的 TCL 端口")
    parser.add_argument("--period", type=float, default=0.2, help="一直读时每行间隔，秒")
    parser.add_argument("--once", action="store_true", help="读一次，打全部字段")
    parser.add_argument("command", nargs="*", help="set enable|current|id <值>、stop、info、config、iq、clear、scan、log、"
                        "send <ID> <字节…>")
    # 固定 UTF-8：输出走管道（Git Bash 等）时 Python 默认用 GBK，中文会乱码。报错（sys.exit）走 stderr
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    args = parser.parse_args()

    command = None
    if args.command:
        try:
            command = parse_command(args.command)
        except ValueError as e:
            parser.error(str(e))
    symbols = find_symbols(args.elf)
    ocd, proc = connect(args)
    watching = False
    try:
        state = read_state(ocd, symbols)
        problems = layout_problems(state)
        time.sleep(0.03)
        running = ocd.read(symbols["uwTick"][0], 32, 1)[0] != state["tick"]
        if problems:
            sys.exit("读到的数和 ELF 对不上，什么都没写：\n  " + "\n  ".join(problems) + "\n"
                     + ("ELF 和板子里的程序可能不是同一次编译的：重新烧一遍，或者用 --elf 指定烧进去的那个。" if running else
                        "uwTick 不涨，程序没在跑：可能卡在 Error_Handler（Robot_Init 里配置出错）或者 HardFault，"
                        "也可能被调试器停住了。"))
        if not running:
            print("注意：uwTick 不涨，程序没在跑（被调试器停住、卡在 Error_Handler 或 HardFault）。"
                  "电机保持最后一条指令，这里写什么都不起作用。", flush=True)
        if command is None and args.once:
            print_full(state)
            count = state["rx_count"]
            print_frames_since(ocd, symbols, max(0, count - RX_LOG_SIZE),
                               f"最近收到的帧（驱动用掉的除外，一共记过 {count} 帧）：")
        elif command is None:
            watching = True
            watch(ocd, symbols, args.period)
        elif command == ("log",):
            since = state["rx_count"]
            print(f"从第 {since} 帧往后打印新收到的帧（驱动用掉的除外），Ctrl+C 退出", flush=True)
            while True:
                count, new = read_log(ocd, symbols, since)
                if count - since > len(new):
                    print(f"  （漏了 {count - since - len(new)} 帧：来得太快，记录只留 16 帧）")
                for frame in new:
                    print(f"  {frame_text(frame)}", flush=True)
                since = count
                time.sleep(0.05)
        else:
            run_command(ocd, symbols, command, interactive=False)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ConnectionError, OSError) as e:
        log_hint = f"\nOpenOCD 日志：{proc.log_path}" if proc is not None else ""
        sys.exit(f"读写失败：{e}{log_hint}")
    finally:
        if watching:
            disable_on_exit(args.port, symbols)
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
