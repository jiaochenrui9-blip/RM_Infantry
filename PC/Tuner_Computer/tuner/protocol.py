# -*- coding: utf-8 -*-
"""
RM-Tuner 协议的 Python 实现，和 firmware/common/rm_tuner_protocol.h 逐字节一致（tests 里有对照检查）。

帧（小端）：SOF 0xA5 | data_len(2) | seq(1) | CRC8(1) | cmd_id(2) | data(n) | CRC16(2)，总长 n + 9。
CRC 和裁判系统一样：CRC8 反射多项式 0x8C、初值 0xFF（校验前 4 字节）；
CRC16 反射多项式 0x8408、初值 0xFFFF（校验 CRC16 之前的全部字节）。
"""

import struct
from dataclasses import dataclass
from typing import List, Optional, Tuple

SOF = 0xA5
HEADER_LEN = 5
OVERHEAD = 9
MAX_DATA_LEN = 180
WAVE_MAX_CH = 8

CMD_HEARTBEAT = 0x0001
CMD_ESTOP = 0x0002
CMD_LINK_STATUS = 0x0202
CMD_PARAM_SET = 0x0401
CMD_PARAM_GET = 0x0402
CMD_PARAM_VALUE = 0x0403
CMD_WAVE_DATA = 0x0404
CMD_STEP_TEST = 0x0405
CMD_SYS_CTRL = 0x0406
CMD_ACK = 0x0407

PARAM_ID_ALL = 0xFFFF

STATUS_OK = 0
STATUS_UNKNOWN_ID = 1
STATUS_OUT_OF_RANGE = 2
STATUS_READONLY = 3
STATUS_ERROR = 4
STATUS_TEXT = {
    STATUS_OK: "成功",
    STATUS_UNKNOWN_ID: "车端没有这个参数",
    STATUS_OUT_OF_RANGE: "超出车端允许范围",
    STATUS_READONLY: "车端当前不允许改",
    STATUS_ERROR: "车端执行失败",
}

SYS_WAVE_STOP = 0
SYS_WAVE_START = 1
SYS_RESET_DEFAULT = 2
SYS_SAVE_FLASH = 3
# SYS_CTRL 的 4 原来是急停，改用 CMD_ESTOP（和 RM-Link 同一个命令码、同一个布局）

# ESTOP 的 active：1 进入急停（无力并锁住），0 解除；reason 只发 0（手动）
ESTOP_ENTER = 1
ESTOP_RELEASE = 0
ESTOP_REASON_MANUAL = 0

EXCITE_STOP = 0
EXCITE_STEP = 1
EXCITE_SQUARE = 2
EXCITE_SINE = 3

# 心跳的 src / state 字段
SRC_PC = 0
SRC_BRIDGE = 1
SRC_CAR = 2
STATE_NORMAL = 0
STATE_DEMO = 1
STATE_RELAX = 2

HEARTBEAT = struct.Struct("<IBB")
ESTOP = struct.Struct("<BB")
LINK_STATUS = struct.Struct("<bBBBHHHH")
PARAM_SET = struct.Struct("<Hf")
PARAM_GET = struct.Struct("<H")
PARAM_VALUE = struct.Struct("<HfB")
WAVE_HEAD = struct.Struct("<IBB")
STEP_TEST = struct.Struct("<BBffI")
SYS_CTRL = struct.Struct("<BB")
ACK = struct.Struct("<HBB")


def _crc_table(poly: int) -> Tuple[int, ...]:
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ poly if c & 1 else c >> 1
        table.append(c)
    return tuple(table)


_CRC8_TABLE = _crc_table(0x8C)
_CRC16_TABLE = _crc_table(0x8408)


def crc8(data, c: int = 0xFF) -> int:
    t = _CRC8_TABLE
    for b in data:
        c = t[c ^ b]
    return c


def crc16(data, c: int = 0xFFFF) -> int:
    t = _CRC16_TABLE
    for b in data:
        c = (c >> 8) ^ t[(c ^ b) & 0xFF]
    return c


def pack(cmd: int, payload: bytes = b"", seq: int = 0) -> bytes:
    n = len(payload)
    if n > MAX_DATA_LEN:
        raise ValueError(f"数据段 {n} 字节，超过上限 {MAX_DATA_LEN}")
    head = bytes((SOF, n & 0xFF, n >> 8, seq & 0xFF))
    body = head + bytes((crc8(head), cmd & 0xFF, (cmd >> 8) & 0xFF)) + payload
    c = crc16(body)
    return body + bytes((c & 0xFF, c >> 8))


@dataclass
class Frame:
    cmd: int
    seq: int
    data: bytes


class StreamParser:
    """字节流拆帧。帧头或 CRC 不对时从这个 SOF 的下一个字节接着找，
    不会把紧跟在一个假 SOF 后面的真帧一起丢掉。"""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.ok = 0
        self.crc8_err = 0
        self.crc16_err = 0
        self.len_err = 0

    @property
    def errors(self) -> int:
        return self.crc8_err + self.crc16_err + self.len_err

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> List[Frame]:
        buf = self._buf
        buf += data
        frames: List[Frame] = []
        n = len(buf)
        i = 0
        while True:
            j = buf.find(SOF, i)
            if j < 0:
                i = n
                break
            if n - j < HEADER_LEN:
                i = j
                break
            if crc8(buf[j:j + 4]) != buf[j + 4]:
                self.crc8_err += 1
                i = j + 1
                continue
            dlen = buf[j + 1] | (buf[j + 2] << 8)
            if dlen > MAX_DATA_LEN:
                self.len_err += 1
                i = j + 1
                continue
            end = j + dlen + OVERHEAD
            if end > n:
                i = j
                break
            if crc16(buf[j:end - 2]) != (buf[end - 2] | (buf[end - 1] << 8)):
                self.crc16_err += 1
                i = j + 1
                continue
            frames.append(Frame(buf[j + 5] | (buf[j + 6] << 8), buf[j + 3], bytes(buf[j + 7:end - 2])))
            self.ok += 1
            i = end
        del buf[:i]
        return frames


def decode_wave(data: bytes) -> Optional[Tuple[int, int, Tuple[float, ...]]]:
    """-> (车端时间戳 ms, 波形组, 各通道值)"""
    if len(data) < WAVE_HEAD.size:
        return None
    ts, group, cnt = WAVE_HEAD.unpack_from(data)
    cnt = min(cnt, WAVE_MAX_CH, (len(data) - WAVE_HEAD.size) // 4)
    return ts, group, struct.unpack_from(f"<{cnt}f", data, WAVE_HEAD.size)


def encode_wave(ts_ms: int, group: int, values) -> bytes:
    cnt = min(len(values), WAVE_MAX_CH)
    return WAVE_HEAD.pack(ts_ms & 0xFFFFFFFF, group, cnt) + struct.pack(f"<{cnt}f", *values[:cnt])


def decode(fmt: struct.Struct, data: bytes) -> Optional[tuple]:
    return fmt.unpack_from(data) if len(data) >= fmt.size else None
