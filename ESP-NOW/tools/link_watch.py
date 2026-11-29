#!/usr/bin/env python3
"""只接两块 ESP32 时看无线这一段通不通。桥端插在这台电脑上就行；车端也插上的话，顺便读它的日志。

用法（两块板已经烧好）。在哪个目录运行都行，路径写全：
    python C:/Project/RM_Infantry/ESP-NOW/tools/link_watch.py               自动找串口，每秒一行，Ctrl+C 退出并给结论
    python C:/Project/RM_Infantry/ESP-NOW/tools/link_watch.py --seconds 10  读 10 s 自己退出
下面简写成 link_watch.py：
    link_watch.py --bridge COM5 --car COM6    手动指定串口（自动没找到，或者插着别的 USB 转串口时）
    link_watch.py --loop                      车端 GPIO16、GPIO17 用杜邦线短接时用：每 20 ms 发一个心跳帧，
                                              走 桥端 → 空口 → 车端串口 → 短接线 → 车端 → 空口 → 桥端 回来，
                                              量往返时间和丢帧。接着 C 板时也能用，回来的就是 C 板回的心跳（src 2）

- 桥端 921600，读它每 200 ms 发的 LINK_STATUS（0x0202）；车端 115200，读它 UART0 的日志。
- 不带 --loop 时只读、什么都不发。
- 打开串口时 DTR、RTS 先拉成无效：DevKit 的自动下载电路用这两根线控制 EN 和 IO0，乱跳会把板子复位。
- 一个串口同时只能一个程序开：RM-Tuner、RM-Link、VS Code 的串口监视器要先关掉。
"""

import argparse
import re
import struct
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("缺 pyserial：pip install pyserial")

BRIDGE_BAUD = 921600
CAR_BAUD = 115200
CMD_HEARTBEAT = 0x0001
CMD_LINK_STATUS = 0x0202
MAX_DATA_LEN = 180
LOOP_PERIOD_S = 0.02        # --loop 时发心跳的间隔，和 RM-Link 的控制帧一样 50 Hz
LOOP_TIMEOUT_S = 1.0        # 发出去这么久没回来算丢
USB_UART = {0x10C4: "CP210x", 0x1A86: "CH34x", 0x0403: "FTDI"}     # DevKit 上常见的 USB 转串口芯片
ANSI = re.compile(r"\x1b\[[0-9;]*m")                                # IDF 日志的颜色码


def crc8(data):
    c = 0xFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
    return c


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def pack(cmd, data, seq):
    """打一帧：SOF 0xA5 | data_len | seq | CRC8 | cmd | data | CRC16，小端"""
    head = bytes([0xA5, len(data) & 0xFF, len(data) >> 8, seq & 0xFF])
    body = head + bytes([crc8(head)]) + struct.pack("<H", cmd) + data
    return body + struct.pack("<H", crc16(body))


class FrameParser:
    """字节流拆帧。帧头或 CRC16 不对就从下一个字节重新找 0xA5（上电时 bootloader 那几行 115200 的字会被跳过）"""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(0xA5)
            if i < 0:
                self.buf.clear()
                return frames
            del self.buf[:i]
            if len(self.buf) < 5:
                return frames
            n = self.buf[1] | (self.buf[2] << 8)
            if crc8(self.buf[:4]) != self.buf[4] or n > MAX_DATA_LEN:
                del self.buf[0]
                continue
            if len(self.buf) < n + 9:
                return frames
            f = bytes(self.buf[:n + 9])
            if crc16(f[:n + 7]) != (f[n + 7] | (f[n + 8] << 8)):
                del self.buf[0]
                continue
            del self.buf[:n + 9]
            frames.append((f[5] | (f[6] << 8), f[7:n + 7]))


class Watch:
    """桥端发来的字节 → 每秒一行；--loop 时发心跳、配回来的那个算往返时间"""

    def __init__(self, loop):
        self.parser = FrameParser()
        self.loop = loop
        self.status = None          # 最近一帧 LINK_STATUS
        self.base = None            # 上一行结束时那帧，算这一秒的增量
        self.status_n = 0           # 这一秒收到几帧 LINK_STATUS
        self.ever_status = False
        self.ever_online = False
        self.hb_ts = int(time.time() * 1000) & 0xFFFFFFFF  # 心跳的 timestamp，每发一个加 1，C 板原样回
        self.seq = 0
        self.pending = {}           # timestamp → 发出的时刻
        self.rtt = []               # 这一秒回来的往返时间，ms
        self.rtt_all = []
        self.sent = self.back = self.lost = 0           # 这一秒
        self.sent_all = self.back_all = self.lost_all = 0
        self.back_src = set()

    def on_bytes(self, data, now):
        for cmd, d in self.parser.feed(data):
            if cmd == CMD_LINK_STATUS and len(d) == 12:
                rssi, ch, online, _, tx_ok, tx_fail, rx, loss = struct.unpack("<bBBBHHHH", d)
                self.status = dict(rssi=rssi, ch=ch, online=online, tx_ok=tx_ok, tx_fail=tx_fail, rx=rx, loss=loss)
                self.status_n += 1
                self.ever_status = True
                self.ever_online |= online != 0
            elif cmd == CMD_HEARTBEAT and len(d) >= 6 and self.loop:
                ts, src = struct.unpack_from("<IB", d)
                if ts in self.pending:
                    ms = (now - self.pending.pop(ts)) * 1000.0
                    self.rtt.append(ms)
                    self.rtt_all.append(ms)
                    self.back += 1
                    self.back_all += 1
                    self.back_src.add(src)

    def heartbeat(self, now):
        self.hb_ts = (self.hb_ts + 1) & 0xFFFFFFFF
        self.pending[self.hb_ts] = now
        self.sent += 1
        self.sent_all += 1
        self.seq += 1
        return pack(CMD_HEARTBEAT, struct.pack("<IBB", self.hb_ts, 0, 0), self.seq)

    def line(self, now, t):
        for ts in [k for k, v in self.pending.items() if now - v > LOOP_TIMEOUT_S]:
            del self.pending[ts]
            self.lost += 1
            self.lost_all += 1
        s = self.status
        if self.status_n == 0:
            text = "桥端：这一秒没收到 LINK_STATUS"
        else:
            text = "桥端：LINK_STATUS {} 帧，车端 ESP32 {}，RSSI {} dBm，信道 {}".format(
                self.status_n, "在线" if s["online"] else "没连上", s["rssi"], s["ch"])
            if self.base is not None:
                d = lambda k: (s[k] - self.base[k]) & 0xFFFF     # 计数是 u16，回绕
                text += " | 这一秒 发 {}（失败 {}）收 {}".format(d("tx_ok") + d("tx_fail"), d("tx_fail"), d("rx"))
            text += " | 最近 64 次失败 {}‰".format(s["loss"])
            self.base = s
        if self.loop:
            text += " | 回环 发 {} 回 {}".format(self.sent, self.back)
            if self.lost:
                text += " 丢 {}".format(self.lost)
            if self.rtt:
                text += " 往返 {:.0f}/{:.0f}/{:.0f} ms".format(min(self.rtt), sum(self.rtt) / len(self.rtt), max(self.rtt))
        self.status_n = self.sent = self.back = self.lost = 0
        self.rtt = []
        return "{:4.0f} s  {}".format(t, text)

    def verdict(self):
        """最后的结论和退出码（0 = 通）"""
        if not self.ever_status:
            return 1, ("结论：桥端一帧 LINK_STATUS 都没出。串口没选错的话，多半烧的不是桥端固件"
                       "（link_config.h 的 LINK_IS_BRIDGE 要是 1），或者板子没跑起来")
        if not self.ever_online:
            return 1, ("结论：桥端好的，车端 ESP32 一直没连上。看车端上没上电、烧的是不是车端固件（LINK_IS_BRIDGE 0）、"
                       "两边信道一样不一样；车端蓝灯 1 Hz 闪就是没连上")
        s = self.status
        ok = s["online"] != 0
        if ok:
            text = "结论：通。车端 ESP32 在线，RSSI {} dBm，最近 64 次发送失败 {}‰".format(s["rssi"], s["loss"])
        else:
            text = "结论：连上过，但最后断开了（最后一帧 LINK_STATUS 是没连上）"
        if self.loop and self.back_all == 0:
            ok = False
            text += "；回环一个都没回来：车端 GPIO16、GPIO17 短接了吗（接着 C 板的话，C 板跑起来了吗）"
        elif self.loop:
            r = sorted(self.rtt_all)
            text += "；回环 发 {} 回 {} 丢 {}，往返 最小 {:.1f} / 中位 {:.1f} / 最大 {:.1f} ms，回来的心跳 src {}".format(
                self.sent_all, self.back_all, self.lost_all, r[0], r[len(r) // 2], r[-1], sorted(self.back_src))
        return (0 if ok else 1), text


def open_port(port, baud):
    s = serial.Serial()
    s.port = port
    s.baudrate = baud
    s.timeout = 0       # 不阻塞：有多少读多少，读完马上记时刻，往返时间才准
    s.dtr = False       # 两根都拉成无效，DevKit 不复位
    s.rts = False
    s.open()
    return s


def read_for(port, baud, seconds):
    with open_port(port, baud) as s:
        end = time.monotonic() + seconds
        data = bytearray()
        while time.monotonic() < end:
            data += s.read(s.in_waiting)
            time.sleep(0.01)
        return bytes(data)


def probe(port):
    """认串口：921600 下 0.6 s 内拆出 LINK_STATUS 是桥端；115200 下 1.2 s 内有 "link:" 日志是车端（每秒一行）"""
    try:
        frames = FrameParser().feed(read_for(port, BRIDGE_BAUD, 0.6))
        if any(cmd == CMD_LINK_STATUS for cmd, _ in frames):
            return "bridge", ""
        text = ANSI.sub("", read_for(port, CAR_BAUD, 1.2).decode("utf-8", "replace"))
        if " link: " in text:
            return "car", ""
        last = [x for x in text.splitlines() if x.strip()]
        return None, ("115200 下收到：" + last[-1][:60]) if last else "两种波特率都没收到能认的东西"
    except serial.SerialException as e:
        return None, "打不开（被别的程序占着？）：{}".format(e)


def main():
    ap = argparse.ArgumentParser(description="只接两块 ESP32 时看无线这一段通不通")
    ap.add_argument("--bridge", help="桥端串口，比如 COM5；不给就自动找")
    ap.add_argument("--car", help="车端串口；不给就在剩下的串口里找，找不到就不读车端日志")
    ap.add_argument("--loop", action="store_true", help="车端 GPIO16、GPIO17 短接时，发心跳量往返时间")
    ap.add_argument("--seconds", type=float, default=0, help="读这么久就退出，0 = 一直读到 Ctrl+C")
    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

    bridge, car = args.bridge, args.car
    if bridge is None or car is None:
        ports = [p for p in serial.tools.list_ports.comports()
                 if p.vid in USB_UART and p.device not in (bridge, car)]
        if not ports and bridge is None:
            print("没找到 USB 转串口（CP210x / CH34x / FTDI）。插着的串口：")
            for p in serial.tools.list_ports.comports():
                print("  {}  {}".format(p.device, p.description))
            print("桥端插上了吗、设备管理器里驱动装好了吗")
            return 1
        for p in ports:
            role, why = probe(p.device)
            print("{}（{}）：{}".format(p.device, USB_UART[p.vid],
                                       {"bridge": "桥端", "car": "车端"}.get(role, "没认出来，" + why)))
            if role == "bridge" and bridge is None:
                bridge = p.device
            elif role == "car" and car is None:
                car = p.device
        if bridge is None:
            print("没找到桥端：烧的是不是桥端固件（LINK_IS_BRIDGE 1），串口是不是被别的程序占着")
            return 1

    sb = open_port(bridge, BRIDGE_BAUD)
    sc = open_port(car, CAR_BAUD) if car else None
    print("读桥端 {}{}{}".format(bridge, "，车端 " + car if car else "（车端日志不读）",
                                "，每 20 ms 发一个心跳量回环" if args.loop else "，只读"))
    w = Watch(args.loop)
    car_buf = b""
    t0 = time.monotonic()
    next_line = t0 + 1.0
    next_hb = t0
    try:
        while True:
            data = sb.read(sb.in_waiting)
            now = time.monotonic()
            w.on_bytes(data, now)
            if sc is not None:
                car_buf += sc.read(sc.in_waiting)
                *done, car_buf = car_buf.split(b"\n")
                for raw in done:
                    text = ANSI.sub("", raw.decode("utf-8", "replace")).strip()
                    if text:
                        print("       车端 | " + text, flush=True)
            if args.loop and now >= next_hb:
                sb.write(w.heartbeat(time.monotonic()))
                next_hb += LOOP_PERIOD_S
            if now >= next_line:
                print(w.line(now, now - t0), flush=True)
                next_line += 1.0
            if args.seconds and now - t0 >= args.seconds:
                break
            if not data:
                time.sleep(0.0005)
    except KeyboardInterrupt:
        pass
    code, text = w.verdict()
    print(text)
    return code


if __name__ == "__main__":
    sys.exit(main())
