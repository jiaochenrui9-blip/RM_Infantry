# -*- coding: utf-8 -*-
"""
在树莓派上不经 pi_bridge 直接读写 C 板的串口（USB 虚拟串口，或 CH340），看两个方向通不通、丢不丢字节。

先只听 1.5 s（只有 CAR_STATUS，约 580 B/s），再每 100 ms 发一帧心跳、开 IMU 波形 6 s（约 18.5 KB/s，
每秒 100 个 177 字节的波形帧），最后停波形。只发心跳和开 / 停波形，不使能云台。
顺带看 IMU 在不在更新：角速度带噪声，一直是同一个值就是采样停了（上电后升温、标定的半分钟里也不动）。
C 板要烧带 App/tuner 的固件（Gimbal_test_JM）才有波形。

用法：python3 serial_probe.py [串口]，默认找 C 板的 USB 虚拟串口，找不到用 /dev/ttyUSB0
退出码：0 都正常，1 丢了或 IMU 没更新，2 C 板没在发
"""

import glob
import os
import select
import sys
import termios
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "..", "..", "PC", "Tuner_Computer", "tuner")]
import protocol as P  # noqa: E402

WAVE_HZ = 100               # 每秒几个波形帧
WAVE_GROUP_IMU = 4          # 通道 5 是 yaw 角速度


def open_port(path):
    """和 serial.c 一样：raw、921600、8N1、不流控"""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    iflag, oflag, cflag, lflag, _, _, cc = termios.tcgetattr(fd)
    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR
               | termios.IGNCR | termios.ICRNL | termios.IXON)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
    cflag |= termios.CS8 | termios.CLOCAL | termios.CREAD
    termios.tcsetattr(fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, termios.B921600, termios.B921600, cc])
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def run(fd, seconds, wave):
    """-> (每秒字节数, 收到的帧, 坏帧数, 发了几个心跳, 回来的心跳的往返时间 ms)"""
    parser, frames, total = P.StreamParser(), [], 0
    t0 = next_hb = time.monotonic()
    starts, sent, rtts = 0, 0, []
    while (now := time.monotonic()) - t0 < seconds:
        if wave and now >= next_hb:
            os.write(fd, P.pack(P.CMD_HEARTBEAT, P.HEARTBEAT.pack(int((now - t0) * 1000), P.SRC_PC, 0)))
            sent += 1
            # 开波形的命令没回 ACK 就 1 s 后再发一次
            if starts == 0 or (starts == 1 and now - t0 > 1.0 and not any(f.cmd == P.CMD_ACK for f in frames)):
                os.write(fd, P.pack(P.CMD_SYS_CTRL, P.SYS_CTRL.pack(P.SYS_WAVE_START, WAVE_GROUP_IMU)))
                starts += 1
            next_hb = now + 0.1
        if select.select([fd], [], [], 0.01)[0]:
            chunk = os.read(fd, 4096)
            total += len(chunk)
            for frame in parser.feed(chunk):
                frames.append(frame)
                if frame.cmd == P.CMD_HEARTBEAT:
                    rtts.append((time.monotonic() - t0) * 1000 - P.HEARTBEAT.unpack(frame.data)[0])
    return total / seconds, frames, parser.errors, sent, rtts


def main():
    ports = sys.argv[1:] or glob.glob("/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_*")
    fd = open_port(ports[0] if ports else "/dev/ttyUSB0")
    try:
        rate, frames, bad, _, _ = run(fd, 1.5, False)
        print(f"不开波形：{rate:5.0f} B/s，{len(frames)} 帧，坏 {bad}")
        if not frames:
            print("C 板没在发：看 C 板有没有电、线接好没有；走 USB 的话固件要带 pc_link_usb")
            return 2
        seconds = 6.0
        rate, frames, bad, sent, rtts = run(fd, seconds, True)
    finally:
        for _ in range(2):
            os.write(fd, P.pack(P.CMD_SYS_CTRL, P.SYS_CTRL.pack(P.SYS_WAVE_STOP, 0)))
            time.sleep(0.05)
        os.close(fd)

    waves = [f for f in frames if f.cmd == P.CMD_WAVE_BATCH]
    lost = sum((b.seq - a.seq - 1) % 256 for a, b in zip(frames, frames[1:]))
    want = WAVE_HZ * seconds
    print(f"开波形：  {rate:5.0f} B/s，波形帧 {len(waves)} 个（应约 {want:.0f}），坏 {bad}，按 seq 丢 {lost} 帧")
    ok = len(waves) >= 0.95 * want and lost <= 0.01 * want

    if rtts:
        print(f"心跳：    发 {sent} 回 {len(rtts)}，往返最大 {max(rtts):.0f} ms")
    else:
        print(f"心跳：    发 {sent} 回 0（树莓派 → C 板这个方向不通）")
    ok = ok and len(rtts) >= sent - 2       # 最后发的那一两个可能还没回来

    rates = {s[5] for f in waves for s in (P.decode_wave_batch(f.data) or (0, 0, 0, []))[3]}
    if waves and len(rates) <= 10:
        print(f"IMU：     yaw 角速度只出现过 {len(rates)} 个不同的值，采样停了（刚上电的话等标定完再跑）")
        ok = False
    elif waves:
        print(f"IMU：     在更新（yaw 角速度 {len(rates)} 个不同的值）")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
