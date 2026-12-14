"""电脑 ⇄ Pi 的 UDP 测试：按固定频率发包，回来的包算往返；每秒打一行，结束打总结。
Ctrl+C 提前结束也打总结（这时还在路上的几个包算成没回）。两种模式：

echo（默认）：Pi 上的程序把收到的包原样回给发件人（~/study/udp/udp_echo，或者第 2 步带回环的 pi_bridge），
    只量 Wi-Fi 这一段。包是 12 B：序号 + 发出时刻。
hb：Pi 上跑接成桥的 pi_bridge，C 板接着。发 HEARTBEAT 帧（src 0），C 板回 src 2 的心跳，量电脑 ⇄ Pi ⇄ C 板全程；
    顺便数收到几帧 CAR_STATUS（C 板每 50 ms 发一帧，pi_bridge 收到过这边的包以后才转过来）。

    python udp_probe.py                         # echo，默认 k1:9000，50 Hz，60 s
    python udp_probe.py --hz 100 --seconds 600
    python udp_probe.py --mode hb --seconds 600
"""
import argparse
import ctypes
import select
import socket
import statistics
import struct
import sys
import time

PACKET = struct.Struct('<IQ')   # echo 的包：序号 u32 + 发出时刻 u64（perf_counter_ns），小端，共 12 B
GRACE_S = 1.0                   # 最后一个包发完再等这么久收迟到的回包，还没回的算没回

# hb 的帧和 Shared/Link/pc_link.h 一样：SOF 0xA5 | data_len(u16) | seq(u8) | CRC8 | cmd(u16) | data | CRC16，小端
SOF = 0xA5
FRAME_OVERHEAD = 9              # 帧头 5 + cmd 2 + CRC16 2
CMD_HEARTBEAT = 0x0001
CMD_CAR_STATUS = 0x0201
SRC_PC = 0
SRC_CAR = 2
HEARTBEAT = struct.Struct('<IBB')   # PcLink_Heartbeat_t：timestamp_ms u32、src u8、state u8，6 B


def crc8(buf):
    """反射多项式 0x8C、初值 0xFF，和 frame.c、pc_link.c 一样按位算"""
    c = 0xFF
    for b in buf:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
    return c


def crc16(buf):
    """反射多项式 0x8408、初值 0xFFFF"""
    c = 0xFFFF
    for b in buf:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def pack_frame(cmd, data, seq):
    head = struct.pack('<BHB', SOF, len(data), seq & 0xFF)
    body = head + bytes([crc8(head)]) + struct.pack('<H', cmd) + data
    return body + struct.pack('<H', crc16(body))


def unpack_frame(pkt):
    """pi_bridge 拆出一帧就发一个 UDP 包，所以一个包就该是一整帧：
    包长和帧头里的 data_len 对得上、两个 CRC 都对，返回 (cmd, data)，否则返回 None"""
    if len(pkt) < FRAME_OVERHEAD or pkt[0] != SOF or len(pkt) != int.from_bytes(pkt[1:3], 'little') + FRAME_OVERHEAD:
        return None
    if crc8(pkt[:4]) != pkt[4] or crc16(pkt[:-2]) != int.from_bytes(pkt[-2:], 'little'):
        return None
    return int.from_bytes(pkt[5:7], 'little'), pkt[7:-2]


def print_second(no, sent, rtts, gap_ms, status):
    """一秒一行，开头是打这行时的钟点（和 Pi 上 ping -D、日志对时间用）。
    往返、间隔都按回包到达的那一秒算；这一秒一个回包都没有就打 --。
    status 是这一秒收到的 CAR_STATUS 帧数，echo 传 None、不打"""
    if rtts:
        tail = f'往返 中位 {statistics.median(rtts):5.1f}  最大 {max(rtts):5.1f} ms  回包最大间隔 {gap_ms:5.1f} ms'
    else:
        tail = '往返 --'
    mid = '' if status is None else f'  状态 {status:2d} 帧'
    print(f'{time.strftime("%H:%M:%S")} {no:4d} s  发 {sent:3d}  收 {len(rtts):3d}{mid}  {tail}')


def main():
    ap = argparse.ArgumentParser(description='电脑 ⇄ Pi 的 UDP 测试：echo 量 Wi-Fi 这一段，hb 经 pi_bridge 量到 C 板的全程')
    ap.add_argument('--mode', choices=('echo', 'hb'), default='echo',
                    help='echo：Pi 原样回包；hb：发心跳帧、C 板回（Pi 上要跑接成桥的 pi_bridge）')
    ap.add_argument('--host', default='k1', help='Pi 的主机名或 IP（默认短名 k1；k1.local 在手机热点下要解析 30 多秒）')
    ap.add_argument('--port', type=int, default=9000)
    ap.add_argument('--hz', type=float, default=50, help='每秒发几个包')
    ap.add_argument('--seconds', type=float, default=60, help='发多久')
    args = ap.parse_args()
    hb = args.mode == 'hb'

    if sys.platform == 'win32':
        # select 的超时默认按 15.6 ms 的系统时钟取整（本机实测：要 20 ms，实际 31 ms），发包节奏会乱；调成 1 ms。
        # Windows 11 节能时会不照 timeBeginPeriod 办：从后台起的、没有窗口的进程本机实测，约 3 s 后 select(1 ms)
        # 实际又是 15.6 ms。变粗的只是发包节奏，往返照样准（包到了 select 马上返回，那几秒 echo 的往返还是 0.2 ms）。
        # 所以先用 SetProcessInformation 关掉这一项：ProcessPowerThrottling（4），
        # ControlMask 置 PROCESS_POWER_THROTTLING_IGNORE_TIMER_RESOLUTION（0x4），StateMask 0 = 不忽略
        class PowerThrottlingState(ctypes.Structure):
            _fields_ = [('Version', ctypes.c_ulong), ('ControlMask', ctypes.c_ulong), ('StateMask', ctypes.c_ulong)]

        k32 = ctypes.WinDLL('kernel32')
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.SetProcessInformation.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_ulong]
        state = PowerThrottlingState(1, 0x4, 0)
        k32.SetProcessInformation(k32.GetCurrentProcess(), 4, ctypes.byref(state), ctypes.sizeof(state))
        ctypes.windll.winmm.timeBeginPeriod(1)

    t = time.perf_counter()
    addr = socket.getaddrinfo(args.host, args.port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # UDP 的 connect 不握手、不发包，只是定下对端：send 发给它，recv 只收它回的；getsockname 能看出走的哪块网卡
    sock.connect(addr)
    print(f'{args.host} 解析成 {addr[0]}（{time.perf_counter() - t:.2f} s），本机 {sock.getsockname()[0]}，'
          f'{args.mode} 模式 {args.hz:g} Hz 发 {args.seconds:g} s')

    total = int(args.seconds * args.hz)
    period = 1.0 / args.hz
    got = bytearray(total)      # got[序号] = 1：回来过，再回来就是重复
    sent_ns = [0] * total if hb else None   # hb：第 n 个心跳的发出时刻；echo 的发出时刻在包里带着
    rtts = []                   # 全程的往返（ms）
    dup = 0
    bad = 0                     # 格式不对的包：echo 是不是 12 B，hb 是包长和帧头对不上或 CRC 错
    stray = 0                   # hb：不是 C 板回这边的心跳（见收包那段）
    unreachable = 0
    status_frames = 0           # hb：全程收到的 CAR_STATUS 帧数
    max_gap = 0.0               # 全程相邻两个回包的最大间隔（ms）
    gaps_over_100 = 0
    last_rx_ns = None           # 上一个回包到的时刻
    seq = 0
    sec_no = 0
    sec_sent = 0
    sec_rtts = []
    sec_gap = 0.0
    sec_status = 0

    start = time.perf_counter()
    next_send = start
    next_print = start + 1.0
    try:
        while True:
            now = time.perf_counter()
            if now >= next_print:
                sec_no += 1
                print_second(sec_no, sec_sent, sec_rtts, sec_gap, sec_status if hb else None)
                sec_sent = 0
                sec_rtts = []
                sec_gap = 0.0
                sec_status = 0
                next_print += 1.0
            if seq < total:
                if now >= next_send:
                    if hb:
                        # timestamp 填序号：C 板只把它原样回过来，不看内容。发出时刻记在这边，往返不受 1 ms 分辨率的限制，
                        # 没回、重复也能按序号数。state 0（正常）C 板不看；帧头的 seq 只有 1 字节，C 板也不看
                        frame = pack_frame(CMD_HEARTBEAT, HEARTBEAT.pack(seq, SRC_PC, 0), seq)
                        sent_ns[seq] = time.perf_counter_ns()
                        sock.send(frame)
                    else:
                        sock.send(PACKET.pack(seq, time.perf_counter_ns()))
                    seq += 1
                    sec_sent += 1
                    next_send += period     # 按绝对时刻排，平均频率不漂
                    if next_send < now:     # 电脑这边卡过一个周期以上：不补发，从现在重新排
                        next_send = now + period
                deadline = next_send
            else:
                deadline = next_send + GRACE_S
                if now >= deadline:
                    break

            if not select.select([sock], [], [], max(0.0, min(deadline, next_print) - now))[0]:
                continue
            try:
                # 缓冲区比最长的帧（189 B）大得多：Windows 上包比缓冲区大时 recv 直接抛 OSError（WinError 10040），
                # 不像 Linux 那样截短了返回
                data = sock.recv(2048)
            except ConnectionResetError:
                # Windows 的 UDP socket 收到 ICMP 端口不可达（Pi 上这个端口没有程序在收）时，下一次 recv 抛这个。
                # 只在本机 127.0.0.1 上碰到过：经 Wi-Fi 到 Pi 时，Pi 回了 ICMP，这边却收不到，
                # 所以这个数是 0 不说明对端在收，Pi 上程序没开时看着就是全丢
                unreachable += 1
                if unreachable == 1:
                    print(f'收到端口不可达：{addr[0]}:{args.port} 上没有程序在收，先在 Pi 上把程序开起来')
                continue
            rx_ns = time.perf_counter_ns()

            if hb:
                frame = unpack_frame(data)
                if frame is None:
                    bad += 1
                    continue
                cmd, payload = frame
                if cmd == CMD_CAR_STATUS:
                    status_frames += 1
                    sec_status += 1
                    continue
                if cmd != CMD_HEARTBEAT or len(payload) != HEARTBEAT.size:
                    continue
                n, src, _ = HEARTBEAT.unpack(payload)
                if src != SRC_CAR or n >= seq:
                    # src 0 是这边发的帧被原样回来了（Pi 上的回环没删）；序号没发过的是 C 板回给 Pi 的
                    # （Pi 自己还在发心跳，timestamp 是 Pi 的时钟）
                    stray += 1
                    continue
                tx_ns = sent_ns[n]
            else:
                if len(data) != PACKET.size:
                    bad += 1
                    continue
                n, tx_ns = PACKET.unpack(data)
            if got[n]:
                dup += 1
                continue
            got[n] = 1
            rtt = (rx_ns - tx_ns) / 1e6
            rtts.append(rtt)
            sec_rtts.append(rtt)
            if last_rx_ns is not None:
                gap = (rx_ns - last_rx_ns) / 1e6
                sec_gap = max(sec_gap, gap)
                max_gap = max(max_gap, gap)
                if gap > 100:
                    gaps_over_100 += 1
            last_rx_ns = rx_ns
    except KeyboardInterrupt:
        pass

    if seq == 0:
        return
    elapsed = time.perf_counter() - start
    lost = seq - sum(got[:seq])
    print(f'\n共发 {seq}  收 {len(rtts)}  {"没回" if hb else "丢"} {lost}（{lost / seq:.2%}）  重复 {dup}  坏包 {bad}  '
          f'端口不可达 {unreachable}')
    if rtts:
        print(f'往返 ms：最小 {min(rtts):.1f}  中位 {statistics.median(rtts):.1f}  最大 {max(rtts):.1f}；'
              f'超过 50 ms {sum(r > 50 for r in rtts)} 个，超过 100 ms {sum(r > 100 for r in rtts)} 个')
        print(f'相邻回包最大间隔 {max_gap:.1f} ms，超过 100 ms 的 {gaps_over_100} 次')
    if hb:
        print(f'CAR_STATUS {status_frames} 帧（平均每秒 {status_frames / elapsed:.1f}），对不上的心跳 {stray}')
        if rtts and lost:
            print('没回的不一定是丢了：C 板约 1 ms 处理一次串口，同一次里收齐的几个心跳只回最后一个，'
                  'Wi-Fi 卡顿后心跳成串到达时会这样')


if __name__ == '__main__':
    main()
