"""Pi_Bridge 第 2 步：电脑 ⇄ Pi 的 UDP 回环，量 Wi-Fi 这一段的丢包和延迟。

Pi 上要有程序把收到的包原样回给发件人（pi_bridge 第 2 步的回环，或者 ~/study/udp/udp_echo）。
这边按固定频率发包，每个包带序号和发出时刻，回来的包算往返；每秒打一行，结束打总结。
Ctrl+C 提前结束也打总结（这时还在路上的几个包算成丢）。

    python udp_probe.py                         # 默认 k1:9000，50 Hz，60 s
    python udp_probe.py --hz 100 --seconds 600
"""
import argparse
import ctypes
import select
import socket
import statistics
import struct
import sys
import time

PACKET = struct.Struct('<IQ')   # 序号 u32 + 发出时刻 u64（perf_counter_ns），小端，共 12 B
GRACE_S = 1.0                   # 最后一个包发完再等这么久收迟到的回包，还没回的算丢


def print_second(no, sent, rtts, gap_ms):
    """一秒一行，开头是打这行时的钟点（和 Pi 上 ping -D、日志对时间用）。
    往返、间隔都按回包到达的那一秒算；这一秒一个回包都没有就打 --"""
    if rtts:
        tail = f'往返 中位 {statistics.median(rtts):5.1f}  最大 {max(rtts):5.1f} ms  回包最大间隔 {gap_ms:5.1f} ms'
    else:
        tail = '往返 --'
    print(f'{time.strftime("%H:%M:%S")} {no:4d} s  发 {sent:3d}  收 {len(rtts):3d}  {tail}')


def main():
    ap = argparse.ArgumentParser(description='电脑 ⇄ Pi 的 UDP 回环测试')
    ap.add_argument('--host', default='k1', help='Pi 的主机名或 IP（默认短名 k1；k1.local 在手机热点下要解析 30 多秒）')
    ap.add_argument('--port', type=int, default=9000)
    ap.add_argument('--hz', type=float, default=50, help='每秒发几个包')
    ap.add_argument('--seconds', type=float, default=60, help='发多久')
    args = ap.parse_args()

    if sys.platform == 'win32':
        # select 的超时默认按 15.6 ms 的系统时钟取整（本机实测：要 20 ms，实际 31 ms），发包节奏会乱；调成 1 ms
        ctypes.windll.winmm.timeBeginPeriod(1)

    t = time.perf_counter()
    addr = socket.getaddrinfo(args.host, args.port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # UDP 的 connect 不握手、不发包，只是定下对端：send 发给它，recv 只收它回的；getsockname 能看出走的哪块网卡
    sock.connect(addr)
    print(f'{args.host} 解析成 {addr[0]}（{time.perf_counter() - t:.2f} s），本机 {sock.getsockname()[0]}，'
          f'{args.hz:g} Hz 发 {args.seconds:g} s')

    total = int(args.seconds * args.hz)
    period = 1.0 / args.hz
    got = bytearray(total)      # got[序号] = 1：回来过，再回来就是重复
    rtts = []                   # 全程的往返（ms）
    dup = 0
    unreachable = 0
    max_gap = 0.0               # 全程相邻两个回包的最大间隔（ms）
    gaps_over_100 = 0
    last_rx_ns = None           # 上一个回包到的时刻
    seq = 0
    sec_no = 0
    sec_sent = 0
    sec_rtts = []
    sec_gap = 0.0

    start = time.perf_counter()
    next_send = start
    next_print = start + 1.0
    try:
        while True:
            now = time.perf_counter()
            if now >= next_print:
                sec_no += 1
                print_second(sec_no, sec_sent, sec_rtts, sec_gap)
                sec_sent = 0
                sec_rtts = []
                sec_gap = 0.0
                next_print += 1.0
            if seq < total:
                if now >= next_send:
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
                data = sock.recv(64)
            except ConnectionResetError:
                # Windows 的 UDP socket 收到 ICMP 端口不可达（Pi 上这个端口没有程序在收）时，下一次 recv 抛这个。
                # 只在本机 127.0.0.1 上碰到过：经 Wi-Fi 到 Pi 时，Pi 回了 ICMP，这边却收不到，
                # 所以这个数是 0 不说明对端在收，Pi 上程序没开时看着就是全丢
                unreachable += 1
                if unreachable == 1:
                    print(f'收到端口不可达：{addr[0]}:{args.port} 上没有程序在收，先在 Pi 上把回环开起来')
                continue
            rx_ns = time.perf_counter_ns()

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
    lost = seq - sum(got[:seq])
    print(f'\n共发 {seq}  收 {len(rtts)}  丢 {lost}（{lost / seq:.2%}）  重复 {dup}  端口不可达 {unreachable}')
    if rtts:
        print(f'往返 ms：最小 {min(rtts):.1f}  中位 {statistics.median(rtts):.1f}  最大 {max(rtts):.1f}；'
              f'超过 50 ms {sum(r > 50 for r in rtts)} 个，超过 100 ms {sum(r > 100 for r in rtts)} 个')
        print(f'相邻回包最大间隔 {max_gap:.1f} ms，超过 100 ms 的 {gaps_over_100} 次')


if __name__ == '__main__':
    main()
