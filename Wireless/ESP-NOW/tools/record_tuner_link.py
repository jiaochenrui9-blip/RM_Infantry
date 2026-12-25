#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
RM-Tuner 旁录脚本：只读接入本地 RM-Tuner 服务的 WebSocket（默认 127.0.0.1:8765/ws），
不抢串口、不向车端发任何控制指令，记录链路状态快照并统计 RSSI、RTT、丢帧和断开情况。

用法（RM-Tuner 已打开并连上发射端）：
    python C:/Project/RM_Infantry/Wireless/ESP-NOW/tools/record_tuner_link.py
    python C:/Project/RM_Infantry/Wireless/ESP-NOW/tools/record_tuner_link.py --seconds 180 --tag ch11

说明：
- 默认存到脚本所在工程的 logs/ 目录下，文件名为 link_<时间>[_<tag>].csv。
- 统计依赖 server.py 每 0.25 s 推送的 JSON link 消息，以及二进制波形帧里的车端时间戳。
- 本脚本只做旁听；若 RM-Tuner 窗口先关掉，只剩本脚本连着服务时，退出本脚本会触发服务收尾。
"""

import argparse
import base64
import csv
import json
import os
import socket
import statistics
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT_DIR = HERE.parent
LOG_DIR = PROJECT_DIR / "logs"


def ws_connect(host: str, port: int, path: str = "/ws", timeout: float = 5.0):
    """用标准库完成 WebSocket 客户端握手，返回 (sock, 残留字节缓冲)。"""
    sock = socket.create_connection((host, port), timeout=timeout)
    sock.settimeout(timeout)
    key = base64.b64encode(os.urandom(16)).decode("ascii")
    req = (
        f"GET {path} HTTP/1.1\r\n"
        f"Host: {host}:{port}\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Key: {key}\r\n"
        "Sec-WebSocket-Version: 13\r\n"
        "\r\n"
    )
    sock.sendall(req.encode("ascii"))
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            sock.close()
            raise ConnectionError("WebSocket 握手失败：连接被关闭")
        buf += chunk
    header = buf.split(b"\r\n\r\n", 1)[0].decode("latin1", "replace")
    if "101" not in header.splitlines()[0]:
        sock.close()
        raise ConnectionError(f"WebSocket 握手被拒绝：{header.splitlines()[0]}")
    # 若握手包后紧跟数据，放进 bytearray 由读函数先消费
    rest = bytearray(buf.split(b"\r\n\r\n", 1)[1])
    return sock, rest


def ws_recv_exact(sock: socket.socket, leftover: bytearray, n: int) -> bytes:
    """从 socket 读取恰好 n 个字节（先消费残留缓冲）。"""
    out = bytearray()
    if leftover:
        take = min(n, len(leftover))
        out.extend(leftover[:take])
        del leftover[:take]
    while len(out) < n:
        chunk = sock.recv(n - len(out))
        if not chunk:
            raise ConnectionError("WebSocket 连接断开")
        out.extend(chunk)
    return bytes(out)


def ws_send_frame(sock: socket.socket, opcode: int, payload: bytes = b"") -> None:
    """客户端发出的 WebSocket 帧必须带掩码。"""
    mask = os.urandom(4)
    n = len(payload)
    if n < 126:
        head = struct.pack("!BB", 0x80 | opcode, 0x80 | n)
    elif n < 65536:
        head = struct.pack("!BBH", 0x80 | opcode, 0x80 | 126, n)
    else:
        head = struct.pack("!BBQ", 0x80 | opcode, 0x80 | 127, n)
    masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
    sock.sendall(head + mask + masked)


def ws_read_frame(sock: socket.socket, leftover: bytearray):
    """读一帧 WebSocket，返回 (opcode, payload)。"""
    b0, b1 = ws_recv_exact(sock, leftover, 2)
    opcode = b0 & 0x0F
    length = b1 & 0x7F
    if length == 126:
        length = struct.unpack("!H", ws_recv_exact(sock, leftover, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", ws_recv_exact(sock, leftover, 8))[0]
    if b1 & 0x80:
        mask = ws_recv_exact(sock, leftover, 4)
        raw = ws_recv_exact(sock, leftover, length)
        payload = bytes(b ^ mask[i & 3] for i, b in enumerate(raw))
    else:
        payload = ws_recv_exact(sock, leftover, length)
    return opcode, payload


def pct(vals, p: float):
    """线性取分位数，p 取 0~100。"""
    if not vals:
        return None
    s = sorted(vals)
    idx = (len(s) - 1) * p / 100.0
    lo = int(idx)
    hi = min(lo + 1, len(s) - 1)
    frac = idx - lo
    return s[lo] + (s[hi] - s[lo]) * frac


def fmt_num(val, digits: int = 1) -> str:
    if val is None:
        return "—"
    return f"{val:.{digits}f}"


def main() -> int:
    ap = argparse.ArgumentParser(description="旁录 RM-Tuner 无线链路状态并输出统计")
    ap.add_argument("--host", default="127.0.0.1", help="RM-Tuner 服务地址")
    ap.add_argument("--port", type=int, default=8765, help="RM-Tuner 服务端口")
    ap.add_argument("--seconds", type=float, default=180.0, help="录制时长（秒）")
    ap.add_argument("--tag", default="", help="输出文件名附加标签，如 ch11")
    ap.add_argument("--out", default="", help="自定义 CSV 输出路径")
    args = ap.parse_args()

    if args.out:
        out_path = Path(args.out)
    else:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        suffix = f"_{args.tag}" if args.tag else ""
        out_path = LOG_DIR / f"link_{stamp}{suffix}.csv"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    print(f"连接 ws://{args.host}:{args.port}/ws，计划录制 {args.seconds:.0f} s ...", flush=True)
    try:
        sock, leftover = ws_connect(args.host, args.port, "/ws", timeout=5.0)
    except OSError as exc:
        print(f"连接失败：{exc}\n请确认 RM-Tuner 已打开。", flush=True)
        return 1

    sock.settimeout(2.0)
    t_start = time.monotonic()
    t_end = t_start + args.seconds
    last_print = 0.0

    # 汇总数据
    rssis = []
    rtts = []
    wave_hzs = []
    wave_losses = []
    channels = set()
    peer_online_samples = 0
    peer_offline_samples = 0
    car_alive_samples = 0
    car_dead_samples = 0
    disconnect_events = 0
    disconnect_duration_s = 0.0
    prev_peer = None
    prev_t = None
    first_bridge = None
    last_bridge = None
    rx_ok_start = None
    rx_err_start = None
    rx_ok_end = None
    rx_err_end = None

    # 波形时间戳连续性（二进制帧类型 1）
    wave_batches = 0
    wave_points = 0
    last_wave_ts = None
    wave_gap_ms_max = 0
    wave_gap_over_50ms = 0
    wave_gap_over_200ms = 0
    car_resets = 0
    n_rows = 0

    fields = [
        "elapsed_s", "wall_time", "channel", "peer_online", "rssi_dbm",
        "tx_ok", "tx_fail", "rx_count", "bridge_loss_pct",
        "car_alive", "car_state", "rtt_ms", "wave_hz", "wave_loss_pct",
        "rx_ok", "rx_err", "wave_gap_max_ms_since_last",
    ]
    interval_wave_gap_max = 0

    try:
        with out_path.open("w", newline="", encoding="utf-8") as fp:
            writer = csv.DictWriter(fp, fieldnames=fields)
            writer.writeheader()
            fp.flush()

            while time.monotonic() < t_end:
                try:
                    opcode, payload = ws_read_frame(sock, leftover)
                except socket.timeout:
                    continue
                except (ConnectionError, OSError) as exc:
                    print(f"\n连接中断：{exc}", flush=True)
                    break

                now = time.monotonic()
                elapsed = now - t_start

                if opcode == 0x8:
                    print("\n服务端关闭了 WebSocket。", flush=True)
                    break
                if opcode == 0x9:
                    ws_send_frame(sock, 0xA, payload)
                    continue
                if opcode == 0x2:
                    # 二进制波形帧：u8 类型(1) | u8 group | u8 nch | u8 0 | u32 n | u32 ts[n] | f32 values[...]
                    if len(payload) >= 8 and payload[0] == 1:
                        n_pts = struct.unpack_from("<I", payload, 4)[0]
                        if len(payload) >= 8 + 4 * n_pts and n_pts > 0:
                            ts_arr = struct.unpack_from(f"<{n_pts}I", payload, 8)
                            wave_batches += 1
                            wave_points += n_pts
                            for ts in ts_arr:
                                if last_wave_ts is not None:
                                    gap = (ts - last_wave_ts) & 0xFFFFFFFF
                                    if gap >= 0x80000000:
                                        car_resets += 1
                                    else:
                                        if gap > wave_gap_ms_max:
                                            wave_gap_ms_max = gap
                                        if gap > interval_wave_gap_max:
                                            interval_wave_gap_max = gap
                                        if gap > 50:
                                            wave_gap_over_50ms += 1
                                        if gap > 200:
                                            wave_gap_over_200ms += 1
                                last_wave_ts = ts
                    continue
                if opcode != 0x1:
                    continue

                try:
                    msg = json.loads(payload.decode("utf-8"))
                except ValueError:
                    continue
                if msg.get("t") != "link":
                    continue

                bridge = msg.get("bridge")
                peer = bool(bridge["peer"]) if bridge else False
                ch = bridge["channel"] if bridge else None
                rssi = bridge["rssi"] if (bridge and peer) else None
                tx_ok = bridge["tx_ok"] if bridge else None
                tx_fail = bridge["tx_fail"] if bridge else None
                rx_cnt = bridge["rx"] if bridge else None
                b_loss = bridge["loss"] if bridge else None
                car_alive = bool(msg.get("car_alive"))
                car_state = msg.get("car_state")
                rtt = msg.get("rtt")
                w_hz = msg.get("wave_hz")
                w_loss = msg.get("wave_loss")
                rx_ok = msg.get("rx_ok")
                rx_err = msg.get("rx_err")

                if ch is not None:
                    channels.add(ch)
                if peer:
                    peer_online_samples += 1
                    if rssi is not None:
                        rssis.append(rssi)
                else:
                    peer_offline_samples += 1
                if prev_peer is True and not peer:
                    disconnect_events += 1
                if prev_t is not None and prev_peer is False:
                    disconnect_duration_s += (now - prev_t)
                prev_peer = peer
                prev_t = now

                if car_alive:
                    car_alive_samples += 1
                else:
                    car_dead_samples += 1
                if rtt is not None:
                    rtts.append(rtt)
                if w_hz is not None:
                    wave_hzs.append(w_hz)
                if w_loss is not None and w_hz:
                    wave_losses.append(w_loss)
                if bridge is not None:
                    if first_bridge is None:
                        first_bridge = bridge
                    last_bridge = bridge
                if rx_ok is not None:
                    if rx_ok_start is None:
                        rx_ok_start = rx_ok
                    rx_ok_end = rx_ok
                if rx_err is not None:
                    if rx_err_start is None:
                        rx_err_start = rx_err
                    rx_err_end = rx_err

                writer.writerow({
                    "elapsed_s": f"{elapsed:.3f}",
                    "wall_time": time.strftime("%H:%M:%S"),
                    "channel": "" if ch is None else ch,
                    "peer_online": int(peer),
                    "rssi_dbm": "" if rssi is None else rssi,
                    "tx_ok": "" if tx_ok is None else tx_ok,
                    "tx_fail": "" if tx_fail is None else tx_fail,
                    "rx_count": "" if rx_cnt is None else rx_cnt,
                    "bridge_loss_pct": "" if b_loss is None else b_loss,
                    "car_alive": int(car_alive),
                    "car_state": "" if car_state is None else car_state,
                    "rtt_ms": "" if rtt is None else rtt,
                    "wave_hz": "" if w_hz is None else w_hz,
                    "wave_loss_pct": "" if w_loss is None else w_loss,
                    "rx_ok": "" if rx_ok is None else rx_ok,
                    "rx_err": "" if rx_err is None else rx_err,
                    "wave_gap_max_ms_since_last": interval_wave_gap_max,
                })
                interval_wave_gap_max = 0
                n_rows += 1

                if now - last_print >= 5.0:
                    last_print = now
                    fp.flush()
                    print(
                        f"[{elapsed:5.1f}/{args.seconds:.0f}s] "
                        f"CH={ch if ch is not None else '-'} "
                        f"peer={int(peer)} car={int(car_alive)} "
                        f"RSSI={rssi if rssi is not None else '-'}dBm "
                        f"RTT={rtt if rtt is not None else '-'}ms "
                        f"wave={w_hz if w_hz is not None else '-'}Hz "
                        f"loss={w_loss if w_loss is not None else '-'}% "
                        f"rx_err={rx_err if rx_err is not None else '-'}",
                        flush=True,
                    )
    except KeyboardInterrupt:
        print("\n收到中断，停止录制。", flush=True)
    finally:
        try:
            ws_send_frame(sock, 0x8)
        except OSError:
            pass
        sock.close()

    total_s = time.monotonic() - t_start
    print("\n=== 录制统计 ===", flush=True)
    print(f"CSV 文件：{out_path}", flush=True)
    print(f"实际时长：{total_s:.1f} s，link 快照：{n_rows} 条，信道：{sorted(channels) or '无'}", flush=True)
    if rssis:
        print(
            f"RSSI (dBm)：最小 {min(rssis)} | P5 {fmt_num(pct(rssis, 5))} | "
            f"中位 {fmt_num(statistics.median(rssis))} | P95 {fmt_num(pct(rssis, 95))} | 最大 {max(rssis)}",
            flush=True,
        )
    else:
        print("RSSI (dBm)：无数据", flush=True)
    if rtts:
        print(
            f"RTT (ms)：最小 {min(rtts):.1f} | 中位 {statistics.median(rtts):.1f} | "
            f"P95 {pct(rtts, 95):.1f} | 最大 {max(rtts):.1f}",
            flush=True,
        )
    else:
        print("RTT (ms)：无数据", flush=True)
    if wave_hzs:
        print(
            f"波形 Hz：最小 {min(wave_hzs)} | 中位 {fmt_num(statistics.median(wave_hzs), 0)} | 最大 {max(wave_hzs)}",
            flush=True,
        )
    if wave_losses:
        nz = sum(1 for x in wave_losses if x > 0)
        print(
            f"丢帧率 (%)：平均 {statistics.mean(wave_losses):.2f} | "
            f"中位 {statistics.median(wave_losses):.2f} | 最大 {max(wave_losses):.2f} | "
            f"非零采样 {nz}/{len(wave_losses)}",
            flush=True,
        )
    print(
        f"车载端在线：{peer_online_samples}/{peer_online_samples + peer_offline_samples}，"
        f"断开事件：{disconnect_events} 次，离线累计约 {disconnect_duration_s:.1f} s",
        flush=True,
    )
    print(
        f"主控在线：{car_alive_samples}/{car_alive_samples + car_dead_samples}",
        flush=True,
    )
    if first_bridge and last_bridge:
        d_ok = (last_bridge["tx_ok"] - first_bridge["tx_ok"]) & 0xFFFF
        d_fail = (last_bridge["tx_fail"] - first_bridge["tx_fail"]) & 0xFFFF
        d_rx = (last_bridge["rx"] - first_bridge["rx"]) & 0xFFFF
        b_total = d_ok + d_fail
        rate = (d_fail * 100.0 / b_total) if b_total else 0.0
        print(
            f"桥端计数增量（桥→车）：tx_ok +{d_ok}，tx_fail +{d_fail}（失败率 {rate:.2f}%），rx +{d_rx}",
            flush=True,
        )
    if rx_ok_start is not None and rx_ok_end is not None:
        print(
            f"串口帧计数增量：rx_ok +{rx_ok_end - rx_ok_start}，rx_err +{rx_err_end - rx_err_start}",
            flush=True,
        )
    print(
        f"波形时间戳连续性：{wave_batches} 批 / {wave_points} 点 | "
        f"最大间隔 {wave_gap_ms_max} ms | >50 ms {wave_gap_over_50ms} 次 | >200 ms {wave_gap_over_200ms} 次 | "
        f"车端复位回绕 {car_resets} 次",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
