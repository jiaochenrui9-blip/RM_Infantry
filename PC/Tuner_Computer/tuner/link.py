# -*- coding: utf-8 -*-
"""
链路层：串口（或仿真车）上收发协议帧。

- 写参数、激励、系统控制都等车端回应（PARAM_VALUE 或 ACK），200 ms 没回就重发，最多 3 次。
  ESP-NOW 默认是广播发送，没有 MAC 层重传，丢帧只能靠这里补。
- 急停每 60 ms 发一次，直到车端回 ACK，最多 6 次。
- 心跳每 250 ms 一次，第一个回应算 RTT。车载 ESP32 透传模式下自己会回心跳（state 0），
  所以“主控在线”看的是最近 1 s 有没有波形、参数值或 ACK，心跳只用来量 RTT。
- 波形按车端时间戳算回传频率和丢帧：相邻两帧的间隔是正常间隔的几倍，就丢了几减一帧。
"""

import statistics
import struct
import threading
import time
from collections import deque
from typing import Callable, Dict, Optional

import serial
import serial.tools.list_ports

from . import protocol as P

ESP32_USB_VIDS = {0x10C4: "CP210x", 0x1A86: "CH34x", 0x0403: "FTDI", 0x303A: "ESP32 USB"}


def list_ports():
    out = []
    for p in serial.tools.list_ports.comports():
        chip = ESP32_USB_VIDS.get(p.vid or -1, "")
        out.append({"dev": p.device, "desc": p.description or p.device, "chip": chip})
    return sorted(out, key=lambda x: (x["chip"] == "", x["dev"]))


class SerialTransport:
    is_sim = False

    def __init__(self, port: str, baud: int) -> None:
        s = serial.Serial()
        s.port = port
        s.baudrate = baud
        s.timeout = 0.02
        s.write_timeout = 0.5
        # DevKit 的自动下载电路由 DTR/RTS 控制 EN 和 IO0，打开串口时都拉成无效，ESP32 才不会被复位
        s.dtr = False
        s.rts = False
        s.open()
        self.ser = s
        self.name = port
        self._wlock = threading.Lock()

    def write(self, data: bytes) -> None:
        with self._wlock:
            self.ser.write(data)

    def read(self, timeout: float = 0.05) -> bytes:
        n = self.ser.in_waiting
        return self.ser.read(n if n else 1)

    def close(self) -> None:
        try:
            self.ser.close()
        except Exception:
            pass


def _f32(v: float) -> float:
    return struct.unpack("<f", struct.pack("<f", v))[0]


class Link:
    HEARTBEAT_S = 0.25
    RETRY_S = 0.2
    TRIES = 3
    ESTOP_RETRY_S = 0.06
    ESTOP_TRIES = 6
    ALIVE_S = 1.0

    def __init__(self, transport, on_wave: Callable, on_event: Callable) -> None:
        self.t = transport
        self.on_wave = on_wave
        self.on_event = on_event
        self.parser = P.StreamParser()
        self._lock = threading.Lock()
        self._seq = 0
        self._pending: Dict[tuple, dict] = {}
        self._hb_sent: Dict[int, float] = {}
        self._t0 = time.monotonic()
        self.rtt_ms: Optional[float] = None
        self.bridge: Optional[dict] = None
        self._bridge_at = 0.0
        self._car_at = 0.0
        self._states = deque()          # (时刻, 心跳里的 state)
        self._wave_at = deque()         # 最近 1 s 收到波形的时刻
        self._wave_ts = None            # 上一帧波形的车端时间戳
        self._gaps = deque(maxlen=200)  # 最近的帧间隔（ms）
        self._lost = deque()            # (时刻, 丢了几帧)
        self.group: Optional[int] = None
        self.closed = False
        self._stop = threading.Event()
        self._threads = [threading.Thread(target=self._reader, name="link-rx", daemon=True),
                         threading.Thread(target=self._ticker, name="link-tick", daemon=True)]
        for th in self._threads:
            th.start()

    # ---------------------------------------------------------------- 发送

    def _send(self, cmd: int, payload: bytes) -> int:
        with self._lock:
            seq = self._seq
            self._seq = (self._seq + 1) & 0xFF
        try:
            self.t.write(P.pack(cmd, payload, seq))
        except Exception as exc:
            self._fail(f"串口写失败：{exc}")
        return seq

    def _reliable(self, key: tuple, cmd: int, payload: bytes, info: dict,
                  tries: int = TRIES, interval: float = RETRY_S) -> None:
        seq = self._send(cmd, payload)
        with self._lock:
            self._pending[key] = {"cmd": cmd, "payload": payload, "seqs": {seq}, "tries": 1, "max": tries,
                                  "interval": interval, "last": time.monotonic(), "info": info}

    def param_set(self, pid: int, value: float) -> None:
        self._reliable(("param", pid), P.CMD_PARAM_SET, P.PARAM_SET.pack(pid, value),
                       {"what": "param", "id": pid, "value": _f32(value)})

    def get_all(self) -> None:
        self._send(P.CMD_PARAM_GET, P.PARAM_GET.pack(P.PARAM_ID_ALL))

    def sys_ctrl(self, action: int, arg: int, what: str, req=None) -> None:
        self._reliable(("sys", action), P.CMD_SYS_CTRL, P.SYS_CTRL.pack(action, arg),
                       {"what": what, "req": req})

    def excite(self, axis: int, kind: int, amp: float, freq: float, dur_ms: int, req=None) -> None:
        self._reliable(("excite",), P.CMD_STEP_TEST, P.STEP_TEST.pack(axis, kind, amp, freq, int(dur_ms)),
                       {"what": "excite" if kind != P.EXCITE_STOP else "excite_stop", "req": req})

    def wave_start(self, group: int) -> None:
        self.group = group
        self.sys_ctrl(P.SYS_WAVE_START, group, "wave")

    def estop(self, release: bool = False) -> None:
        active = P.ESTOP_RELEASE if release else P.ESTOP_ENTER
        with self._lock:
            self._pending.pop(("estop",), None)
        self._reliable(("estop",), P.CMD_ESTOP, P.ESTOP.pack(active, P.ESTOP_REASON_MANUAL),
                       {"what": "estop_release" if release else "estop"},
                       tries=self.ESTOP_TRIES, interval=self.ESTOP_RETRY_S)

    def close(self) -> None:
        self.closed = True
        self._stop.set()
        self.t.close()
        for th in self._threads:
            if th is not threading.current_thread():
                th.join(timeout=1.0)

    def _fail(self, text: str) -> None:
        if not self.closed:
            self.closed = True
            self._stop.set()
            self.on_event({"t": "link_lost", "text": text})

    # ---------------------------------------------------------------- 接收

    def _reader(self) -> None:
        while not self._stop.is_set():
            try:
                data = self.t.read(0.05)
            except Exception as exc:
                self._fail(f"串口读失败：{exc}")
                return
            if data:
                for f in self.parser.feed(data):
                    try:
                        self._dispatch(f)
                    except Exception as exc:       # 一帧处理出错不能让收数线程停掉
                        self.on_event({"t": "log", "level": "warn", "text": f"处理 0x{f.cmd:04X} 出错：{exc}"})

    def _resolve(self, match: Callable[[dict], bool]) -> Optional[dict]:
        with self._lock:
            for key, p in list(self._pending.items()):
                if match(p):
                    del self._pending[key]
                    return p
        return None

    def _dispatch(self, f: P.Frame) -> None:
        now = time.monotonic()
        cmd = f.cmd
        if cmd == P.CMD_WAVE_DATA:
            w = P.decode_wave(f.data)
            if w:
                self._car_at = now
                self._wave_stat(now, w[0])
                self.on_wave(*w)
        elif cmd == P.CMD_PARAM_VALUE:
            pv = P.decode(P.PARAM_VALUE, f.data)
            if pv:
                self._car_at = now
                pid, value, status = pv
                pend = self._resolve(lambda p: p["info"]["what"] == "param" and p["info"]["id"] == pid)
                if status == P.STATUS_OK:
                    self.on_event({"t": "param", "id": pid, "value": value, "state": "ok"})
                elif status == P.STATUS_UNKNOWN_ID and pend is None:
                    self.on_event({"t": "param", "id": pid, "value": None, "state": "missing"})
                else:
                    self.on_event({"t": "param", "id": pid, "value": value, "state": "fail",
                                   "reason": P.STATUS_TEXT.get(status, f"状态 {status}")})
        elif cmd == P.CMD_ACK:
            ak = P.decode(P.ACK, f.data)
            if ak:
                self._car_at = now
                acked, seq, result = ak
                pend = self._resolve(lambda p: p["cmd"] == acked and seq in p["seqs"])
                if pend is None:
                    return
                info = pend["info"]
                reason = "" if result == P.STATUS_OK else P.STATUS_TEXT.get(result, f"状态 {result}")
                if info["what"] == "param":
                    if result != P.STATUS_OK:
                        self.on_event({"t": "param", "id": info["id"], "value": None, "state": "fail",
                                       "reason": reason})
                    else:   # ACK 先于 PARAM_VALUE 到时，按请求的值算生效
                        self.on_event({"t": "param", "id": info["id"], "value": info["value"], "state": "ok"})
                else:
                    self.on_event({"t": "ack", "what": info["what"], "req": info.get("req"),
                                   "ok": result == P.STATUS_OK, "reason": reason})
        elif cmd == P.CMD_HEARTBEAT:
            hb = P.decode(P.HEARTBEAT, f.data)
            if hb and hb[1] == P.SRC_CAR:
                sent = self._hb_sent.pop(hb[0], None)
                if sent is not None:
                    self.rtt_ms = (now - sent) * 1000.0
                self._states.append((now, hb[2]))
        elif cmd == P.CMD_LINK_STATUS:
            ls = P.decode(P.LINK_STATUS, f.data)
            if ls:
                rssi, ch, peer, _, tx_ok, tx_fail, rx, loss = ls
                self.bridge = {"rssi": rssi, "channel": ch, "peer": bool(peer), "tx_ok": tx_ok,
                               "tx_fail": tx_fail, "rx": rx, "loss": loss / 10.0}
                self._bridge_at = now

    def _wave_stat(self, now: float, ts: int) -> None:
        self._wave_at.append(now)
        last = self._wave_ts
        self._wave_ts = ts
        if last is None:
            return
        gap = (ts - last) & 0xFFFFFFFF
        if gap == 0 or gap > 2000:          # 车端复位或停过一阵，不算丢帧
            return
        self._gaps.append(gap)
        nominal = statistics.median_low(self._gaps)
        missed = round(gap / nominal) - 1 if nominal > 0 else 0
        if missed > 0:
            self._lost.append((now, missed))

    # ---------------------------------------------------------------- 定时：心跳、重发、状态

    def _ticker(self) -> None:
        next_hb = next_stat = 0.0
        while not self._stop.wait(0.02):
            now = time.monotonic()
            if now >= next_hb:
                next_hb = now + self.HEARTBEAT_S
                ts = int((now - self._t0) * 1000.0) & 0xFFFFFFFF
                self._hb_sent[ts] = now
                while len(self._hb_sent) > 16:
                    self._hb_sent.pop(next(iter(self._hb_sent)))
                self._send(P.CMD_HEARTBEAT, P.HEARTBEAT.pack(ts, P.SRC_PC, 0))
            self._retry(now)
            if now >= next_stat:
                next_stat = now + 0.25
                self.on_event(self.snapshot(now))

    def _retry(self, now: float) -> None:
        resend, failed = [], []
        with self._lock:
            for key, p in list(self._pending.items()):
                if now - p["last"] < p["interval"]:
                    continue
                if p["tries"] >= p["max"]:
                    failed.append(self._pending.pop(key))
                else:
                    p["tries"] += 1
                    p["last"] = now
                    resend.append(p)
        for p in resend:
            p["seqs"].add(self._send(p["cmd"], p["payload"]))
        for p in failed:
            info = p["info"]
            reason = f"发了 {p['max']} 次，车端没回应"
            if info["what"] == "param":
                self.on_event({"t": "param", "id": info["id"], "value": None, "state": "fail", "reason": reason})
            else:
                self.on_event({"t": "ack", "what": info["what"], "req": info.get("req"), "ok": False,
                               "reason": reason})

    def snapshot(self, now: Optional[float] = None) -> dict:
        now = time.monotonic() if now is None else now
        while self._wave_at and now - self._wave_at[0] > 1.0:
            self._wave_at.popleft()
        while self._lost and now - self._lost[0][0] > 2.0:
            self._lost.popleft()
        while self._states and now - self._states[0][0] > self.ALIVE_S:
            self._states.popleft()
        received_2s = len(self._wave_at) * 2
        lost = sum(n for _, n in self._lost)
        bridge_ok = self.bridge is not None and now - self._bridge_at < 1.2
        return {
            "t": "link",
            "port": self.t.name,
            "sim": self.t.is_sim,
            "bridge": dict(self.bridge, online=True) if bridge_ok else None,
            "car_alive": now - self._car_at < self.ALIVE_S,
            "car_state": max((s for _, s in self._states), default=None),
            "rtt": round(self.rtt_ms, 1) if self.rtt_ms is not None and self._states else None,
            "wave_hz": len(self._wave_at),
            "wave_loss": round(lost * 100.0 / (received_2s + lost), 2) if received_2s + lost else 0.0,
            "rx_ok": self.parser.ok,
            "rx_err": self.parser.errors,
        }
