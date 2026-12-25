# -*- coding: utf-8 -*-
"""
链路层：串口、UDP（经树莓派）或仿真车上收发协议帧。

- 要回应的请求（写参数、读参数、激励、系统控制）等不到回应就重发，最多 3 次。空口会丢包。
- 急停每 60 ms 发一次，直到车端回 ACK，约 1 s 还没有才算失败。
- 心跳每 100 ms 一次：算往返时间；车端 500 ms 没收到上位机的帧就自己退出使能、云台无力。
- 使能和急停以车端报的为准：使能看心跳回应里的 state，急停看状态帧的标志位。
- 车端有心跳却没有波形（刚连上、主控刚上电或复位过、心跳断过一阵被它关掉了）：自动重新开波形、重读全部参数。
- 丢帧按车端时间戳算：相邻两帧隔了几个正常间隔，就丢了几减一帧。
"""

import socket
import statistics
import threading
import time
from collections import deque
from typing import Callable, Dict, Iterable, Optional

import serial
import serial.tools.list_ports

from . import protocol as P

ESP32_USB_VIDS = {0x10C4: "CP210x", 0x1A86: "CH34x", 0x0403: "FTDI", 0x303A: "ESP32 USB"}

# 车端拒绝的原因。同一个结果码在不同的请求里意思不一样，这里没列的用 P.STATUS_TEXT
REJECT_TEXT = {
    ("param", P.STATUS_READONLY): "标定量和软限位要先切到「无力」才能改",
    ("reset_default", P.STATUS_READONLY): "要先切到「无力」：标定量和软限位也会一起恢复",
    ("mode", P.STATUS_READONLY): "急停还没解除，或者 RM-Link 正在发控制帧",
    ("mode", P.STATUS_ERROR): "云台电机不在线，或者 IMU 还在升温、标定",
    ("excite", P.STATUS_UNKNOWN_ID): "车端没有这个激励对象",
    ("excite", P.STATUS_READONLY): "云台还没使能，先点顶栏的「编码器」或「IMU」",
    ("excite", P.STATUS_OUT_OF_RANGE): "会走出软限位，或者幅值、频率、时长超范围",
    ("spin", P.STATUS_READONLY): "要先用「IMU」使能云台",
    ("spin", P.STATUS_ERROR): "C 板的固件太旧，没有这个开关，要重新烧",
    ("wave", P.STATUS_UNKNOWN_ID): "车端没有这一组波形：底盘、发射还没接；IMU 没有的话是 C 板的固件太旧",
}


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


class UdpTransport:
    """经树莓派上的 pi_bridge（Wireless/Pi_Bridge）到 C 板。一个包就是一整帧：pi_bridge 按长度把关，
    所以 write 一次只能给一帧。UDP 没有连接，pi_bridge 没开、网络断了都只是收不到数据，不当成链路断开。"""

    is_sim = False

    def __init__(self, host: str, port: int) -> None:
        if not 1 <= port <= 65535:          # getaddrinfo 会把超范围的端口按 65536 取余，发到别处
            raise OSError(f"UDP 端口要在 1～65535 之间：{port}")
        try:
            addr = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
        except OSError as exc:
            raise OSError(f"解析不了主机名 {host}：{exc}") from exc
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect(addr)             # 只收这个对端的包
        self.name = f"{host}:{port}" + ("" if addr[0] == host else f"（{addr[0]}）")     # 带上解析出的地址，解析错了看得出来

    def write(self, data: bytes) -> None:
        try:
            self.sock.send(data)
        except OSError:                     # 网络一时不通。要回应的请求由 Link 重发
            pass

    def read(self, timeout: float = 0.05) -> bytes:
        try:
            self.sock.settimeout(timeout)
            return self.sock.recv(2048)
        except socket.timeout:
            return b""
        except OSError:                     # 对面端口没开时 Windows 在这里报“连接被重置”（10054）
            time.sleep(timeout)
            return b""

    def close(self) -> None:
        self.sock.close()


class Link:
    HEARTBEAT_S = 0.1
    RETRY_S = 0.2
    TRIES = 3
    GET_ALL_RETRY_S = 0.6       # 车端每 5 ms 发一个参数，全发完才回 ACK，比别的请求等得久
    ASK_PER_TICK = 4            # 逐个问参数时每 20 ms 问几个：一个参数占一个空口包，车端排队也只排 8 个
    ESTOP_RETRY_S = 0.06
    ESTOP_TRIES = 17
    ALIVE_S = 1.0
    SYNC_S = 1.0                # 有心跳、没波形这么久就重新同步，也是两次同步的最小间隔

    def __init__(self, transport, on_wave: Callable, on_event: Callable, param_ids: Iterable[int] = (),
                 group: Optional[int] = None) -> None:
        """param_ids：界面上有哪些参数，读全部时用它查漏。group：要的波形组，None 是不要波形"""
        self.t = transport
        self.on_wave = on_wave
        self.on_event = on_event
        self.param_ids = tuple(param_ids)
        self.group = group
        self.mode = P.MODE_RELAX            # 云台使能，车端确认过的
        self.spin = False                   # 小陀螺，车端确认过的。云台换模式、退回无力时车端自己停
        self.estopped = False               # 急停锁着，车端报的
        self.parser = P.StreamParser()
        self.closed = False

        self._lock = threading.Lock()
        self._seq = 0
        self._pending: Dict[tuple, dict] = {}
        self._hb_sent: Dict[int, float] = {}
        self._t0 = time.monotonic()
        self._rtt_ms: Optional[float] = None
        self._bridge: Optional[dict] = None
        self._bridge_at = self._car_at = self._hb_at = self._wave_at = self._sync_at = float("-inf")
        self._car_state: Optional[int] = None
        self._tuner_ok: Optional[bool] = None       # 车端认不认调参帧，None 是还不知道
        self._group_refused = False                 # 车端说没有这一组，不再自动重开
        self._last_wave = None                      # 上一帧波形的 (组, 第一个采样的车端时间戳)
        self._gaps = deque(maxlen=200)              # 最近的帧间隔（ms）
        self._frames = deque()                      # 最近 2 s 的波形帧：(时刻, 采样数, 它前面丢了几帧)
        self._answered = set()                      # 这一轮读全部里车端回过的参数
        self._missing = set()                       # 车端说没有的参数，不再问
        self._ask = deque()                         # 等着逐个问的参数
        self._next_hb = self._next_stat = 0.0

        self._stop = threading.Event()
        self._threads = [threading.Thread(target=self._reader, name="link-rx", daemon=True),
                         threading.Thread(target=self._ticker, name="link-tick", daemon=True)]
        for th in self._threads:
            th.start()

    # ---------------------------------------------------------------- 发送

    def _next_seq(self) -> int:
        with self._lock:
            seq = self._seq
            self._seq = (self._seq + 1) & 0xFF
        return seq

    def _send(self, cmd: int, payload: bytes, seq: Optional[int] = None) -> None:
        try:
            self.t.write(P.pack(cmd, payload, self._next_seq() if seq is None else seq))
        except Exception as exc:
            self._fail(f"串口写失败：{exc}")

    def _reliable(self, key: tuple, cmd: int, payload: bytes, info: dict,
                  tries: int = TRIES, interval: float = RETRY_S) -> None:
        """发一个要回应的请求。同一个 key 只等最新的一个。info 原样带进结果事件；auto 是链路自己发的，成功和超时都不报"""
        seq = self._next_seq()
        with self._lock:        # 先登记再发，回应来得再快也对得上
            self._pending[key] = {"cmd": cmd, "payload": payload, "seqs": {seq}, "tries": 1, "max": tries,
                                  "interval": interval, "last": time.monotonic(), "info": info}
        self._send(cmd, payload, seq)

    def param_set(self, pid: int, value: float) -> None:
        self._reliable(("param", pid), P.CMD_PARAM_SET, P.PARAM_SET.pack(pid, value),
                       {"what": "param", "id": pid, "value": P.f32(value)})

    def get_all(self, auto: bool = False) -> None:
        """读全部参数。车端逐个报、报完回 ACK，那时还没报到的再逐个问：是丢包就补上，车端说没有才算没有"""
        self._answered = set()
        self._ask.clear()
        self._reliable(("get_all",), P.CMD_PARAM_GET, P.PARAM_GET.pack(P.PARAM_ID_ALL),
                       {"what": "get_all", "auto": auto}, interval=self.GET_ALL_RETRY_S)

    def sys_ctrl(self, action: int, arg: int, what: str, req=None, **info) -> None:
        self._reliable(("sys", action), P.CMD_SYS_CTRL, P.SYS_CTRL.pack(action, arg),
                       dict(info, what=what, req=req))

    def set_mode(self, mode: int, req=None, auto: bool = False) -> None:
        with self._lock:        # 还在重发的小陀螺不要了，免得换完模式又转起来
            self._pending.pop(("sys", P.SYS_CHASSIS_SPIN), None)
        self.sys_ctrl(P.SYS_GIMBAL_MODE, mode, "mode", req, mode=mode, auto=auto)

    def set_spin(self, on: bool, auto: bool = False) -> None:
        self.sys_ctrl(P.SYS_CHASSIS_SPIN, int(on), "spin", on=on, auto=auto)

    def excite(self, axis: int, kind: int, amp: float, freq: float, dur_ms: int, req=None) -> None:
        self._reliable(("excite",), P.CMD_STEP_TEST, P.STEP_TEST.pack(axis, kind, amp, freq, int(dur_ms)),
                       {"what": "excite" if kind != P.EXCITE_STOP else "excite_stop", "req": req})

    def wave_start(self, group: int, auto: bool = False) -> None:
        self.group = group
        self._group_refused = False
        self._sync_at = time.monotonic()
        self.sys_ctrl(P.SYS_WAVE_START, group, "wave", auto=auto)

    def estop(self, release: bool = False) -> None:
        if not release:         # 还在重发的使能、小陀螺、激励不要了，免得解除急停以后又生效
            with self._lock:
                self._pending.pop(("sys", P.SYS_GIMBAL_MODE), None)
                self._pending.pop(("sys", P.SYS_CHASSIS_SPIN), None)
                self._pending.pop(("excite",), None)
        active = P.ESTOP_RELEASE if release else P.ESTOP_ENTER
        self._reliable(("estop",), P.CMD_ESTOP, P.ESTOP.pack(active, P.ESTOP_REASON_MANUAL),
                       {"what": "estop_release" if release else "estop"},
                       tries=self.ESTOP_TRIES, interval=self.ESTOP_RETRY_S)

    def close(self) -> None:
        if not self.closed:     # 先让云台退出使能。这两帧丢了也没事：心跳一停，车端 500 ms 后自己退出
            self._send(P.CMD_SYS_CTRL, P.SYS_CTRL.pack(P.SYS_GIMBAL_MODE, P.MODE_RELAX))
            self._send(P.CMD_SYS_CTRL, P.SYS_CTRL.pack(P.SYS_WAVE_STOP, 0))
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
        if cmd == P.CMD_WAVE_BATCH:
            w = P.decode_wave_batch(f.data)
            if w:
                self._on_wave_frame(now, *w)
        elif cmd == P.CMD_WAVE_DATA:
            w = P.decode_wave(f.data)
            if w:
                self._on_wave_frame(now, w[0], w[1], 0, [w[2]])
        elif cmd == P.CMD_PARAM_VALUE:
            pv = P.decode(P.PARAM_VALUE, f.data)
            if pv:
                self._car_at = now
                self._tuner_ok = True
                self._on_param(*pv)
        elif cmd == P.CMD_ACK:
            ak = P.decode(P.ACK, f.data)
            if ak:
                self._car_at = now
                self._on_ack(*ak)
        elif cmd == P.CMD_HEARTBEAT:
            hb = P.decode(P.HEARTBEAT, f.data)
            if hb and hb[1] == P.SRC_CAR:
                self._car_at = self._hb_at = now
                self._on_car_heartbeat(now, hb[0], hb[2])
        elif cmd == P.CMD_CAR_STATUS:
            cs = P.decode(P.CAR_STATUS, f.data)
            if cs:
                self._car_at = now
                self._set_estopped(bool(cs[1] & P.CAR_FLAG_ESTOP))
        elif cmd == P.CMD_LINK_STATUS:
            ls = P.decode(P.LINK_STATUS, f.data)
            if ls:
                rssi, ch, peer, _, tx_ok, tx_fail, rx, loss = ls
                self._bridge = {"rssi": rssi, "channel": ch, "peer": bool(peer), "tx_ok": tx_ok,
                                "tx_fail": tx_fail, "rx": rx, "loss": loss / 10.0}
                self._bridge_at = now

    def _on_param(self, pid: int, value: float, status: int) -> None:
        self._answered.add(pid)
        self._resolve(lambda p: p["info"]["what"] == "get" and p["info"]["id"] == pid)

        def writing(p):
            return p["info"]["what"] == "param" and p["info"]["id"] == pid

        if status == P.STATUS_OK:
            # 值和请求的一样才算那次写成了：连着改几次时，先到的可能是上一次的回应
            pend = self._resolve(lambda p: writing(p) and p["info"]["value"] == value)
            self.on_event({"t": "param", "id": pid, "value": value, "state": "ok" if pend else "value"})
        elif status == P.STATUS_UNKNOWN_ID:
            self._missing.add(pid)
            self._resolve(writing)
            self.on_event({"t": "param", "id": pid, "value": None, "state": "missing"})
        else:
            pend = self._resolve(writing)
            self.on_event({"t": "param", "id": pid, "value": value, "state": "fail" if pend else "value",
                           "reason": self._reason("param", status)})

    def _on_ack(self, acked: int, seq: int, result: int) -> None:
        if acked != P.CMD_ESTOP:        # 急停是 robot_cmd 应答的，说明不了调参帧有没有人处理
            self._tuner_ok = True
        pend = self._resolve(lambda p: p["cmd"] == acked and seq in p["seqs"])
        if pend is None:
            return
        info, what, ok = pend["info"], pend["info"]["what"], result == P.STATUS_OK
        if what == "param":     # 车载 ESP32 的演示固件写参数也回 ACK，C 板只回 PARAM_VALUE
            self.on_event({"t": "param", "id": info["id"], "value": info["value"] if ok else None,
                           "state": "ok" if ok else "fail", "reason": self._reason(what, result)})
            return
        if ok:
            if what == "get_all":
                self._ask.extend(i for i in self.param_ids if i not in self._answered and i not in self._missing)
            elif what == "reset_default":
                self.get_all(auto=True)
            elif what in ("estop", "estop_release"):
                self._set_estopped(what == "estop")
            elif what == "mode" and self.mode != info["mode"]:
                self.mode, self.spin = info["mode"], False
                self.on_event({"t": "car"})
            elif what == "spin" and self.spin != info["on"]:
                self.spin = info["on"]
                self.on_event({"t": "car"})
        elif what == "wave":
            self._group_refused = True
        if not (ok and info.get("auto")):
            self.on_event(dict(info, t="ack", ok=ok, reason=self._reason(what, result)))

    @staticmethod
    def _reason(what: str, result: int) -> str:
        if result == P.STATUS_OK:
            return ""
        return REJECT_TEXT.get((what, result)) or P.STATUS_TEXT.get(result, f"状态 {result}")

    def _set_estopped(self, on: bool) -> None:
        if on == self.estopped:
            return
        self.estopped = on
        if on:
            self.mode, self.spin = P.MODE_RELAX, False
        self.on_event({"t": "car"})

    def _on_car_heartbeat(self, now: float, ts: int, state: int) -> None:
        with self._lock:
            sent = self._hb_sent.pop(ts, None)
            asking = ("sys", P.SYS_GIMBAL_MODE) in self._pending
        if sent is not None:
            self._rtt_ms = (now - sent) * 1000.0
        self._car_state = state
        # 车端按收到的先后回：使能的 ACK 之后到的心跳，state 一定是使能以后的，不会拿旧的误判
        if state == P.STATE_RELAX and self.mode != P.MODE_RELAX:
            self.mode, self.spin = P.MODE_RELAX, False
            self.on_event({"t": "car", "text": "云台自己退回无力了：电机掉线、IMU 失效、心跳断过 0.5 s、主控复位，"
                                               "或者 RM-Link 在发控制帧"})
        elif state == P.STATE_NORMAL and self.mode == P.MODE_RELAX and not asking:
            # 这边以为无力，车端却在闭环：使能的应答全丢了，或者是上一次连接留下的。让它退出
            self.set_mode(P.MODE_RELAX, auto=True)

    def _on_wave_frame(self, now: float, first: int, group: int, period: int, samples) -> None:
        self._car_at = self._wave_at = now
        self._tuner_ok = True
        missed = 0
        if self._last_wave is not None and self._last_wave[0] == group:
            gap = (first - self._last_wave[1]) & 0xFFFFFFFF
            if gap >= 0x80000000:
                self.on_event({"t": "log", "level": "warn",
                               "text": "主控复位过：在线改的参数都回到了固件里的值"})
            elif 0 < gap <= 2000:           # 更久就是停过一阵，不算丢帧
                self._gaps.append(gap)
                missed = max(0, round(gap / statistics.median_low(self._gaps)) - 1)
        self._last_wave = (group, first)
        with self._lock:
            self._frames.append((now, len(samples), missed))
        for i, values in enumerate(samples):
            self.on_wave((first + i * period) & 0xFFFFFFFF, group, values)

    # ---------------------------------------------------------------- 定时：心跳、重发、同步、状态

    def _ticker(self) -> None:
        while not self._stop.wait(0.02):
            try:
                self._tick(time.monotonic())
            except Exception as exc:        # 这个线程停了心跳就停了
                self.on_event({"t": "log", "level": "warn", "text": f"链路定时处理出错：{exc}"})

    def _tick(self, now: float) -> None:
        if now >= self._next_hb:
            self._next_hb = now + self.HEARTBEAT_S
            ts = int((now - self._t0) * 1000.0) & 0xFFFFFFFF
            with self._lock:
                self._hb_sent[ts] = now
                while len(self._hb_sent) > 16:
                    del self._hb_sent[next(iter(self._hb_sent))]
            self._send(P.CMD_HEARTBEAT, P.HEARTBEAT.pack(ts, P.SRC_PC, 0))
        self._retry(now)
        for _ in range(self.ASK_PER_TICK):
            try:
                pid = self._ask.popleft()
            except IndexError:
                break
            self._reliable(("get", pid), P.CMD_PARAM_GET, P.PARAM_GET.pack(pid),
                           {"what": "get", "id": pid, "auto": True})
        if (self.group is not None and not self._group_refused and now - self._hb_at < 0.5
                and now - self._wave_at > self.SYNC_S and now - self._sync_at > self.SYNC_S):
            self.wave_start(self.group, auto=True)
            self.get_all(auto=True)
        if now >= self._next_stat:
            self._next_stat = now + 0.25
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
            seq = self._next_seq()
            p["seqs"].add(seq)
            self._send(p["cmd"], p["payload"], seq)
        for p in failed:
            info = p["info"]
            reason = f"发了 {p['max']} 次，车端没回应"
            if p["cmd"] != P.CMD_ESTOP:
                self._tuner_ok = False
            if info["what"] == "param":
                self.on_event({"t": "param", "id": info["id"], "value": None, "state": "fail", "reason": reason})
            elif not info.get("auto"):
                self.on_event(dict(info, t="ack", ok=False, reason=reason))
            if info["what"] == "spin" and info["on"]:       # 也可能是应答丢了、车上已经在转：让它停
                self.set_spin(False, auto=True)

    def snapshot(self, now: Optional[float] = None) -> dict:
        now = time.monotonic() if now is None else now
        with self._lock:
            while self._frames and now - self._frames[0][0] > 2.0:
                self._frames.popleft()
            samples = sum(n for t, n, _ in self._frames if now - t <= 1.0)
            received, lost = len(self._frames), sum(m for _, _, m in self._frames)
        in_touch = now - self._hb_at < self.ALIVE_S
        return {
            "t": "link",
            "port": self.t.name,
            "sim": self.t.is_sim,
            "bridge": self._bridge if now - self._bridge_at < 1.2 else None,
            "car_alive": now - self._car_at < self.ALIVE_S,
            "car_state": self._car_state if in_touch else None,
            "tuner_ok": self._tuner_ok,
            "rtt": round(self._rtt_ms, 1) if in_touch and self._rtt_ms is not None else None,
            "wave_hz": samples,
            "wave_loss": round(lost * 100.0 / (received + lost), 2) if received + lost else 0.0,
            "rx_ok": self.parser.ok,
            "rx_err": self.parser.errors,
        }
