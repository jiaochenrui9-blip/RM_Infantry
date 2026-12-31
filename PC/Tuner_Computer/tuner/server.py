# -*- coding: utf-8 -*-
"""
本地服务：给界面（tuner/web）提供静态文件和一个 WebSocket，界面的操作转给 Link，链路数据推给界面。

波形每 16 ms 攒成一批，用二进制帧发：
  u8 类型(1) | u8 波形组 | u8 通道数 | u8 0 | u32 点数 n | u32 车端时间戳 × n | f32 通道值 × n × 通道数
其余消息都是 JSON 文本帧，字段 t 是类型。
"""

import base64
import hashlib
import json
import queue
import struct
import threading
import time
from array import array
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from . import __version__
from . import params
from . import protocol as P
from .link import Link, SerialTransport, UdpTransport, list_ports
from .measure import Measure
from .sim import SimTransport

WEB_DIR = Path(__file__).resolve().parent / "web"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
        ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".ico": "image/x-icon"}
# 测量中会打断它的操作。切「无力」、急停、断开不挡，它们直接中止测量
BLOCKED_WHILE_MEASURING = ("param", "mode", "spin", "reset_default", "wave", "excite", "excite_stop")


class WsClient:
    def __init__(self, sock, rfile) -> None:
        self.sock = sock
        self.rfile = rfile
        self.alive = True
        self._q: "queue.Queue" = queue.Queue(maxsize=1000)
        self._sender = threading.Thread(target=self._send_loop, name="ws-tx", daemon=True)
        self._sender.start()

    def send_json(self, obj: dict) -> None:
        self._put(0x1, json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8"))

    def send_bin(self, data: bytes) -> None:
        self._put(0x2, data)

    def _put(self, op: int, data: bytes) -> None:
        if not self.alive:
            return
        try:
            self._q.put_nowait((op, data))
        except queue.Full:          # 页面卡住收不动了：丢掉这一条，不能拖住链路线程
            pass

    @staticmethod
    def _frame(op: int, data: bytes) -> bytes:
        n = len(data)
        if n < 126:
            head = struct.pack("!BB", 0x80 | op, n)
        elif n < 65536:
            head = struct.pack("!BBH", 0x80 | op, 126, n)
        else:
            head = struct.pack("!BBQ", 0x80 | op, 127, n)
        return head + data

    def _send_loop(self) -> None:
        while self.alive:
            op, data = self._q.get()
            if op is None:
                break
            try:
                self.sock.sendall(self._frame(op, data))
            except OSError:
                self.alive = False

    def _read_exact(self, n: int) -> bytes:
        data = self.rfile.read(n)
        if data is None or len(data) < n:
            raise ConnectionError("WebSocket 断开")
        return data

    def read_loop(self, on_message) -> None:
        try:
            while self.alive:
                b0, b1 = self._read_exact(2)
                op = b0 & 0x0F
                n = b1 & 0x7F
                if n == 126:
                    n = struct.unpack("!H", self._read_exact(2))[0]
                elif n == 127:
                    n = struct.unpack("!Q", self._read_exact(8))[0]
                mask = self._read_exact(4) if b1 & 0x80 else b"\0\0\0\0"
                payload = bytes(b ^ mask[i & 3] for i, b in enumerate(self._read_exact(n)))
                if op == 0x8:
                    self._put(0x8, b"")
                    break
                if op == 0x9:
                    self._put(0xA, payload)
                elif op == 0x1:
                    on_message(self, json.loads(payload.decode("utf-8")))
        except (ConnectionError, OSError, ValueError):
            pass
        finally:
            self.close()

    def close(self) -> None:
        if self.alive:
            self.alive = False
            self._q.put((None, None))


class Guard:
    """振荡保护，规则和 tools/pid_step.py 一样：斜坡走完 100 ms 以后，最近 300 ms 里 60% 以上的时间电流顶限幅，
    或者 800 ms 里转速换向 5 次以上（每次超过 20°/s），就急停。只看云台两个波形组，无力时不用喂。"""

    def __init__(self) -> None:
        self.on = True
        self.armed = True
        self._hist = deque()          # (ts, 顶限幅, 转速符号)
        self._done_since = None       # 斜坡追上指令的时刻

    def reset(self) -> None:
        self._hist.clear()
        self._done_since = None

    def feed(self, ts: int, group: int, v, limit: float):
        if not (self.on and self.armed) or group not in (0, 1) or len(v) < 6:
            return None
        if abs(v[2] - v[0]) < 1e-3:
            if self._done_since is None:
                self._done_since = ts
        else:
            self._done_since = None
            self._hist.clear()
            return None
        rate = v[4]
        self._hist.append((ts, abs(v[5]) >= 0.98 * limit, 1 if rate > 20 else -1 if rate < -20 else 0))
        while self._hist and ts - self._hist[0][0] > 800:
            self._hist.popleft()
        if ts - self._done_since < 100:
            return None
        recent = [h for h in self._hist if ts - h[0] <= 300]
        if len(recent) >= 10:
            sat = sum(1 for h in recent if h[1]) / len(recent)
            if sat >= 0.6:
                return f"电流顶在限幅上 {sat * 100:.0f}%（最近 300 ms）"
        flips, last = 0, 0
        for _, _, s in self._hist:
            if s and last and s != last:
                flips += 1
            if s:
                last = s
        if flips >= 5:
            return f"转速 800 ms 内换向 {flips} 次"
        return None


class Hub:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.clients = []
        self.link = None
        self.port = None
        self.car = {}               # 车端报过的参数值，车端说没有的是 None
        self.last_change = None     # 最近一次改参数：{id, old, new, at}
        self.guard = Guard()
        self.measure = None         # 最近一次「测惯量 / 重力」
        self.measure_msg = None     # 它发给界面的最后一条消息，页面刷新后补给它
        self.config = params.config_values()
        self.ever_client = False
        self.last_seen = time.monotonic()
        self._waves = []
        self._wlock = threading.Lock()
        self._stop = threading.Event()
        threading.Thread(target=self._pump, name="hub-pump", daemon=True).start()

    # ---------------------------------------------------------------- 客户端

    def add(self, c: WsClient) -> None:
        with self.lock:
            self.clients.append(c)
            self.ever_client = True

    def remove(self, c: WsClient) -> None:
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
            self.last_seen = time.monotonic()
            link = None if self.clients else self.link
        if link:        # 页面全关了，没有急停按钮了：云台马上无力，不等程序退出。刷新页面也会走到这里
            self._stop_measure("页面关了")
            link.set_mode(P.MODE_RELAX, auto=True)

    def client_count(self) -> int:
        with self.lock:
            return len(self.clients)

    def broadcast(self, obj: dict) -> None:
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            c.send_json(obj)

    def _state(self) -> dict:
        link = self.link
        return {"t": "state", "connected": link is not None, "port": self.port, "sim": bool(link and link.t.is_sim),
                "mode": link.mode if link else P.MODE_RELAX, "spin": bool(link and link.spin),
                "estop": bool(link and link.estopped), "guard": self.guard.on}

    # ---------------------------------------------------------------- 链路回调（链路线程里调用）

    def on_wave(self, ts, group, values) -> None:
        measure = self.measure
        if measure:
            measure.on_wave(ts, group, values)
        with self._wlock:
            self._waves.append((ts, group, values))

    def on_event(self, ev: dict) -> None:
        t = ev["t"]
        if t == "ack" and str(ev.get("req")).startswith("m:"):      # 测量发的请求
            if self.measure:
                self.measure.on_ack(ev)
            return
        if t == "param" and (ev["value"] is not None or ev["state"] == "missing"):
            self.car[ev["id"]] = ev["value"]
        elif t == "car":            # 使能、小陀螺或急停变了
            self.guard.armed = True
            self.guard.reset()
            self.broadcast(self._state())
            if "text" in ev:
                self.broadcast({"t": "notice", "title": "云台无力", "text": ev["text"]})
            return
        elif t == "link_lost":
            threading.Thread(target=self.disconnect, args=(ev["text"],), daemon=True).start()
            return
        self.broadcast(ev)

    def _pump(self) -> None:
        while not self._stop.wait(0.016):
            with self._wlock:
                batch, self._waves = self._waves, []
            if not batch:
                continue
            self._check_guard(batch)
            run = [batch[0]]
            for item in batch[1:]:
                if item[1] == run[0][1] and len(item[2]) == len(run[0][2]):
                    run.append(item)
                else:
                    self._send_run(run)
                    run = [item]
            self._send_run(run)

    def _send_run(self, run) -> None:
        group, nch = run[0][1], len(run[0][2])
        data = (struct.pack("<BBBBI", 1, group, nch, 0, len(run)) + array("I", [r[0] for r in run]).tobytes()
                + array("f", [x for r in run for x in r[2]]).tobytes())
        with self.lock:
            clients = list(self.clients)
        for c in clients:
            c.send_bin(data)

    def _check_guard(self, batch) -> None:
        link = self.link
        if link is None or link.mode == P.MODE_RELAX:
            return
        limit = self.car.get(0x0301) or self.config.get(0x0301) or 1.0
        for ts, group, v in batch:
            reason = self.guard.feed(ts, group, v, limit)
            if reason:
                self.guard.armed = False
                self._stop_measure("保护急停了")
                link.estop()
                change = self.last_change
                self.broadcast({"t": "guard", "reason": reason, "change": None if change is None else {
                    "id": change["id"], "old": change["old"], "new": change["new"],
                    "ago": round(time.monotonic() - change["at"])}})
                return

    # ---------------------------------------------------------------- 测量

    def measuring(self) -> bool:
        return self.measure is not None and self.measure.running

    def _stop_measure(self, reason: str) -> None:
        """立刻中止，不做收尾：云台马上要无力了"""
        if self.measuring():
            self.measure.cancel(reason, restore=False)

    def _measure_notify(self, msg: dict) -> None:
        self.measure_msg = msg
        self.broadcast(msg)

    # ---------------------------------------------------------------- 界面指令

    def connect(self, port: str, baud: int, group: int, host: str = "", udp_port: int = 0) -> None:
        """打开串口、UDP 或仿真车，port 是串口号、"udp" 或 "sim"；host、udp_port 只给 UDP 用。
        波形、参数不用在这里要：Link 一听到车端的心跳就会去开、去读"""
        self.disconnect()
        self.measure = self.measure_msg = None      # 换了车，上次测的不能往这台上写
        if port == "sim":
            transport, text = SimTransport(), "已连接离线仿真车"
        elif port == "udp":
            transport = UdpTransport(host, udp_port)
            text = f"已连接树莓派 {transport.name}，等主控回应"
        else:
            transport, text = SerialTransport(port, baud), f"已打开 {port}（{baud}），等发射端 ESP32 的链路状态"
        with self.lock:
            self.port = port
            self.car = {}
            self.guard.armed = True
            self.guard.reset()
            self.link = Link(transport, self.on_wave, self.on_event, [p.pid for p in params.PARAMS], group)
        self.broadcast(self._state())
        self.broadcast({"t": "log", "level": "info", "text": text})

    def disconnect(self, reason: str = "") -> None:
        with self.lock:
            link, self.link, self.port = self.link, None, None
        if link is None:
            return
        self._stop_measure("连接断了")
        if self.measure:
            self.measure.join()
        link.close()
        self.broadcast(self._state())
        self.broadcast({"t": "log", "level": "warn" if reason else "info", "text": reason or "已断开"})

    def handle(self, client: WsClient, m: dict) -> None:
        t = m.get("t")
        link = self.link
        try:
            if t == "hello":
                self.config = params.config_values()
                client.send_json(dict(params.describe(), t="hello", version=__version__))
                client.send_json(self._state())
                if link:            # 页面刷新过：已经读到的参数补给它
                    for pid, value in list(self.car.items()):
                        client.send_json({"t": "param", "id": pid, "value": value,
                                          "state": "missing" if value is None else "value"})
                client.send_json({"t": "ports", "list": list_ports()})
                if self.measure_msg:
                    client.send_json(self.measure_msg)
            elif t == "ports":
                client.send_json({"t": "ports", "list": list_ports()})
            elif t == "connect":
                self.connect(m["port"], int(m.get("baud", 921600)), int(m.get("group", 0)),
                             str(m.get("host", "")), int(m.get("udpPort", 0)))
            elif t == "disconnect":
                self.disconnect()
            elif t == "defines":
                entries, _ = params.read_config()
                lines = []
                for item in m["items"]:
                    meta = params.PARAMS_BY_ID[item["id"]]
                    if meta.macro in entries:
                        lines.append((entries[meta.macro].file, params.define_line(entries[meta.macro], item["value"])))
                text = "\n\n".join(f"/* {f} */\n" + "\n".join(l for ff, l in lines if ff == f)
                                   for f in dict.fromkeys(f for f, _ in lines))
                client.send_json({"t": "defines", "text": text})
            elif t == "guard":
                self.guard.on = bool(m["on"])
                self.broadcast(self._state())
            elif link is None:
                client.send_json({"t": "log", "level": "warn", "text": "还没连接"})
            elif t == "measure":
                if not self.measuring():
                    self.measure = Measure(link, self.car, m["axes"], self._measure_notify)
                    self.measure.start()
            elif t == "measure_cancel":
                if self.measuring():
                    self.measure.cancel("已取消")
            elif self.measuring() and t in BLOCKED_WHILE_MEASURING and not (t == "mode" and int(m["mode"]) == P.MODE_RELAX):
                if t == "excite_stop":
                    self.measure.cancel("按了停止")
                elif t == "param":
                    client.send_json({"t": "param", "id": int(m["id"]), "value": None, "state": "fail",
                                      "reason": "正在测量，先取消"})
                else:
                    client.send_json({"t": "log", "level": "warn", "text": "正在测量，先点「取消」"})
            elif t == "param":
                pid, value = int(m["id"]), float(m["value"])
                self.last_change = {"id": pid, "old": self.car.get(pid), "new": value, "at": time.monotonic()}
                link.param_set(pid, value)
            elif t == "get_all":
                link.get_all()
            elif t == "mode":
                if int(m["mode"]) == P.MODE_RELAX:
                    self._stop_measure("切了无力")
                link.set_mode(int(m["mode"]))
            elif t == "spin":
                link.set_spin(bool(m["on"]))
            elif t == "reset_default":
                link.sys_ctrl(P.SYS_RESET_DEFAULT, 0, "reset_default", m.get("req"))
            elif t == "wave":
                self.guard.reset()
                link.wave_start(int(m["group"]))
            elif t == "excite":
                self.guard.reset()
                link.excite(int(m["axis"]), int(m["kind"]), float(m["amp"]), float(m["freq"]), int(m["dur"]),
                            m.get("req"))
            elif t == "excite_stop":
                link.excite(int(m["axis"]), P.EXCITE_STOP, 0.0, 0.0, 0, m.get("req"))
            elif t == "estop":
                if not m.get("release"):
                    self._stop_measure("急停了")
                link.estop(release=bool(m.get("release")))
        except Exception as exc:
            client.send_json({"t": "error", "text": f"{t}：{exc}"})

    def close(self) -> None:
        self._stop.set()
        self.disconnect()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args) -> None:
        pass

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        hub: Hub = self.server.hub
        if path == "/ws" and self.headers.get("Upgrade", "").lower() == "websocket":
            key = self.headers.get("Sec-WebSocket-Key", "")
            accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
            self.send_response(101, "Switching Protocols")
            self.send_header("Upgrade", "websocket")
            self.send_header("Connection", "Upgrade")
            self.send_header("Sec-WebSocket-Accept", accept)
            self.end_headers()
            client = WsClient(self.connection, self.rfile)
            hub.add(client)
            try:
                client.read_loop(hub.handle)
            finally:
                hub.remove(client)
                self.close_connection = True
            return
        file = (WEB_DIR / ("index.html" if path == "/" else path.lstrip("/"))).resolve()
        if WEB_DIR not in file.parents or not file.is_file():
            self.send_error(404)
            return
        body = file.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", MIME.get(file.suffix, "application/octet-stream"))
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


def start(port: int = 8765):
    """起服务，返回 (server, hub, url)。端口被占了就随便找一个空的"""
    try:
        srv = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    except OSError:
        srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    srv.daemon_threads = True
    srv.hub = Hub()
    threading.Thread(target=srv.serve_forever, name="http", daemon=True).start()
    return srv, srv.hub, f"http://127.0.0.1:{srv.server_address[1]}/"
