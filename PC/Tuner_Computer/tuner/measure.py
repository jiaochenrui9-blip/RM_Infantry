# -*- coding: utf-8 -*-
"""
“测惯量 / 重力”的流程：使能云台，给 pitch、yaw 各发一段固定的方波、录波，用 identify.py 算出 J、重力、摩擦。

yaw 在平时用的 IMU 模式下测，真车上和编码器模式只差 3%（0.0348、0.0359）。
pitch 两个模式是同一个环，用编码器模式，不用等 IMU 升温、标定。

pitch 无力时垂在下限附近，使能后停在下限上，±4° 的方波过不了软限位检查。固件只在换模式时按当前角锁住停住角，
所以先发一个阶跃走到行程中间，再换一下模式重新锁住。测完挪回原处，模式换回开始时的。
"""

import statistics
import threading
import time
from datetime import datetime
from pathlib import Path

from . import identify, params
from . import protocol as P

AXES = {"pitch": 1, "yaw": 0}          # 轴 → 激励对象 / 波形组编号；按这个顺序测
MODES = {"pitch": P.MODE_ENCODER, "yaw": P.MODE_IMU}
AMP_DEG = {"yaw": 80.0, "pitch": 4.0}
FREQ_HZ = 0.25
SQUARE_MS = 16000
TAIL_MS = 1000                         # 方波停了以后等这么久：yaw 从 80° 转回停住角要 0.5 s，还在转就换模式会猛甩一下
STEP_MS = 5000                         # 挪 pitch 的阶跃时长，走到了就换模式，不等它结束
SETTLE_MS = 1500                       # 挪 pitch 时等它停稳
MARGIN_DEG = 0.1                       # 方波、阶跃的两端离软限位至少这么远
MIN_RECEIVED = 0.7                     # 录波收到的点不到这个比例就中止
MAX_HALF_J = 0.15                      # 前后两半的 J 相对差超过它，或重力差超过下面的值，数据不干净
MAX_HALF_GRAVITY_A = 0.05
SAVE_DIR = Path.home() / "Downloads" / "rm-tuner-测量"    # 每次录的原始波形存这里
PITCH_MIN, PITCH_MAX = 0x020A, 0x020B


class Abort(Exception):
    def __init__(self, reason: str, restore: bool = True) -> None:
        super().__init__(reason)
        self.restore = restore          # False：云台已经无力或链路没了，不再发任何指令


def suspect(result: dict) -> str:
    """这次的数靠不靠得住 -> 说明；靠得住是空串"""
    if result["J"] <= 0.0:
        return "算出来的 J 不是正数"
    if result["halves"] is None:
        return "有一半数据算不出来"
    a, b = result["halves"]
    if abs(a["J"] - b["J"]) > MAX_HALF_J * result["J"]:
        return f"前后两半的 J 差得多（{a['J']:.4f} / {b['J']:.4f}）：云台被挡、被扶过？"
    if "gravity" in result and abs(a["gravity"] - b["gravity"]) > MAX_HALF_GRAVITY_A:
        return f"前后两半的重力差得多（{a['gravity']:.3f} / {b['gravity']:.3f} A）：云台被挡、被扶过？"
    return ""


class Measure:
    def __init__(self, link, car: dict, axes, notify) -> None:
        """link：当前的 Link；car：读到的车上参数 {ID: 值}；axes：要测的轴；
        notify(dict)：进度和结果（发给界面的 "measure" 消息）"""
        self.link, self.car, self.notify = link, car, notify
        self.axes = [a for a in AXES if a in axes]
        self.running = False
        self._thread = None
        self._lock = threading.Lock()
        self._cancel = None            # (原因, 要不要收尾)
        self._restoring = False
        self._latest = None            # 最近一个波形点 (车端时间, 组, 通道值)
        self._latest_at = 0.0
        self._group = None
        self._rows = None              # 录波中：[(车端时间, 8 个通道)]
        self._expect = None            # 确认过的模式，车端自己退回无力就中止
        self._pitch_moved = False
        self._acks = {}
        self._reqs = 0
        self._t0 = 0.0

    def start(self) -> None:
        self.running = True
        self._t0 = time.monotonic()
        self._thread = threading.Thread(target=self._run, name="measure", daemon=True)
        self._thread.start()

    def join(self) -> None:
        if self._thread:
            self._thread.join(timeout=1.0)

    def cancel(self, reason: str, restore: bool = True) -> None:
        """返回以后这边不会再发使能和激励（restore 时收尾除外）"""
        with self._lock:
            if self._cancel is None or not restore:
                self._cancel = (reason, restore)

    # ---------------------------------------------------------------- 链路线程里调

    def on_wave(self, ts, group, values) -> None:
        self._latest, self._latest_at = (ts, group, values), time.monotonic()
        rows = self._rows
        if rows is not None and group == self._group:
            rows.append((ts, *values))

    def on_ack(self, ev: dict) -> None:
        self._acks[ev["req"]] = ev

    # ---------------------------------------------------------------- 等、发

    def _check(self) -> None:
        if self.link.closed:
            raise Abort("连接断了", restore=False)
        if self.link.estopped:
            raise Abort("急停了", restore=False)
        if self._expect in (P.MODE_ENCODER, P.MODE_IMU) and self.link.mode == P.MODE_RELAX:
            raise Abort("云台退回无力了（电机掉线、心跳断过、RM-Link 在控制？）", restore=False)
        cancel = self._cancel
        if cancel and not (self._restoring and cancel[1]):
            raise Abort(cancel[0], restore=cancel[1])

    def _wait(self, ready, timeout: float, reason: str):
        end = time.monotonic() + timeout
        while True:
            self._check()
            got = ready()
            if got:
                return got
            if time.monotonic() > end:
                raise Abort(reason)
            time.sleep(0.005)

    def _advance(self, ms: int) -> None:
        """等波形按车端时间走过 ms"""
        t0 = self._latest[0]
        self._wait(lambda: self._latest[0] - t0 >= ms, ms / 1000.0 + 2.0, "波形停了")

    def _pause(self, ms: int) -> None:
        """按电脑的钟等，波形断了也照走"""
        end = time.monotonic() + ms / 1000.0
        self._wait(lambda: time.monotonic() >= end, ms / 1000.0 + 1.0, "")

    def _send(self, send) -> None:
        with self._lock:                # 和 cancel 排队
            self._check()
            send()

    def _request(self, send) -> dict:
        """发一个要应答的请求，返回应答"""
        self._reqs += 1
        req = f"m:{self._reqs}"         # "m:" 开头的应答 Hub 只交给这里
        self._send(lambda: send(req))
        return self._wait(lambda: self._acks.pop(req, None), 2.0, "车端没回应")

    def _mode(self, mode: int, must: bool = True) -> bool:
        self._expect = None
        ack = self._request(lambda req: self.link.set_mode(mode, req))
        if ack["ok"]:
            self._expect = mode
        elif must:
            raise Abort(f"切模式没成功：{ack['reason']}")
        return ack["ok"]

    def _excite(self, axis: int, kind: int, amp: float = 0.0, freq: float = 0.0, dur: int = 0) -> None:
        ack = self._request(lambda req: self.link.excite(axis, kind, amp, freq, dur, req))
        if not ack["ok"]:
            raise Abort(f"车端没执行激励：{ack['reason']}")

    def _set_group(self, group: int) -> None:
        self._latest, self._group = None, group
        self._send(lambda: self.link.wave_start(group))
        self._wait(lambda: self._latest and self._latest[1] == group, 2.0, "收不到波形")

    def _status(self, text: str, frac: float) -> None:
        self.notify({"t": "measure", "state": "running", "text": text, "frac": round(frac, 3),
                     "group": self._group, "axes": self.axes})

    # ---------------------------------------------------------------- pitch 挪位

    def _step_pitch(self, hold: float, target: float) -> None:
        """从停住角 hold 走到 target（固件对阶跃只查终点在不在软限位里）"""
        self._excite(AXES["pitch"], P.EXCITE_STEP, target - hold, 0.0, STEP_MS)
        self._advance(SETTLE_MS)

    def _relatch(self, mode: int) -> None:
        """换一下模式再换到 mode，固件按当前角重新锁住停住角（激励一起清掉）"""
        other = P.MODE_ENCODER if mode == P.MODE_IMU else P.MODE_IMU
        if not self._mode(other, must=False):           # IMU 还在升温、标定时经过无力换
            self._mode(P.MODE_RELAX)
        self._mode(mode)

    def _place_pitch(self, done: float) -> None:
        """停住角放到能打 ±AMP 的地方"""
        lo, hi = self.car[PITCH_MIN], self.car[PITCH_MAX]
        amp = AMP_DEG["pitch"] + MARGIN_DEG
        if hi - lo < 2 * amp:
            raise Abort(f"pitch 软限位 {lo:.1f}° ~ {hi:.1f}° 之间走不开 ±{AMP_DEG['pitch']:g}°")
        self._set_group(AXES["pitch"])
        self._advance(200)
        hold = self._latest[2][0]
        if lo + amp <= hold <= hi - amp:
            return
        self._status("pitch 挪到行程中间", done)
        self._pitch_moved = True
        self._step_pitch(hold, 0.5 * (lo + hi))
        self._relatch(P.MODE_ENCODER)
        self._advance(300)
        hold = self._latest[2][0]
        if not lo + amp <= hold <= hi - amp:
            raise Abort(f"pitch 挪不到位，停在 {hold:.1f}°")

    # ---------------------------------------------------------------- 流程

    def _record(self, axis: str, index: int, results: dict, files: list) -> None:
        group = AXES[axis]
        self._set_group(group)
        self._advance(200)
        rows = self._rows = []
        self._excite(group, P.EXCITE_SQUARE, AMP_DEG[axis], FREQ_HZ, SQUARE_MS)
        t0 = self._latest[0]
        shown = 0.0

        def finished():
            nonlocal shown
            elapsed = self._latest[0] - t0
            if time.monotonic() - self._latest_at > 1.5:
                raise Abort("波形停了")
            if time.monotonic() - shown >= 0.5:
                shown = time.monotonic()
                self._status(f"录 {axis}：±{AMP_DEG[axis]:g}° 方波", (index + min(1.0, elapsed / SQUARE_MS)) / len(self.axes))
            return elapsed >= SQUARE_MS + TAIL_MS

        self._wait(finished, SQUARE_MS / 1000.0 + 5.0, "波形停了")
        self._rows = None
        files.append(self._save(rows, group))
        period = statistics.median(b[0] - a[0] for a, b in zip(rows, rows[1:]))
        received = len(rows) / ((rows[-1][0] - rows[0][0]) / period + 1)
        if received < MIN_RECEIVED:
            raise Abort(f"丢帧太多，只收到 {received:.0%}：桥端放近些，或者走 USB")
        try:
            result = identify.identify(rows, axis)
            results[axis] = dict(result, warn=suspect(result))
        except ValueError as exc:
            results[axis] = {"error": str(exc)}

    @staticmethod
    def _save(rows, group: int) -> str:
        """和示波器「导出 CSV」一样的格式 -> 路径，存不下来返回原因"""
        meta = params.WAVE_GROUPS[group]
        head = "车端时间(ms)," + ",".join(f"{name}({unit})" if unit else name for name, unit in meta["ch"])
        path = SAVE_DIR / f"rm-tuner-{meta['name']}-{datetime.now():%Y%m%d-%H%M%S}.csv"
        try:
            SAVE_DIR.mkdir(parents=True, exist_ok=True)
            with open(path, "w", encoding="utf-8-sig", newline="") as f:
                f.write("\r\n".join([head] + [",".join(map(str, row)) for row in rows]))
        except OSError as exc:
            return f"没存下来：{exc}"
        return str(path)

    def _restore(self, start_mode: int, home: float) -> None:
        """停激励，挪过的 pitch 挪回 home，模式换回 start_mode"""
        self._restoring = True
        self._rows = None
        if self.link.mode == P.MODE_RELAX:
            return
        self._excite(AXES["yaw"], P.EXCITE_STOP)
        self._pause(TAIL_MS)
        if self._pitch_moved:
            self._set_group(AXES["pitch"])
            self._advance(200)
            hold = self._latest[2][0]                       # 换到 yaw 时换过模式，停住角跟着变过
            target = min(max(home, self.car[PITCH_MIN] + MARGIN_DEG), self.car[PITCH_MAX] - MARGIN_DEG)
            if abs(target - hold) > 0.3:
                self._step_pitch(hold, target)
                if start_mode != P.MODE_RELAX:
                    self._relatch(start_mode)
                    return
        self._mode(start_mode)

    def _ready(self) -> None:
        if not self.link.snapshot()["car_alive"]:
            raise Abort("主控没回应", restore=False)
        if self.link.estopped:
            raise Abort("急停中，先解除急停", restore=False)
        if self.link.spin:
            raise Abort("小陀螺开着，先停掉", restore=False)
        if "pitch" in self.axes and None in (self.car.get(PITCH_MIN), self.car.get(PITCH_MAX)):
            raise Abort("pitch 的软限位还没读到，点「读取全部」后再测", restore=False)

    def _run(self) -> None:
        results, files, error = {}, [], ""
        start_mode = home = None
        try:
            self._ready()
            start_mode = self.link.mode
            self._status("准备", 0.0)
            self._excite(AXES["yaw"], P.EXCITE_STOP)
            self._set_group(AXES["pitch"])
            self._advance(200 if start_mode == P.MODE_RELAX else TAIL_MS)
            home = self._latest[2][0]       # pitch 的通道 0：无力时是编码器角，使能时是停住角
            for i, axis in enumerate(self.axes):
                self._mode(MODES[axis])
                self._advance(300)
                if axis == "pitch":
                    self._place_pitch(i / len(self.axes))
                self._record(axis, i, results, files)
        except Abort as exc:
            error = str(exc)
            if not exc.restore:
                start_mode = None
        except Exception as exc:            # 界面不能停在“测量中”
            error = f"出错了：{exc!r}"
        if start_mode is not None and home is not None:
            try:
                self._status("收尾", 1.0)
                self._restore(start_mode, home)
            except Exception as exc:
                error = error or f"收尾没做完：{exc}"
        self._rows = None
        self.running = False
        self.notify({"t": "measure", "state": "failed" if error else "done", "text": error, "axes": self.axes,
                     "results": results, "files": files, "elapsed": round(time.monotonic() - self._t0),
                     "at": time.strftime("%H:%M")})
