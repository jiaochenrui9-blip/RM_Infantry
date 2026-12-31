# -*- coding: utf-8 -*-
"""
「测惯量 / 重力」的测试：辨识算法对旧录波，整套流程对仿真车（经 Hub，和界面走同一套消息）。
接 C 板真代码的那一遍在 test_firmware.py。在任意目录运行：python tests/test_measure.py
"""

import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]

from test_tuner import wait_until  # noqa: E402
from tuner import identify, measure, protocol as P, server, sim  # noqa: E402

LOGS = HERE.parents[2] / "Gimbal" / "Gimbal_test_JM" / "logs" / "rm_tuner"


def hanging_pitch():
    """pitch 垂在软限位下面：静摩擦扛得住重力，无力时停在 −15°"""
    return sim.TwoMass(jm=0.003, jl=0.006, f_res=15.0, zeta=0.03, static=0.47 * sim.KT, coulomb=0.33 * sim.KT,
                       gravity=0.43 * sim.KT, q0_deg=-15.0, stops_deg=(-17.0, 5.7))


class Page:
    """假的界面：收 Hub 发的消息"""

    def __init__(self) -> None:
        self.msgs = []

    def send_json(self, m) -> None:
        self.msgs.append(m)

    def send_bin(self, data) -> None:
        pass


class Rig:
    """Hub 接一台车（仿真车，或者编到电脑上的真固件）"""

    def __init__(self, case, car) -> None:
        self.car, self.page, self.case = car, Page(), case
        self.hub = server.Hub()
        case.addCleanup(self.hub.close)
        self.hub.add(self.page)
        with mock.patch.object(server, "SimTransport", lambda: sim.SimTransport(car)):
            self.send(t="connect", port="sim", group=0)
        case.assertTrue(wait_until(lambda: None not in (self.hub.car.get(0x020A), self.hub.car.get(0x020B)), 5.0))
        self.excites = []                   # 发过的激励 (对象, 波形, 幅值, 当时的模式)
        real = self.hub.link.excite

        def spy(axis, kind, amp, freq, dur, req=None):
            self.excites.append((axis, kind, amp, self.hub.link.mode))
            real(axis, kind, amp, freq, dur, req)

        self.hub.link.excite = spy

    def send(self, **m) -> None:
        self.hub.handle(self.page, m)

    def messages(self, t):
        return [m for m in list(self.page.msgs) if m["t"] == t]

    def wait_text(self, text, timeout=30.0) -> None:
        self.case.assertTrue(wait_until(lambda: any(text in m["text"] for m in self.messages("measure")), timeout),
                             self.messages("measure")[-1:])

    def done(self, timeout=60.0) -> dict:
        """等测量结束，返回最后一条消息"""
        last = lambda: (self.messages("measure") or [{"state": "running"}])[-1]     # noqa: E731
        self.case.assertTrue(wait_until(lambda: last()["state"] != "running", timeout), last())
        return last()


class MeasureCase(unittest.TestCase):
    """波形存到临时目录；方波缩短到两个周期"""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.saved = Path(tmp.name)
        for name, value in (("SAVE_DIR", self.saved), ("SQUARE_MS", 8000)):
            patch = mock.patch.object(measure, name, value)
            patch.start()
            self.addCleanup(patch.stop)


class TestRecordings(unittest.TestCase):
    # 文件名里的时间、轴、J 的范围、pitch 的重力
    CASES = [("Yaw-20261223-181926", "yaw", (0.023, 0.024), None),
             ("Yaw-20261224-112853", "yaw", (0.023, 0.024), None),
             ("Yaw-20261225-145902", "yaw", (0.034, 0.036), None),
             ("Yaw-20261225-154534", "yaw", (0.034, 0.036), None),
             ("Pitch-20261222-194057", "pitch", (0.009, 0.009), 0.46),
             ("Pitch-20261223-182816", "pitch", (0.008, 0.008), 0.21),
             ("Pitch-20261231-122508", "pitch", (0.010, 0.010), 0.45)]

    def test_known_results(self):
        """车上录的方波，算出来的 J、重力和核对过的数一致（J 差不到 0.0005，重力差不到 0.006 A）"""
        for stem, axis, (lo, hi), gravity in self.CASES:
            with self.subTest(stem):
                files = sorted(LOGS.glob(f"*{stem}.csv*"))
                if not files:
                    self.skipTest(f"没有录波 {stem}")
                r = identify.identify(identify.load_csv(files[0]), axis)
                self.assertTrue(lo - 0.0005 <= r["J"] <= hi + 0.0005, r["J"])
                if gravity is not None:
                    self.assertAlmostEqual(r["gravity"], gravity, delta=0.006)
                self.assertEqual(measure.suspect(r), "")


class TestMeasureSim(MeasureCase):
    def rig(self):
        car = sim.SimCar()
        car.plants = (car.plants[0], hanging_pitch())
        return Rig(self, car)

    def test_full_run(self):
        """pitch 垂在软限位下面，两个轴一起测：挪到中间打方波，测完挪回去、回到无力"""
        rig = self.rig()
        rig.send(t="measure", axes=["yaw", "pitch"])
        rig.wait_text("挪到行程中间")
        rig.send(t="param", id=0x0205, value=0.6)           # 测量中挡住会打断它的操作
        self.assertEqual(rig.messages("param")[-1]["state"], "fail")
        rig.send(t="mode", mode=P.MODE_IMU)
        self.assertIn("取消", rig.messages("log")[-1]["text"])
        m = rig.done()
        self.assertEqual(m["state"], "done", m["text"])

        yaw, pitch = m["results"]["yaw"], m["results"]["pitch"]
        self.assertAlmostEqual(yaw["J"], 0.034, delta=0.002)            # 仿真车两个惯量之和
        self.assertAlmostEqual(yaw["friction"], 0.49, delta=0.05)
        self.assertAlmostEqual(pitch["gravity"], 0.43, delta=0.04)
        self.assertAlmostEqual(pitch["J"], 0.0098, delta=0.001)         # 15 Hz 弹性让它比 0.009 高一点
        self.assertEqual((yaw["warn"], pitch["warn"]), ("", ""))

        stop, step, square = P.EXCITE_STOP, P.EXCITE_STEP, P.EXCITE_SQUARE
        self.assertEqual([e[:2] for e in rig.excites],
                         [(0, stop), (1, step), (1, square), (0, square), (0, stop), (1, step)])
        self.assertEqual([e[3] for e in rig.excites if e[1] == square], [P.MODE_ENCODER, P.MODE_IMU])
        self.assertAlmostEqual(rig.excites[1][2], -5.6 + 13.9, delta=0.2)   # 从下限挪到中间
        self.assertAlmostEqual(rig.excites[-1][2], -13.8 + 5.6, delta=1.0)  # 挪回下限上面一点
        self.assertEqual(rig.car.gimbal_mode, P.MODE_RELAX)

        self.assertEqual([Path(f).parent for f in m["files"]], [self.saved] * 2)
        again = identify.identify(identify.load_csv(m["files"][1]), "yaw")
        self.assertAlmostEqual(again["J"], yaw["J"], places=5)
        rig.send(t="param", id=0x0107, value=0.034)
        self.assertTrue(wait_until(lambda: any(p["id"] == 0x0107 and p["state"] == "ok"
                                               for p in rig.messages("param"))))

    def test_cancel_puts_back(self):
        """开始时在编码器模式：录到一半取消，pitch 挪回原来的停住角，还是编码器模式"""
        rig = self.rig()
        rig.send(t="mode", mode=P.MODE_ENCODER)
        self.assertTrue(wait_until(lambda: rig.car.gimbal_mode == P.MODE_ENCODER))
        time.sleep(0.3)
        rig.send(t="measure", axes=["pitch"])
        rig.wait_text("录 pitch")
        rig.send(t="measure_cancel")
        m = rig.done(10.0)
        self.assertEqual((m["state"], m["text"]), ("failed", "已取消"))
        self.assertEqual(rig.car.gimbal_mode, P.MODE_ENCODER)
        self.assertAlmostEqual(rig.car.hold[1], -13.8, delta=0.6)

    def test_cancel_yaw_stops_first(self):
        """只测 yaw，甩到一半取消：转回停住角、停稳了才换回编码器模式，还在转就换会猛甩一下"""
        rig = self.rig()
        rig.send(t="mode", mode=P.MODE_ENCODER)
        self.assertTrue(wait_until(lambda: rig.car.gimbal_mode == P.MODE_ENCODER))
        time.sleep(0.3)
        rig.send(t="measure", axes=["yaw"])
        rig.wait_text("录 yaw")
        time.sleep(0.3)
        rates, real = [], rig.hub.link.set_mode

        def spy(mode, *args, **kw):
            rates.append(abs(rig.car.plants[0].wl * sim.R2D))
            real(mode, *args, **kw)

        rig.hub.link.set_mode = spy
        rig.send(t="measure_cancel")
        rig.done(8.0)
        self.assertEqual(rig.car.gimbal_mode, P.MODE_ENCODER)
        self.assertLess(max(rates), 5.0)

    def test_back_to_imu_mode(self):
        """开始时在 IMU 模式，两个轴都测：最后一个轴也是 IMU 模式，pitch 挪回去以后停住角照样重新锁住"""
        rig = self.rig()
        rig.send(t="mode", mode=P.MODE_IMU)
        self.assertTrue(wait_until(lambda: rig.car.gimbal_mode == P.MODE_IMU))
        time.sleep(0.3)
        rig.send(t="measure", axes=["pitch", "yaw"])
        rig.wait_text("录 yaw")
        rig.send(t="measure_cancel")
        rig.done(12.0)
        self.assertEqual(rig.car.gimbal_mode, P.MODE_IMU)
        self.assertAlmostEqual(rig.car.hold[1], -13.8, delta=0.6)

    def test_estop_and_relax_abort(self):
        """急停、点「无力」、页面关了：马上中止，之后什么都不再发"""
        for what in ("estop", "relax", "close"):
            with self.subTest(what):
                rig = self.rig()
                rig.send(t="measure", axes=["pitch", "yaw"])
                rig.wait_text("录 pitch")
                sent = len(rig.excites)
                if what == "estop":
                    rig.send(t="estop")
                elif what == "relax":
                    rig.send(t="mode", mode=P.MODE_RELAX)
                else:
                    rig.hub.remove(rig.page)
                self.assertTrue(wait_until(lambda: not rig.hub.measuring(), 3.0))
                self.assertTrue(wait_until(lambda: rig.car.gimbal_mode == P.MODE_RELAX))
                time.sleep(0.5)
                self.assertEqual(len(rig.excites), sent)
                if what != "close":             # 页面关了就没人收了
                    m = rig.done(1.0)
                    self.assertEqual(m["state"], "failed")
                    self.assertEqual(m["results"], {})


if __name__ == "__main__":
    unittest.main(verbosity=2)
