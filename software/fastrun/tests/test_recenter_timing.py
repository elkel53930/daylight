"""recenter の待ち時間短縮(停止確認・カメラ解放・測定の再利用)のテスト。"""
import math
import sys
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import camera_align  # noqa: E402
import liner_center  # noqa: E402
import recenter  # noqa: E402
from geometry import Direction  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 0.0

    def perf_counter(self):
        return self.t

    def sleep(self, s):
        self.t += s


class Link:
    """rate(t) の角速度[rad/s]を返す mob の代わり。None は応答なし。"""

    def __init__(self, clock, rate):
        self.clock, self.rate, self.sent = clock, rate, []

    def send(self, s):
        self.sent.append(s)

    def stop(self):
        self.sent.append("STOP")

    def wait_for(self, *_a, **_k):
        return "DONE"

    def read_sen(self, timeout_s=0.5):
        self.clock.t += 0.01
        w = self.rate(self.clock.t)
        return None if w is None else {"gyro_z": w, "odo_ang": 0.0}


class TestWaitTurnSettled(unittest.TestCase):
    def wait(self, rate, delta_deg=90, max_s=1.4):
        clock = Clock()
        with mock.patch.object(recenter, "time", clock):
            ok = recenter._wait_turn_settled(Link(clock, rate), math.radians(delta_deg), max_s)
        return ok, clock.t

    def test_profile_time(self):
        self.assertAlmostEqual(recenter.turn_profile_s(math.radians(90)), 0.56, 2)
        self.assertAlmostEqual(recenter.turn_profile_s(-math.pi), 0.815, 2)

    def test_returns_soon_after_stopping(self):
        ok, t = self.wait(lambda t: 2.0 if t < 0.6 else 0.0)
        self.assertTrue(ok)
        self.assertTrue(0.68 <= t < 0.8, t)

    def test_not_fooled_by_zero_crossing(self):
        ok, t = self.wait(lambda t: 0.0 if t < 0.62 else (0.2 if t < 0.8 else 0.0))
        self.assertTrue(ok)
        self.assertGreaterEqual(t, 0.88)

    def test_times_out_when_moving_or_no_reply(self):
        for rate in (lambda t: 1.0, lambda t: None):
            ok, t = self.wait(rate)
            self.assertFalse(ok)
            self.assertTrue(1.4 <= t < 1.5, t)


def wall(yaw, offset):
    return recenter.WallMeasure(90 - offset, yaw, offset, 841.5, 0.3, 4, True)


class TestCenterAxis(unittest.TestCase):
    def run_it(self, *measures):
        link = Link(Clock(), lambda t: 0.0)
        with mock.patch.object(recenter, "turn_to"), \
             mock.patch.object(recenter, "_hold_turn",
                               side_effect=lambda l, d, **k: l.send(f"TURN,{d:.4f}")), \
             mock.patch.object(liner_center.time, "sleep"), \
             mock.patch.object(recenter, "measure_wall", side_effect=measures) as m:
            r = liner_center.center_axis(link, None, Direction.N)
        return r, link.sent, m.call_count

    def test_reuses_measurement_when_not_turned(self):
        r, sent, n = self.run_it(wall(0.3, 9.7))
        self.assertEqual((r.ok, n), (True, 1))
        self.assertEqual(sent, ["STOP", "SANG,0.00000", "JOGBACK,9.7"])

    def test_measures_again_after_turn(self):
        r, sent, n = self.run_it(wall(2.0, 9.7), wall(0.1, -6.0))
        self.assertEqual((r.offset_mm, n), (-6.0, 2))
        self.assertEqual(sent, ["TURN,-0.0349", "STOP", "SANG,0.00000", "JOGFWD,6.0"])


class TestCameraRelease(unittest.TestCase):
    def open(self, cam, **kw):
        with mock.patch.dict(sys.modules, {"picamera2": mock.Mock(Picamera2=lambda: cam)}):
            return camera_align.OnboardCamera(move_servo=False, **kw)

    def test_close_releases_device(self):
        cam = mock.Mock()
        cam.capture_metadata.return_value = {"ExposureTime": 30000, "AnalogueGain": 1.2}
        with self.open(cam):
            self.assertEqual(cam.capture_metadata.call_count, 3)
        cam.close.assert_called_once()

    def test_failed_start_releases_device(self):
        cam = mock.Mock()
        cam.start.side_effect = RuntimeError
        with self.assertRaises(RuntimeError):
            self.open(cam)
        cam.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
