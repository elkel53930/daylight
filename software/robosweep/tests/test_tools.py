"""tools/ のテスト（mob・Eiffel はフェイク）。"""

import contextlib
import io
import json
import math
import sys
import tempfile
import types
import unittest
from datetime import datetime
from pathlib import Path
from unittest import mock

_ROBOSWEEP = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROBOSWEEP / "sim"))
sys.path.insert(0, str(_ROBOSWEEP / "tools"))
sys.path.insert(0, str(_ROBOSWEEP))

import eiffel_check
import gyro_drift
import pget_dump
import session_log
from config import RobosweepConfig
from errors import MobileBaseError
from wall_detector import SensorFrame


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, s):
        self.now += s


class DriftingBase:
    """既知の角速度で odo_ang が流れる mob。GCAL で after へ変わる。"""

    def __init__(self, clock, before_dps, after_dps):
        self.clock, self.dps, self.after = clock, before_dps, after_dps
        self.ang, self.t = 0.0, 0.0
        self.drop_every = 0
        self.calls = 0

    def read_sensors(self):
        self.calls += 1
        self.ang += math.radians(self.dps) * (self.clock.now - self.t)
        self.t = self.clock.now
        if self.drop_every and self.calls % self.drop_every == 0:
            return None
        # 実機の SEN と同じ小数2桁
        return SensorFrame(0.0, 7.4, 0, 0, 0, 0, 0, 0, 0.0, round(self.ang, 2), 0, False)


class TestGyroDrift(unittest.TestCase):
    def measure(self, dps, duration=60.0, drop_every=0):
        clock = FakeClock()
        base = DriftingBase(clock, dps, dps)
        base.drop_every = drop_every
        samples = gyro_drift.collect(base, duration, 0.1, clock=clock, sleep=clock.sleep)
        return gyro_drift.estimate_drift(samples)

    def test_slope_recovered_through_quantization(self):
        for dps in (-0.5, 0.05, 1.2):
            e = self.measure(dps)
            self.assertAlmostEqual(e.slope_dps, dps, delta=e.resolution_dps)
            self.assertTrue(e.significant)

    def test_missing_responses_do_not_bias_slope(self):
        e = self.measure(0.5, drop_every=3)
        self.assertAlmostEqual(e.slope_dps, 0.5, delta=e.resolution_dps)

    def test_still_robot_is_not_significant(self):
        self.assertFalse(self.measure(0.0).significant)

    def test_too_few_samples_rejected(self):
        with self.assertRaises(ValueError):
            gyro_drift.estimate_drift([(0.0, 0.0), (1.0, 0.0)])

    def test_verdicts(self):
        big, half, small = self.measure(1.0), self.measure(0.3), self.measure(0.0)
        self.assertIn("効いている", gyro_drift.compare(big, small))
        self.assertIn("旧ファーム", gyro_drift.compare(big, big))
        self.assertIn("残っている", gyro_drift.compare(big, half))
        self.assertIn("判別できない", gyro_drift.compare(small, small))
        self.assertIn("動いた疑い", gyro_drift.compare(small, big))


class FakeSerial:
    """書き込まれたコマンドに応じた行を返す pyserial の代わり。"""

    replies = {}

    def __init__(self, **kwargs):
        self.lines = []

    def reset_input_buffer(self):
        self.lines = []

    reset_output_buffer = reset_input_buffer

    def write(self, data):
        self.lines += self.replies.get(data, [])

    def readline(self):
        return self.lines.pop(0) if self.lines else b""

    def close(self):
        pass


class TestPgetDump(unittest.TestCase):
    def open(self, reply):
        """本物の MobileBase を偽シリアルで動かす（pyserial 不要）。"""
        fake = types.ModuleType("serial")
        fake.Serial = type("S", (FakeSerial,), {"replies": {b"PGET\n": reply}})
        fake.SerialException = OSError
        with mock.patch.dict(sys.modules, {"serial": fake}):
            sys.modules.pop("mobile_base", None)
            import mobile_base
        self.addCleanup(sys.modules.pop, "mobile_base", None)
        return mobile_base.MobileBase("fake")

    def test_all_params_saved(self):
        base = self.open([b"#boot\n", b"PVAL,speed_kp,1.500000\n",
                          b"PVAL,stop_hold_sec,0.500000\n", b"PLISTEND\n"])
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "p.json"
            self.assertEqual(pget_dump.dump(base, path), 2)
            data = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(data["params"], {"speed_kp": 1.5, "stop_hold_sec": 0.5})

    def test_truncated_or_broken_list_is_not_saved(self):
        for reply in ([b"PVAL,a,1.0\n"], [b"PVAL,a,x\n", b"PLISTEND\n"]):
            base = self.open(reply)
            with tempfile.TemporaryDirectory() as d, \
                    mock.patch("time.monotonic", FakeTicker()):
                path = Path(d) / "p.json"
                with self.assertRaises(MobileBaseError):
                    pget_dump.dump(base, path)
                self.assertFalse(path.exists())


class FakeTicker:
    """呼ぶたびに 0.1 秒進む時計（タイムアウトを待たずに確かめる）。"""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        self.t += 0.1
        return self.t


def status(balls, last_update="2026-12-24T10:00:00", **extra):
    cells = [{"col": c, "row": r, "walls": dict.fromkeys("NESW", False),
              "walls_valid": dict.fromkeys("NESW", True)}
             for r in range(8) for c in range(8)]
    return {"ready": True, "last_update": last_update, "last_error": None,
            "maze_cols": 8, "maze_rows": 8, "cells": cells,
            "balls": [{"col": c, "row": r, "yellow_frac": 0.2} for c, r in balls],
            **extra}


class TestEiffelCheck(unittest.TestCase):
    def run_main(self, sw, se, *extra):
        def inner(url, timeout_s):
            reply = sw if "sw" in url else se
            if isinstance(reply, Exception):
                raise reply
            return reply

        with tempfile.TemporaryDirectory() as d:
            with contextlib.redirect_stdout(io.StringIO()):
                code = eiffel_check.main(
                    ["--duration", "0", "--out-dir", d, *extra], inner=inner)
            summary = json.loads(next(Path(d).glob("*.json")).read_text(encoding="utf-8"))
            raw = [json.loads(x) for x in
                   next(Path(d).glob("*.jsonl")).read_text(encoding="utf-8").splitlines()]
        return code, summary, raw

    def test_expected_balls_match_through_transform(self):
        # Eiffel 2 は col' = 15 - col なので、全体 (12,5) はローカル (3,5)。
        code, s, raw = self.run_main(
            status([(2, 3)]), status([(3, 5)]),
            "--expect-ball", "2,3", "--expect-ball", "12,5")
        self.assertEqual(code, 0)
        self.assertEqual({r["result"] for r in s["transform"].values()}, {"一致"})
        self.assertEqual(len(raw), 2)
        self.assertEqual(raw[0]["status"]["balls"][0]["col"], 2)

    def test_wrong_orientation_is_diagnosed(self):
        # 実機の向きが想定と違い、全体 (12,5) がローカル (4,5) で見えた。
        code, s, _ = self.run_main(
            status([]), status([(4, 5)]), "--expect-ball", "12,5")
        self.assertEqual(code, 1)
        se = s["transform"]["eiffel_se"]
        self.assertEqual(se["result"], "不一致")
        self.assertIn("そのまま", se["matching_orientations"])
        self.assertEqual(s["transform"]["eiffel_sw"]["result"], "未確認")

    def test_one_unit_down(self):
        code, s, raw = self.run_main(status([]), ConnectionError("refused"))
        self.assertEqual(code, 1)
        self.assertEqual(s["units"]["eiffel_se"]["errors"], 1)
        self.assertIsNone(s["units"]["eiffel_se"]["rtt_ms_median"])
        self.assertTrue(any("refused" in w for w in s["warnings"]))
        self.assertTrue(any(r.get("error") == "refused" for r in raw))

    def test_aggregating_firmware_is_flagged(self):
        combined = {"maze_cols": 16, "maze_rows": 8}
        _, s, _ = self.run_main(
            status([], role="primary", combined=combined), status([]))
        self.assertTrue(any("集約版" in w and "16x8" in w for w in s["warnings"]))

    def test_age_and_update_interval(self):
        now = datetime(2026, 12, 24, 10, 0, 2)
        self.assertEqual(
            eiffel_check.observation_age_s("2026-12-24T10:00:00", now), 2.0)
        self.assertIsNone(eiffel_check.observation_age_s("10:00", now))

        clock = FakeClock()
        f = eiffel_check.RecordingFetcher(
            {"u": "a"}, lambda r: None, clock=clock, now=lambda: now,
            inner=lambda url, t: status([], last_update=f"2026-12-24T10:00:0{int(clock.now)}"))
        for _ in range(16):
            f("u", 0.3)
            clock.sleep(0.2)
        intervals = eiffel_check.update_intervals(f.stats["a"])
        self.assertEqual(len(intervals), 3)
        for v in intervals:
            self.assertAlmostEqual(v, 1.0, delta=0.21)


class TestSessionLog(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path = Path(d.name) / "s.jsonl"

    def write(self):
        clock = FakeClock()
        log = session_log.SessionLogger(self.path, clock=clock)
        log.log("PATROL", 2)
        clock.sleep(10)
        log.log("PATROL", 1, "ball_reached", target=(1, 2))
        clock.sleep(10)
        log.log("PATROL", None)
        clock.sleep(5)
        log.log("FINISH", 1)
        log.close()

    def test_summary(self):
        self.write()
        s = session_log.summarize(session_log.load(self.path))
        self.assertEqual(s["duration_s"], 25.0)
        self.assertEqual(s["state_s"], {"PATROL": 25.0})
        self.assertEqual(s["balls_mean"], 1.5)
        self.assertEqual(s["balls_unknown_s"], 5.0)
        self.assertEqual(s["events"], {"ball_reached": 1})

    def test_truncated_last_line_is_tolerated_but_broken_middle_is_not(self):
        self.write()
        text = self.path.read_text(encoding="utf-8")
        self.path.write_text(text + '{"t": 3', encoding="utf-8")
        self.assertEqual(len(session_log.load(self.path)), 4)
        self.path.write_text("{bad\n" + text, encoding="utf-8")
        with self.assertRaises(ValueError):
            session_log.load(self.path)

    def test_empty_log(self):
        self.assertEqual(session_log.summarize([])["duration_s"], 0.0)


if __name__ == "__main__":
    unittest.main()
