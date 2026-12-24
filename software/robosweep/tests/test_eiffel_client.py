import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))

from config import EiffelEndpoint, RobosweepConfig
from eiffel_client import (
    EiffelClient,
    EiffelUnit,
    Freshness,
    transform_ball,
    transform_cell,
)


def status(last_update="2026-12-24T10:00:00", balls=None, cells=None, ready=True):
    return {
        "ready": ready,
        "last_update": last_update,
        "last_error": None,
        "maze_cols": 8,
        "maze_rows": 8,
        "threshold": 10.0,
        "balls": balls or [],
        "cells": cells or [],
    }


class TestTransform(unittest.TestCase):
    def test_mirrored_ball(self):
        ball = transform_ball(
            {"col": 0, "row": 3, "yellow_frac": 0.2},
            mirrored=True, field_size=16, source="se",
        )
        self.assertEqual(ball.cell, (15, 3))
        ball = transform_ball(
            {"col": 7, "row": 0, "yellow_frac": 0.2},
            mirrored=True, field_size=16, source="se",
        )
        self.assertEqual(ball.cell, (8, 0))

    def test_unmirrored_ball(self):
        ball = transform_ball(
            {"col": 2, "row": 5, "yellow_frac": 0.1},
            mirrored=False, field_size=16, source="sw",
        )
        self.assertEqual(ball.cell, (2, 5))

    def test_mirrored_cell_swaps_east_west(self):
        cell = transform_cell(
            {
                "col": 1, "row": 2,
                "walls": {"N": True, "E": False, "S": False, "W": True},
                "walls_valid": {"N": True, "E": True, "S": False, "W": True},
            },
            mirrored=True, field_size=16,
        )
        self.assertEqual((cell["col"], cell["row"]), (14, 2))
        # ローカル W（壁あり）が全体 E へ、ローカル E（壁なし）が全体 W へ
        self.assertTrue(cell["walls"]["E"])
        self.assertFalse(cell["walls"]["W"])
        self.assertTrue(cell["walls"]["N"])
        self.assertTrue(cell["walls_valid"]["E"])
        self.assertFalse(cell["walls_valid"]["S"])


class TestEiffelUnit(unittest.TestCase):
    def make_unit(self, responses):
        it = iter(responses)

        def fetcher(url, timeout):
            r = next(it)
            if isinstance(r, Exception):
                raise r
            return r

        return EiffelUnit(
            EiffelEndpoint(name="sw", host="example.invalid"),
            fetcher=fetcher,
            clock=lambda: 0.0,
        )

    def test_poll_and_freshness(self):
        unit = self.make_unit([
            status(balls=[{"col": 1, "row": 2, "yellow_frac": 0.3}]),
        ])
        self.assertEqual(unit.freshness(now=0.0), Freshness.LOST)
        self.assertTrue(unit.poll_once(now=100.0))
        self.assertEqual(unit.latest().balls[0].cell, (1, 2))
        self.assertEqual(unit.freshness(now=100.5), Freshness.OK)
        self.assertEqual(unit.freshness(now=101.0), Freshness.OK)
        self.assertEqual(unit.freshness(now=102.0), Freshness.DEGRADED)
        self.assertEqual(unit.freshness(now=103.0), Freshness.DEGRADED)
        self.assertEqual(unit.freshness(now=103.1), Freshness.LOST)

    def test_same_last_update_is_not_new(self):
        unit = self.make_unit([status(), status()])
        self.assertTrue(unit.poll_once(now=0.0))
        # last_update が同じ応答は新規観測として数えず、鮮度も更新しない
        self.assertFalse(unit.poll_once(now=2.0))
        self.assertEqual(unit.freshness(now=2.0), Freshness.DEGRADED)

    def test_not_ready_and_error(self):
        unit = self.make_unit([
            status(ready=False),
            ConnectionError("unreachable"),
            status(last_update="t2"),
        ])
        self.assertFalse(unit.poll_once(now=0.0))
        self.assertFalse(unit.poll_once(now=0.2))
        self.assertIn("unreachable", unit.last_error)
        self.assertTrue(unit.poll_once(now=0.4))
        self.assertEqual(unit.freshness(now=0.4), Freshness.OK)


class TestEiffelClient(unittest.TestCase):
    def test_merge_two_units_with_mirror(self):
        responses = {
            "eiffel-sw.local": status(
                balls=[{"col": 1, "row": 1, "yellow_frac": 0.2}],
                cells=[{"col": 0, "row": 0,
                        "walls": {"N": False, "E": False, "S": True, "W": True},
                        "walls_valid": {"N": True, "E": True, "S": True, "W": True}}],
            ),
            "eiffel-se.local": status(
                balls=[{"col": 2, "row": 1, "yellow_frac": 0.4}],
                cells=[{"col": 0, "row": 0,
                        "walls": {"N": False, "E": False, "S": True, "W": True},
                        "walls_valid": {"N": True, "E": True, "S": True, "W": True}}],
            ),
        }

        def fetcher(url, timeout):
            for host, resp in responses.items():
                if host in url:
                    return resp
            raise AssertionError(url)

        client = EiffelClient(RobosweepConfig(), fetcher=fetcher, clock=lambda: 0.0)
        result = client.poll_once_all(now=10.0)
        self.assertEqual(result, {"eiffel_sw": True, "eiffel_se": True})
        balls = client.latest_balls(now=10.0)
        # Eiffel 2 のローカル col=2 は全体 col=13（col'=15-col）。
        self.assertEqual([b.cell for b in balls], [(1, 1), (13, 1)])
        cells = client.latest_cells_by_unit(now=10.0)
        self.assertEqual(cells["eiffel_sw"][0]["col"], 0)
        # ローカル (0,0) は全体 (15,0)。ローカル W 壁（外周）は全体 E 壁。
        se = cells["eiffel_se"][0]
        self.assertEqual((se["col"], se["row"]), (15, 0))
        self.assertEqual(
            se["walls"], {"N": False, "E": True, "S": True, "W": False})
        self.assertFalse(client.all_lost(now=10.0))
        # 途絶後はボール・セルとも返さない
        self.assertTrue(client.all_lost(now=14.0))
        self.assertEqual(client.latest_balls(now=14.0), [])
        self.assertEqual(client.latest_cells_by_unit(now=14.0)["eiffel_sw"], [])

    def test_thread_polling_start_stop(self):
        counter = {"n": 0}

        def fetcher(url, timeout):
            counter["n"] += 1
            return status(last_update=f"t{counter['n']}")

        config = RobosweepConfig()
        config.eiffel_poll_interval_s = 0.01
        client = EiffelClient(config, fetcher=fetcher)
        client.start()
        try:
            import time
            deadline = time.monotonic() + 2.0
            while counter["n"] < 2 and time.monotonic() < deadline:
                time.sleep(0.01)
        finally:
            client.stop()
        self.assertGreaterEqual(counter["n"], 2)


if __name__ == "__main__":
    unittest.main()
