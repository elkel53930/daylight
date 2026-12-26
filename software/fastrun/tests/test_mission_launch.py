"""出発前の自動旋回(走り出す向きの決定と旋回)のユニットテスト(ハード非依存)。"""
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mission
from geometry import Direction
from liner_pose import LinerPose
from maze import WallMap
from mission import MissionError, best_launch, recenter_before_drive
from planner import PlannerConfig

ALL4 = (Direction.N, Direction.E, Direction.S, Direction.W)


def corridor(n=5):
    """東西にのびる1本道(各マスの南北が壁)。"""
    return WallMap(n, 1)


class TestBestLaunch(unittest.TestCase):
    cfg = PlannerConfig()

    def test_goal_behind_turns_around(self):
        d, path = best_launch(corridor(), (3, 0), Direction.E, (0, 0), self.cfg)
        self.assertEqual(d, Direction.W)
        self.assertEqual([p[:2] for p in path], [(3, 0), (2, 0), (1, 0), (0, 0)])

    def test_goal_ahead_keeps_heading(self):
        d, _ = best_launch(corridor(), (0, 0), Direction.E, (4, 0), self.cfg)
        self.assertEqual(d, Direction.E)

    def test_result_independent_of_current_heading(self):
        for now in ALL4:
            d, path = best_launch(corridor(), (3, 0), now, (0, 0), self.cfg)
            self.assertEqual((d, len(path)), (Direction.W, 4))

    def test_tie_prefers_small_turn(self):
        # 中央の柱まわりを壁で塞いだ輪状の3x3。対角へはどちら回りも同じマス数。
        wm = WallMap(3, 3).with_blocked([(1, 1)])
        for now in (Direction.N, Direction.E):
            d, path = best_launch(wm, (0, 0), now, (2, 2), self.cfg)
            self.assertEqual((d, path[1][2], len(path)), (now, now, 5))

    def test_diagonal_only_falls_back_to_current_heading(self):
        d, path = best_launch(WallMap(4, 4), (0, 0), Direction.N, (2, 2), self.cfg)
        self.assertEqual((d, path[-1][:2]), (Direction.N, (2, 2)))

    def test_same_cell(self):
        d, path = best_launch(corridor(), (1, 0), Direction.N, (1, 0), self.cfg)
        self.assertEqual((d, len(path)), (Direction.N, 1))

    def test_unreachable_raises(self):
        with self.assertRaises(ValueError):
            best_launch(corridor().with_blocked([(2, 0)]), (0, 0), Direction.E,
                        (4, 0), self.cfg)


class FakeLink:
    def __init__(self):
        self.sent = []

    def send(self, s):
        self.sent.append(s)

    def stop(self):
        self.sent.append("STOP")

    def wait_for(self, *_a, **_k):
        return "DONE"


class TestLaunchTurn(unittest.TestCase):
    def run_it(self, reached, launch):
        link, turns = FakeLink(), []
        ok = types.SimpleNamespace(ok=True)
        import recenter
        with mock.patch.object(mission, "recenter_cell", return_value={"x": ok, "y": ok}), \
             mock.patch.object(mission.time, "sleep"), \
             mock.patch.object(recenter, "turn_to",
                               side_effect=lambda _l, d: (turns.append(d), reached)[1]):
            recenter_before_drive(link, None, None, LinerPose(1, 1, Direction.N), launch)
        return link.sent, turns

    def test_starts_in_current_frame_and_ends_in_launch_frame(self):
        sent, turns = self.run_it(-180.2, Direction.S)
        self.assertEqual(turns, [180.0])
        sang = [s for s in sent if s.startswith("SANG")]
        self.assertEqual(sang, ["SANG,0.00000", "SANG,3.14159"])
        self.assertEqual(sent[-2], "STOP")  # 旋回保持を抜けてから SANG

    def test_default_keeps_heading(self):
        _, turns = self.run_it(0.1, None)
        self.assertEqual(turns, [0.0])

    def test_failed_turn_aborts(self):
        for bad in (None, 90.0):
            with self.assertRaises(MissionError):
                self.run_it(bad, Direction.S)


if __name__ == "__main__":
    unittest.main()
