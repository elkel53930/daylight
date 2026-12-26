"""先読み補償のテスト: mob と同じ追従モデルで、機体がマス中心の経路を通るか。"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from geometry import Direction
from maze import WallMap
from mission import PATH_FOLLOW_MM, MissionError, compensate_lookahead
from planner import plan, _trace_segments
from pattern import Slalom, Straight


class TestLookahead(unittest.TestCase):
    def test_target_path_stays_on_geometry(self):
        segs = [Straight(810, 0, 700, 550), Slalom(550, "L", 90, 90),
                Straight(270, 550, 700, 0)]
        ideal_end = _trace_segments(segs, 0, 0, 0)[-1]
        # mob と同じく、ターゲットは PATH_FOLLOW_MM 前方から始まる。
        end = _trace_segments(compensate_lookahead(segs), PATH_FOLLOW_MM, 0, 0)[-1]
        self.assertAlmostEqual(end[0], ideal_end[0], places=3)  # 横ずれなし
        # ターゲットは中心の PATH_FOLLOW_MM 先 = 機体は中心で止まる。
        self.assertAlmostEqual(end[1], ideal_end[1] + PATH_FOLLOW_MM, places=3)

    def test_single_straight_unchanged(self):
        segs = [Straight(900, 0, 700, 0)]
        self.assertEqual(compensate_lookahead(segs), segs)

    def test_input_not_modified_and_empty(self):
        segs = plan(WallMap(4, 4), (0, 0), Direction.N, (0, 3))
        before = list(segs)
        compensate_lookahead(segs)
        self.assertEqual(segs, before)
        self.assertEqual(compensate_lookahead([]), [])

    def test_leading_slalom_rejected(self):
        with self.assertRaises(MissionError):
            compensate_lookahead([Slalom(550, "L", 90, 90), Straight(180, 550, 700, 0)])


if __name__ == "__main__":
    unittest.main()
