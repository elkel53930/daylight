"""goto_ball のボール選択ロジックのユニットテスト(ハード・ネットワーク非依存)。"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from eiffel_client import snapshot_from_status
from geometry import Direction
from goto_ball import balls_to_avoid, select_ball
from maze import WallMap
from mission import DEFAULTS, best_launch, compensate_lookahead, plan_route
from planner import PlannerConfig


def _cell(col, row, walls=None):
    w = {"N": False, "E": False, "S": False, "W": False}
    if walls:
        w.update(walls)
    v = {"N": True, "E": True, "S": True, "W": True}
    return {"col": col, "row": row, "walls": w, "walls_valid": v}


def _open_status(cols, rows, balls):
    """壁なし(外周のみ)の迷路 status を作る。balls は (col,row) 列。"""
    cells = [_cell(c, r) for r in range(rows) for c in range(cols)]
    combined = {"maze_cols": cols, "maze_rows": rows, "cells": cells,
                "balls": [{"col": c, "row": r, "yellow_frac": 0.1} for c, r in balls],
                "peer_last_update": "t"}
    return {"ready": True, "role": "primary", "last_update": "t",
            "maze_cols": cols, "maze_rows": rows, "cells": [], "balls": [],
            "combined": combined}


class TestSelectBall(unittest.TestCase):
    def setUp(self):
        import copy
        self.cfg = copy.deepcopy(DEFAULTS)

    def test_nearest_selected(self):
        snap = snapshot_from_status(_open_status(8, 8, [(1, 0), (5, 5), (0, 3)]))
        target, cands = select_ball(snap, [(1, 0), (5, 5), (0, 3)],
                                    (0, 0), Direction.N, self.cfg, select="nearest")
        # (1,0) が一番近い。
        self.assertEqual(target.ball, (1, 0))
        self.assertEqual(cands[0], target)
        # 候補は経路昇順。
        self.assertEqual([c[0] for c in cands], sorted(c[0] for c in cands))

    def test_most_yellow_selected(self):
        snap = snapshot_from_status(_open_status(8, 8, [(1, 0), (7, 7)]))
        frac = {(1, 0): 0.1, (7, 7): 0.9}
        target, _ = select_ball(snap, [(1, 0), (7, 7)], (0, 0), Direction.N,
                                self.cfg, select="most-yellow", frac_max=frac)
        self.assertEqual(target.ball, (7, 7))

    def test_unreachable_filtered(self):
        # 壁で囲まれたボールは到達不能として候補から外れる。
        status = _open_status(4, 4, [(3, 3), (1, 0)])
        for c in status["combined"]["cells"]:
            if (c["col"], c["row"]) == (3, 3):
                c["walls"] = {"N": True, "E": True, "S": True, "W": True}
            if (c["col"], c["row"]) in {(2, 3), (3, 2)}:
                # (3,3) の隣も壁で塞ぐ(共有壁で to (3,3) を封鎖)
                pass
        snap = snapshot_from_status(status)
        target, cands = select_ball(snap, [(3, 3), (1, 0)], (0, 0), Direction.N,
                                    self.cfg, select="nearest")
        self.assertNotIn((3, 3), [c.ball for c in cands])
        self.assertEqual(target.ball, (1, 0))

    def test_no_balls_returns_none(self):
        snap = snapshot_from_status(_open_status(8, 8, []))
        target, cands = select_ball(snap, [], (0, 0), Direction.N, self.cfg)
        self.assertIsNone(target)
        self.assertEqual(cands, [])

    def test_stops_next_to_ball_and_avoids_all_balls(self):
        balls = [(0, 4), (3, 3), (2, 2), (6, 1)]
        start = (0, 7)
        snap = snapshot_from_status(_open_status(8, 8, balls))
        _, cands = select_ball(snap, balls, start, Direction.S, self.cfg)
        self.assertEqual({c.ball for c in cands}, set(balls))
        for c in cands:
            dx, dy = c.ball[0] - c.stop[0], c.ball[1] - c.stop[1]
            self.assertEqual(abs(dx) + abs(dy), 1)
            self.assertEqual(Direction[c.facing].delta, (dx, dy))
            avoid = balls_to_avoid(balls, start)
            launch, _ = best_launch(snap.wm.with_blocked(avoid), start, Direction.S,
                                    c.stop, PlannerConfig())
            segs, cells, _ = plan_route(snap, start, launch, c.stop, self.cfg, avoid=avoid)
            compensate_lookahead(segs)  # 実機で走れる(先頭と最後が直進の)経路である
            self.assertEqual(cells[-1], c.stop)
            self.assertEqual(len(cells), c.n_cells)
            self.assertFalse(set(cells) & set(balls))
            # ボールのマスの角をかすめる斜め移動もしない。
            for (x0, y0), (x1, y1) in zip(cells, cells[1:]):
                self.assertFalse({(x0, y1), (x1, y0)} & set(balls))

    def test_neighbor_behind_wall_not_used(self):
        # スタート側(南)に壁があるボールは、壁のない別の隣で止まる。
        status = _open_status(4, 4, [(0, 2)])
        for c in status["combined"]["cells"]:
            if (c["col"], c["row"]) == (0, 2):
                c["walls"]["S"] = True
            if (c["col"], c["row"]) == (0, 1):
                c["walls"]["N"] = True
        snap = snapshot_from_status(status)
        target, _ = select_ball(snap, [(0, 2)], (0, 0), Direction.N, self.cfg)
        self.assertIn(target.stop, {(1, 2), (0, 3)})

    def test_already_adjacent(self):
        snap = snapshot_from_status(_open_status(4, 4, [(0, 1)]))
        target, _ = select_ball(snap, [(0, 1)], (0, 0), Direction.N, self.cfg)
        self.assertEqual(target.stop, (0, 0))
        self.assertEqual(target.n_cells, 1)

    def test_with_blocked_keeps_original(self):
        wm = WallMap(3, 3)
        blocked = wm.with_blocked([(1, 1)])
        self.assertTrue(wm.can_move(0, 1, Direction.E))
        self.assertFalse(blocked.can_move(0, 1, Direction.E))
        self.assertFalse(blocked.can_move(0, 1, Direction.NE))


if __name__ == "__main__":
    unittest.main()
