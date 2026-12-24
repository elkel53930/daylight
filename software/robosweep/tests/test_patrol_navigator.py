import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent.parent))

from config import RobosweepConfig
from field_map import FieldMap
from maze import Direction, Pose
from navigator import Navigator, simulate_route
from patrol import PatrolPolicy
from test_field_map import cell


def make_field_map():
    """自陣地（南半分 16x8）の内部が全て開いた地図を Eiffel 取り込みで作る。

    confirm_count=1 とし、外周と境界（row7 の北辺）だけを壁として
    観測させる。スタートは (0,7)。
    """
    fm = FieldMap(confirm_count=1)
    cells = [
        cell(col, row, {
            "N": row == 7, "E": col == 15, "S": row == 0, "W": col == 0,
        })
        for row in range(8) for col in range(16)
    ]
    fm.ingest_eiffel_cells(cells, source="sw", now=0.0)
    return fm


class TestNavigator(unittest.TestCase):
    def test_plan_and_simulate_to_goal(self):
        fm = make_field_map()
        nav = Navigator(fm)  # スタート (0,7)
        route = nav.plan_to((3, 5))
        self.assertIsNotNone(route)
        self.assertEqual(route.path[0], (0, 7))
        self.assertEqual(route.goal, (3, 5))
        # マンハッタン距離 3+2
        self.assertEqual(route.distance_cells, 5)

        result = simulate_route(nav, route, now=100.0, step_s=1.0)
        self.assertEqual(nav.cell, (3, 5))
        self.assertEqual(result.visited_path[-1], (3, 5))
        self.assertEqual(result.elapsed_s, 5.0)
        # 通過セルはボール無し確認済みとして記録される
        self.assertIsNotNone(fm.last_confirmed_empty((3, 5)))

    def test_unreachable_goal_returns_none(self):
        fm = make_field_map()
        nav = Navigator(fm)
        # (3,10) は未観測・壁の向こうで到達不能
        self.assertIsNone(nav.plan_to((3, 10)))
        # フォールバック探索（未知=通行可）なら、未知辺経由で経路が引ける
        fm.observe_wall_robot(0, 7, Direction.NORTH, False)
        self.assertIsNotNone(nav.plan_to((3, 9), unknown_as_open=True))

    def test_plan_to_any_picks_nearest(self):
        fm = make_field_map()
        nav = Navigator(fm, pose=Pose(x=0, y=7, heading=Direction.EAST))
        route = nav.plan_to_any([(7, 0), (2, 7)])
        self.assertEqual(route.goal, (2, 7))


class TestPatrol(unittest.TestCase):
    def test_ball_cell_has_priority(self):
        fm = make_field_map()
        policy = PatrolPolicy(RobosweepConfig())
        decision = policy.select_target(
            fm, (0, 7), now=100.0, ball_cells=[(5, 5), (1, 6)]
        )
        self.assertEqual(decision.reason, "ball")
        self.assertEqual(decision.cell, (1, 6))  # 近い方

    def test_patrol_prefers_long_unconfirmed(self):
        fm = make_field_map()
        # 全セルを最近確認済みにし、(7,7) だけ古くする
        for row in range(8):
            for col in range(16):
                fm.mark_confirmed_empty((col, row), now=99.0)
        fm.mark_confirmed_empty((7, 7), now=0.0)
        policy = PatrolPolicy(RobosweepConfig())
        decision = policy.select_target(fm, (0, 7), now=100.0)
        self.assertEqual(decision.reason, "patrol")
        self.assertEqual(decision.cell, (7, 7))

    def test_patrol_excludes_opponent_and_excluded(self):
        fm = make_field_map()
        policy = PatrolPolicy(RobosweepConfig())
        decision = policy.select_target(
            fm, (0, 7), now=100.0,
            ball_cells=[(3, 10)],  # 相手陣地のボールは目標にしない
            excluded=[(0, 6)],
        )
        self.assertIsNotNone(decision)
        self.assertNotEqual(decision.cell, (3, 10))
        self.assertNotEqual(decision.cell, (0, 6))

    def test_simulated_patrol_loop(self):
        """巡回目標選定→移動→確認記録、のループが回ること（M1 完了条件）。"""
        fm = make_field_map()
        nav = Navigator(fm)
        policy = PatrolPolicy(RobosweepConfig())
        now = 0.0
        visited_goals = []
        for _ in range(5):
            decision = policy.select_target(fm, nav.cell, now=now)
            self.assertIsNotNone(decision)
            route = nav.plan_to(decision.cell)
            self.assertIsNotNone(route)
            result = simulate_route(nav, route, now=now, step_s=1.0)
            now += result.elapsed_s + 1.0
            visited_goals.append(decision.cell)
            self.assertEqual(nav.cell, decision.cell)
        # 同じ目標ばかり選ばず、巡回が進んでいること
        self.assertGreaterEqual(len(set(visited_goals)), 3)


class TestConfig(unittest.TestCase):
    def test_defaults(self):
        config = RobosweepConfig()
        self.assertEqual(config.start_cell, (0, 7))
        self.assertEqual(config.start_heading_deg, 270.0)  # 南向き
        self.assertEqual(len(config.eiffel_endpoints), 2)
        self.assertEqual(
            [(e.name, e.mirror_axis) for e in config.eiffel_endpoints],
            [("eiffel_sw", ""), ("eiffel_se", "col")],
        )
        self.assertTrue(
            config.eiffel_endpoints[0].status_url.endswith(":5000/status.json")
        )


if __name__ == "__main__":
    unittest.main()
