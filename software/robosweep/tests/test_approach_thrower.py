import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent.parent))

from approach import ApproachController, catch_probability
from field_map import FieldMap
from maze import Direction
from thrower import HoldManager, Thrower


def make_boundary_map():
    """自陣は (0,8)..(7,8) の東西通路、東 (x>=8) が相手陣地の地図。

    (7,8) は東の境界壁に隣接し、相手奥行きは深い（盤東端まで）。
    """
    fm = FieldMap(confirm_count=1)
    for x in range(7):
        fm.observe_wall_robot(x, 8, Direction.EAST, False)
    fm.observe_wall_robot(7, 8, Direction.EAST, True)  # 境界壁
    # 相手陣地 x>=8 を全て観測済みにする（到達不能なので OPPONENT）
    for x in range(8, 16):
        for y in range(16):
            fm.observe_wall_robot(x, y, Direction.NORTH, True)
    return fm


def make_corner_boundary_map():
    """境界セルが北端 (7,15) にある地図。コーンが北へ抜ける配置。"""
    fm = FieldMap(confirm_count=1)
    for x in range(7):
        fm.observe_wall_robot(x, 8, Direction.EAST, False)
    for y in range(8, 15):
        fm.observe_wall_robot(7, y, Direction.NORTH, False)
    fm.observe_wall_robot(7, 15, Direction.EAST, True)  # 境界壁
    fm.observe_wall_robot(7, 8, Direction.EAST, True)
    for x in range(8, 16):
        for y in range(16):
            fm.observe_wall_robot(x, y, Direction.NORTH, True)
    return fm


class TestApproach(unittest.TestCase):
    def setUp(self):
        self.ctrl = ApproachController()

    def test_aligned(self):
        # ボール (450,450)、機体は140mm西で東向き
        step = self.ctrl.plan(310.0, 450.0, 0.0, 450.0, 450.0)
        self.assertEqual(step.kind, "aligned")
        self.assertAlmostEqual(step.lateral_mm, 0.0)
        self.assertAlmostEqual(step.longitudinal_mm, 0.0)
        self.assertAlmostEqual(step.distance_mm, 140.0)
        self.assertAlmostEqual(step.desired_x_mm, 310.0)
        self.assertAlmostEqual(step.desired_heading_deg, 0.0)

    def test_turn_when_heading_off(self):
        # 希望位置は東だが機体は北向き
        step = self.ctrl.plan(90.0, 450.0, 90.0, 450.0, 450.0)
        self.assertEqual(step.kind, "turn")
        self.assertAlmostEqual(step.target_heading_deg, 0.0)
        self.assertEqual(step.move_mm, 0.0)

    def test_turn_to_desired_heading_at_final_position(self):
        # 位置は整列済みだが方位が90度ずれている
        step = self.ctrl.plan(310.0, 450.0, 90.0, 450.0, 450.0)
        self.assertEqual(step.kind, "turn")
        self.assertAlmostEqual(step.target_heading_deg, 0.0)

    def test_move_does_not_overshoot(self):
        # 距離360mm: 移動量は推定距離の半分以下、max_step以下
        step = self.ctrl.plan(90.0, 450.0, 0.0, 450.0, 450.0)
        self.assertEqual(step.kind, "move")
        self.assertLessEqual(step.move_mm, 180.0)
        self.assertLessEqual(step.move_mm, step.distance_mm / 2.0)
        # 希望位置までの距離 (220mm) も超えない
        self.assertLessEqual(step.move_mm, 220.0)

    def test_move_near_reaches_desired_position(self):
        # 希望位置まで110mm、距離250mmの半分125mm以内なので全量進める
        step = self.ctrl.plan(200.0, 450.0, 0.0, 450.0, 450.0)
        self.assertEqual(step.kind, "move")
        self.assertAlmostEqual(step.move_mm, 110.0)

    def test_wall_parallel_approach(self):
        fm = FieldMap(confirm_count=1)
        # ボールセル (2,2) の北辺に確定壁。ボールは北壁から10mm。
        fm.observe_wall_robot(2, 2, Direction.NORTH, True)
        ball_x, ball_y = 450.0, 530.0
        # 機体はボールの西、東向き。壁に平行（東向き）接近になるはず。
        step = self.ctrl.plan(200.0, 530.0, 0.0, ball_x, ball_y, fm)
        self.assertAlmostEqual(step.desired_heading_deg, 0.0)
        self.assertAlmostEqual(step.desired_y_mm, ball_y)
        self.assertAlmostEqual(step.desired_x_mm, ball_x - 140.0)

    def test_wall_parallel_from_south(self):
        fm = FieldMap(confirm_count=1)
        fm.observe_wall_robot(2, 2, Direction.NORTH, True)
        # 機体は南から北向きに来るが、接近方向は壁に平行になる
        step = self.ctrl.plan(450.0, 270.0, 90.0, 450.0, 530.0, fm)
        self.assertIn(step.desired_heading_deg, (0.0, 180.0))
        self.assertAlmostEqual(step.desired_y_mm, 530.0)

    def test_wall_parallel_fallback_when_desired_opponent(self):
        fm = FieldMap(confirm_count=1)
        fm.observe_wall_robot(2, 2, Direction.NORTH, True)
        # 平行接近の希望位置セル (1,2)/(3,2) を相手陣地にする
        fm.observe_wall_robot(1, 2, Direction.NORTH, True)
        fm.observe_wall_robot(3, 2, Direction.NORTH, True)
        step = self.ctrl.plan(450.0, 270.0, 90.0, 450.0, 530.0, fm)
        # 通常方向（南から北向き）へフォールバック
        self.assertAlmostEqual(step.desired_heading_deg, 90.0)

    def test_no_wall_normal_approach(self):
        fm = FieldMap(confirm_count=1)
        # 壁が確定していない（UNKNOWN）なら通常方向
        step = self.ctrl.plan(450.0, 270.0, 90.0, 450.0, 530.0, fm)
        self.assertAlmostEqual(step.desired_heading_deg, 90.0)

    def test_catch_probability_monotonic(self):
        p0 = catch_probability(0.0, 0.0)
        p_lat = catch_probability(50.0, 0.0)
        p_lat_far = catch_probability(100.0, 0.0)
        p_long = catch_probability(0.0, 60.0)
        p_head = catch_probability(0.0, 0.0, 30.0)
        self.assertGreater(p0, p_lat)
        self.assertGreater(p_lat, p_lat_far)
        self.assertGreater(p0, p_long)
        self.assertGreater(p0, p_head)
        self.assertLessEqual(p0, 1.0)
        self.assertGreaterEqual(p_lat_far, 0.0)
        # 壁際は低下する
        self.assertLess(
            catch_probability(0.0, 0.0, near_wall=True), p0
        )


class TestThrower(unittest.TestCase):
    def setUp(self):
        self.thrower = Thrower()
        self.fm = make_boundary_map()

    def test_boundary_directions_and_depth(self):
        self.assertEqual(
            self.thrower.boundary_directions(self.fm, (7, 8)),
            [Direction.EAST],
        )
        self.assertEqual(
            self.thrower.boundary_directions(self.fm, (3, 8)), []
        )
        depth = self.thrower.opponent_depth_mm(
            self.fm, (7, 8), Direction.EAST
        )
        # 境界 x=1440 から盤東端 x=2880 まで
        self.assertAlmostEqual(depth, 1440.0)
        # 境界を越えない方位は0
        self.assertEqual(
            self.thrower.opponent_depth_mm(self.fm, (7, 8), Direction.WEST),
            0.0,
        )

    def test_evaluate_ok_at_boundary(self):
        decision = self.thrower.evaluate(
            self.fm, (7, 8), 0.0, held_confirmed=True
        )
        self.assertTrue(decision.ok, decision.reasons)
        self.assertEqual(decision.reasons, [])
        self.assertEqual(decision.direction, Direction.EAST)
        self.assertAlmostEqual(decision.opponent_depth_mm, 1440.0)

    def test_evaluate_heading_off_rejected(self):
        decision = self.thrower.evaluate(
            self.fm, (7, 8), 25.0, held_confirmed=True
        )
        self.assertFalse(decision.ok)
        self.assertTrue(any("正対" in r for r in decision.reasons))

    def test_evaluate_not_boundary_rejected(self):
        decision = self.thrower.evaluate(
            self.fm, (3, 8), 0.0, held_confirmed=True
        )
        self.assertFalse(decision.ok)
        self.assertIsNone(decision.direction)

    def test_evaluate_held_unconfirmed_rejected(self):
        decision = self.thrower.evaluate(
            self.fm, (7, 8), 0.0, held_confirmed=False
        )
        self.assertFalse(decision.ok)
        self.assertTrue(any("保持" in r for r in decision.reasons))

    def test_evaluate_low_pose_confidence_rejected(self):
        decision = self.thrower.evaluate(
            self.fm, (7, 8), 0.0, held_confirmed=True, pose_confidence=0.2
        )
        self.assertFalse(decision.ok)
        self.assertTrue(any("確度" in r for r in decision.reasons))

    def test_evaluate_cone_exits_board_rejected(self):
        # 飛距離1セルでも、端の行 (7,15) は方向分散コーン（±25度）が
        # 最大飛距離315mm内で北へ盤外へ抜けるため弾かれる（場外回避）。
        fm = make_corner_boundary_map()
        decision = self.thrower.evaluate(
            fm, (7, 15), 0.0, held_confirmed=True
        )
        self.assertFalse(decision.ok)
        self.assertTrue(any("盤外" in r for r in decision.reasons))

    def test_select_throw_cell(self):
        selected = self.thrower.select_throw_cell(self.fm, (0, 8))
        self.assertIsNotNone(selected)
        cell, direction, cost = selected
        self.assertEqual(cell, (7, 8))
        self.assertEqual(direction, Direction.EAST)
        # 移動7セル=1260mm（奥行きボーナスなし、最近傍境界セル優先）
        self.assertAlmostEqual(cost, 1260.0)

    def test_select_throw_cell_excluded_and_unreachable(self):
        self.assertIsNone(
            self.thrower.select_throw_cell(
                self.fm, (0, 8), excluded=[(7, 8)]
            )
        )
        # 通路から隔てられたセルからは到達不能
        self.assertIsNone(self.thrower.select_throw_cell(self.fm, (0, 0)))


class TestHoldManager(unittest.TestCase):
    def test_single_low_does_not_drop(self):
        hold = HoldManager()
        hold.on_pickup_success(now=0.0)
        self.assertTrue(hold.held)
        self.assertFalse(hold.held_confirmed)  # 直後は未確認
        self.assertIsNone(hold.update_ball_raw(500, now=1.0))
        self.assertTrue(hold.held_confirmed)
        # 単発低下（ADC散発エラー）では落下にしない
        self.assertIsNone(hold.update_ball_raw(0, now=2.0))
        self.assertTrue(hold.held)
        # 高値でリセットされる
        self.assertIsNone(hold.update_ball_raw(500, now=3.0))
        self.assertTrue(hold.held_confirmed)
        self.assertIsNone(hold.update_ball_raw(0, now=4.0))
        self.assertTrue(hold.held)

    def test_consecutive_low_drops(self):
        hold = HoldManager()
        hold.on_pickup_success(now=0.0)
        hold.update_ball_raw(500, now=1.0)
        self.assertIsNone(hold.update_ball_raw(0, now=2.0))
        self.assertEqual(hold.update_ball_raw(0, now=3.0), "dropped")
        self.assertFalse(hold.held)
        self.assertFalse(hold.held_confirmed)
        self.assertIsNone(hold.hold_started_at)

    def test_throw_and_timeout(self):
        hold = HoldManager()
        hold.on_pickup_success(now=10.0)
        self.assertAlmostEqual(hold.hold_age(now=25.0), 15.0)
        self.assertFalse(hold.hold_timed_out(now=25.0))
        self.assertTrue(hold.hold_timed_out(now=71.0))
        hold.on_throw(now=71.0)
        self.assertFalse(hold.held)
        self.assertEqual(hold.hold_age(now=80.0), 0.0)
        self.assertFalse(hold.hold_timed_out(now=80.0))


if __name__ == "__main__":
    unittest.main()
