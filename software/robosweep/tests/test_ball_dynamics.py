import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))

from ball_dynamics import BallDynamicsParams, BallWorld
from field_gen import Field, WallSegment, generate_field


def perimeter_walls():
    walls = {}
    for i in range(16):
        walls[("h", i, 0)] = WallSegment()
        walls[("h", i, 16)] = WallSegment()
        walls[("v", 0, i)] = WallSegment()
        walls[("v", 16, i)] = WallSegment()
    return walls


class TestBallDynamics(unittest.TestCase):
    def setUp(self):
        self.field = generate_field(0)

    def test_initial_balls_in_own_territory(self):
        world = BallWorld(self.field, seed=1)
        balls = world.place_initial_balls(2)
        self.assertEqual(len(balls), 2)
        for ball in balls:
            self.assertIn(ball.cell(), self.field.own_cells)
        # 指定位置への配置もできる。
        world2 = BallWorld(self.field, seed=1)
        placed = world2.place_initial_balls(
            positions_mm=[(90.0, 90.0), (270.0, 90.0)]
        )
        self.assertEqual([b.cell() for b in placed], [(0, 0), (1, 0)])

    def test_friction_decay_and_stop(self):
        world = BallWorld(
            self.field,
            BallDynamicsParams(friction_per_s=1.0, stop_speed_mm_s=5.0),
            seed=1,
        )
        ball = world.add_ball(90.0, 90.0, vx_mm_s=100.0)
        world.step(0.5)
        self.assertLess(ball.speed_mm_s, 100.0)
        self.assertGreater(ball.x_mm, 90.0)
        events = []
        for _ in range(20):
            events.extend(world.step(0.5))
        self.assertEqual(ball.speed_mm_s, 0.0)
        self.assertIn("stopped", [e.kind for e in events])

    def test_wall_reflection(self):
        world = BallWorld(
            self.field,
            BallDynamicsParams(friction_per_s=0.0, restitution=0.5),
            seed=1,
        )
        # 南の外周壁へ向けて転がす。
        ball = world.add_ball(90.0, 200.0, vy_mm_s=-500.0)
        events = []
        for _ in range(20):
            events.extend(world.step(0.05))
        self.assertIn("wall_bounce", [e.kind for e in events])
        self.assertGreater(ball.vy_mm_s, 0.0)  # 反射して北向き
        self.assertAlmostEqual(ball.vy_mm_s, 250.0, places=6)
        self.assertGreaterEqual(ball.y_mm, ball.radius_mm)

    def test_partial_wall_gap(self):
        # 垂直辺 ("v",8,8) の南半分だけ壁（y=1440..1530mm）。
        walls = perimeter_walls()
        walls[("v", 8, 8)] = WallSegment(0.0, 0.5)
        field = Field(
            own_cells=frozenset(
                (x, y) for x in range(16) for y in range(16)
            ),
            walls=walls,
        )
        world = BallWorld(
            field, BallDynamicsParams(friction_per_s=0.0), seed=1
        )
        # 壁区間の外（y=1580）を東へ転がると格子点を回り込んで越えられる。
        through = world.add_ball(1300.0, 1580.0, vx_mm_s=500.0)
        # 壁区間内（y=1485）では反射する。
        blocked = world.add_ball(1300.0, 1485.0, vx_mm_s=500.0)
        for _ in range(10):
            world.step(0.05)
        self.assertGreater(through.x_mm, 8 * 180.0)
        self.assertLess(blocked.vx_mm_s, 0.0)
        self.assertLess(blocked.x_mm, 8 * 180.0)

    def test_flying_lands_and_out_of_bounds(self):
        world = BallWorld(
            self.field, BallDynamicsParams(friction_per_s=0.0), seed=1
        )
        # 飛行中は壁を越え、着弾イベント後に転がる。
        ball = world.add_ball(
            90.0, 200.0, vy_mm_s=-500.0, flying=True, flight_time_s=0.3
        )
        events = []
        for _ in range(10):
            events.extend(world.step(0.05))
        self.assertIn("landed", [e.kind for e in events])
        self.assertFalse(ball.flying)

        # 飛行のまま外周を越えると場外イベントで除去される。
        out = world.add_ball(
            90.0, 200.0, vy_mm_s=-2000.0, flying=True, flight_time_s=10.0
        )
        events = []
        for _ in range(10):
            events.extend(world.step(0.05))
        self.assertIn("out_of_bounds", [e.kind for e in events])
        self.assertNotIn(out.ball_id, world.balls)

    def test_landing_process_spawns_in_own_territory(self):
        world = BallWorld(
            self.field,
            BallDynamicsParams(landing_rate_per_s=1.0),
            seed=3,
        )
        events = []
        for _ in range(20):
            events.extend(world.step(1.0))
        spawned = [e for e in events if e.kind == "spawned"]
        # ポアソン(平均20個)。決定的シードだが幅を持って確認する。
        self.assertGreaterEqual(len(spawned), 5)
        self.assertLessEqual(len(spawned), 40)
        for event in spawned:
            cell = self.field.cell_of_mm(event.x_mm, event.y_mm)
            self.assertIn(cell, self.field.own_cells)

    def test_landing_boundary_bias(self):
        boundary = self.field.boundary_cells()

        def mean_boundary_distance(alpha):
            world = BallWorld(
                self.field,
                BallDynamicsParams(
                    landing_boundary_alpha=alpha,
                    landing_speed_mm_s=0.0,
                    landing_speed_sigma_mm_s=0.0,
                ),
                seed=7,
            )
            distances = []
            for _ in range(300):
                ball = world.spawn_landing_ball()
                cell = ball.cell()
                distances.append(
                    min(
                        abs(cell[0] - bx) + abs(cell[1] - by)
                        for bx, by in boundary
                    )
                )
            return sum(distances) / len(distances)

        self.assertLess(
            mean_boundary_distance(1.0), mean_boundary_distance(0.0)
        )

    def test_balls_in_cell_and_remove(self):
        world = BallWorld(self.field, seed=1)
        a = world.add_ball(90.0, 90.0)
        world.add_ball(100.0, 100.0)
        world.add_ball(270.0, 90.0)
        self.assertEqual(len(world.balls_in_cell((0, 0))), 2)
        world.remove_ball(a.ball_id)
        self.assertEqual(len(world.balls_in_cell((0, 0))), 1)
        self.assertEqual(
            sorted(p[0] for p in world.ball_positions_mm()),
            sorted(world.balls.keys()),
        )


if __name__ == "__main__":
    unittest.main()
