import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))

from config import RobosweepConfig
from eiffel_client import EiffelClient
from eiffel_sim import EiffelNoiseParams, EiffelSim
from field_gen import generate_field


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class TestEiffelSim(unittest.TestCase):
    def setUp(self):
        self.field = generate_field(3)
        self.clock = FakeClock()
        self.balls = []  # (ball_id, x_mm, y_mm)

    def make_sim(self, params=None, robot_cell=None):
        return EiffelSim(
            self.field,
            lambda: list(self.balls),
            params or EiffelNoiseParams.zero(),
            clock=self.clock,
            robot_cell_provider=lambda: robot_cell,
            seed=11,
        )

    def make_client(self, sim):
        return EiffelClient(
            RobosweepConfig(), fetcher=sim.fetcher, clock=self.clock
        )

    def test_zero_noise_matches_truth_including_mirror(self):
        # 両担当領域にボールを置く（全体 (2,2) と (13,3)）。
        self.balls = [
            (1, *self.field.cell_center_mm((2, 2))),
            (2, *self.field.cell_center_mm((13, 3))),
        ]
        sim = self.make_sim()
        client = self.make_client(sim)
        self.assertEqual(
            client.poll_once_all(0.0),
            {"eiffel_sw": True, "eiffel_se": True},
        )
        ball_cells = {b.cell for b in client.latest_balls(0.0)}
        self.assertEqual(ball_cells, {(2, 2), (13, 3)})
        # 壁も真値と一致（鏡像側の東西入替が往復で戻ること）。
        for unit_name, cells in client.latest_cells_by_unit(0.0).items():
            self.assertEqual(len(cells), 64, unit_name)
            for cell in cells:
                for d in "NESW":
                    self.assertEqual(
                        cell["walls"][d],
                        self.field.wall_exists(cell["col"], cell["row"], d),
                        f"{unit_name} {cell} {d}",
                    )
                    self.assertTrue(cell["walls_valid"][d])

    def test_local_coordinates_of_mirrored_unit(self):
        # Eiffel 2 はローカル座標で出す: 全体 (13,3) -> ローカル (2,3)。
        self.balls = [(1, *self.field.cell_center_mm((13, 3)))]
        sim = self.make_sim()
        status = sim.fetch("eiffel_se", now=0.0)
        self.assertEqual(status["maze_cols"], 8)
        self.assertEqual(status["maze_rows"], 8)
        self.assertTrue(status["ready"])
        self.assertEqual(
            [(b["col"], b["row"]) for b in status["balls"]], [(2, 3)]
        )
        self.assertGreater(status["balls"][0]["yellow_frac"], 0.0)
        # ローカル壁 E は全体壁 W、ローカル壁 W は全体壁 E。
        local = {(c["col"], c["row"]): c for c in status["cells"]}
        cell = local[(2, 3)]
        self.assertEqual(
            cell["walls"]["E"], self.field.wall_exists(13, 3, "W")
        )
        self.assertEqual(
            cell["walls"]["W"], self.field.wall_exists(13, 3, "E")
        )

    def test_wall_flip_injection(self):
        params = EiffelNoiseParams.zero()
        params.wall_false_positive_prob = 1.0
        params.wall_false_negative_prob = 1.0
        params.partial_wall_error_prob = 1.0
        sim = self.make_sim(params)
        client = self.make_client(sim)
        client.poll_once_all(0.0)
        for cells in client.latest_cells_by_unit(0.0).values():
            for cell in cells:
                for d in "NESW":
                    self.assertEqual(
                        cell["walls"][d],
                        not self.field.wall_exists(
                            cell["col"], cell["row"], d
                        ),
                    )

    def test_partial_wall_error_rate_higher(self):
        # 基本誤り0・部分壁誤り1: 部分壁の辺だけ反転する。
        params = EiffelNoiseParams.zero()
        params.partial_wall_error_prob = 1.0
        sim = self.make_sim(params)
        client = self.make_client(sim)
        client.poll_once_all(0.0)
        flipped = 0
        for cells in client.latest_cells_by_unit(0.0).values():
            for cell in cells:
                for d in "NESW":
                    truth = self.field.wall_exists(
                        cell["col"], cell["row"], d
                    )
                    if self.field.is_partial_wall(cell["col"], cell["row"], d):
                        self.assertEqual(cell["walls"][d], not truth)
                        flipped += 1
                    else:
                        self.assertEqual(cell["walls"][d], truth)
        self.assertGreater(flipped, 0)

    def test_temporal_correlation(self):
        def wall_pattern(correlation):
            params = EiffelNoiseParams.zero()
            params.wall_false_positive_prob = 0.5
            params.wall_false_negative_prob = 0.5
            params.partial_wall_error_prob = 0.5
            params.temporal_correlation = correlation
            clock = FakeClock()
            sim = EiffelSim(
                self.field, lambda: [], params, clock=clock, seed=5
            )
            patterns = []
            for i in range(5):
                clock.now = i * 0.2
                status = sim.fetch("eiffel_sw")
                patterns.append(
                    tuple(
                        tuple(sorted(c["walls"].items()))
                        for c in status["cells"]
                    )
                )
            return patterns

        # 相関1: 誤り状態が保持されフレーム間で壁パターンが変わらない。
        correlated = wall_pattern(1.0)
        self.assertTrue(all(p == correlated[0] for p in correlated))
        # 相関0: 再抽選されパターンが変化する。
        independent = wall_pattern(0.0)
        self.assertTrue(any(p != independent[0] for p in independent[1:]))

    def test_outage_injection(self):
        sim = self.make_sim()
        sim.set_outage("eiffel_sw", 1.0, 2.0)
        # 途絶前は取得できる。
        sim.fetch("eiffel_sw", now=0.0)
        # 途絶中は fetcher が例外を送出する（片側のみ）。
        self.clock.now = 1.5
        with self.assertRaises(ConnectionError):
            sim.fetcher("http://eiffel-sw.local:5000/status.json", 0.3)
        with self.assertRaises(ConnectionError):
            sim.fetch("eiffel_sw")
        status = sim.fetch("eiffel_se")  # もう一方は生きている
        self.assertTrue(status["ready"])
        # 復帰後は取得できる。
        self.clock.now = 2.0
        self.assertTrue(sim.fetch("eiffel_sw")["ready"])

        # 両側途絶。
        sim.set_outage_all(3.0, 4.0)
        self.clock.now = 3.5
        for unit in ("eiffel_sw", "eiffel_se"):
            with self.assertRaises(ConnectionError):
                sim.fetch(unit)

    def test_sampling_5fps(self):
        sim = self.make_sim()
        first = sim.fetch("eiffel_sw", now=0.0)
        # 0.2秒未満の再取得は同じ last_update。
        again = sim.fetch("eiffel_sw", now=0.1)
        self.assertEqual(first["last_update"], again["last_update"])
        # 周期を越えると新しい観測になる。
        later = sim.fetch("eiffel_sw", now=0.25)
        self.assertNotEqual(first["last_update"], later["last_update"])

    def test_delay_returns_old_snapshot(self):
        params = EiffelNoiseParams.zero()
        params.delay_s = 1.0
        self.balls = [(1, *self.field.cell_center_mm((2, 2)))]
        sim = self.make_sim(params)
        status = sim.fetch("eiffel_sw", now=0.0)
        self.assertEqual(
            [(b["col"], b["row"]) for b in status["balls"]], [(2, 2)]
        )
        # ボールが移動しても、遅延ぶん古い観測が返る。
        self.balls = [(1, *self.field.cell_center_mm((4, 2)))]
        status = sim.fetch("eiffel_sw", now=0.2)
        self.assertEqual(
            [(b["col"], b["row"]) for b in status["balls"]], [(2, 2)]
        )
        # 遅延が過ぎれば新しい位置が見える。
        status = sim.fetch("eiffel_sw", now=1.2)
        self.assertEqual(
            [(b["col"], b["row"]) for b in status["balls"]], [(4, 2)]
        )

    def test_ball_misattribution_on_boundary(self):
        # セル (2,2) の東境界にまたがるボール（中心は境界から10mm）。
        x = 3 * 180.0 - 10.0
        y = 2.5 * 180.0
        self.balls = [(1, x, y)]
        params = EiffelNoiseParams.zero()
        params.ball_misattribute_prob = 1.0
        sim = self.make_sim(params)
        status = sim.fetch("eiffel_sw", now=0.0)
        self.assertEqual(
            [(b["col"], b["row"]) for b in status["balls"]], [(3, 2)]
        )
        # 誤帰属なしなら真のセル。
        sim = self.make_sim(EiffelNoiseParams.zero())
        status = sim.fetch("eiffel_sw", now=0.0)
        self.assertEqual(
            [(b["col"], b["row"]) for b in status["balls"]], [(2, 2)]
        )

    def test_ball_occlusion_by_robot(self):
        self.balls = [(1, *self.field.cell_center_mm((2, 2)))]
        params = EiffelNoiseParams.zero()
        params.ball_occlusion_miss_prob = 1.0
        # 機体がボールセル内にいると遮蔽で見落とす。
        sim = self.make_sim(params, robot_cell=(2, 2))
        self.assertEqual(sim.fetch("eiffel_sw", now=0.0)["balls"], [])
        # 機体が遠ければ見える。
        sim = self.make_sim(params, robot_cell=(0, 7))
        self.assertEqual(len(sim.fetch("eiffel_sw", now=0.0)["balls"]), 1)

    def test_ball_false_positive(self):
        params = EiffelNoiseParams.zero()
        params.ball_false_positive_prob = 1.0
        sim = self.make_sim(params)
        status = sim.fetch("eiffel_sw", now=0.0)
        self.assertEqual(len(status["balls"]), 1)

    def test_fetcher_for_and_unknown_url(self):
        sim = self.make_sim()
        fetcher = sim.fetcher_for("eiffel_se")
        self.assertTrue(fetcher("http://example.invalid/", 0.3)["ready"])
        with self.assertRaises(ValueError):
            sim.fetcher("http://example.invalid/status.json", 0.3)


if __name__ == "__main__":
    unittest.main()
