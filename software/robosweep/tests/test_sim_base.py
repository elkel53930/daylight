import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))

import sim_base
from eiffel_sim import EiffelNoiseParams
from observation import WallSensorParams


def zero_noise_config(**kwargs):
    kwargs.setdefault("eiffel_params", EiffelNoiseParams.zero())
    kwargs.setdefault("wall_sensor_params", WallSensorParams.zero())
    return sim_base.SimConfig(**kwargs)


class TestSimBase(unittest.TestCase):
    def test_ball_direct_fallback_and_recovery(self):
        # 両側途絶 20〜40秒を注入し、直行→フォールバック巡回→直行の
        # 切り替えを示す（鮮度 LOST は最終観測から3秒超で判定される）。
        config = zero_noise_config(
            seed=1,
            duration_s=90.0,
            landing_rate_per_s=0.05,
            outage_all=[(20.0, 40.0)],
        )
        result = sim_base.run_simulation(config)
        decisions = [e for e in result.log if e.event == "decision"]

        # 途絶前: Eiffel モードでボール直行している。
        self.assertTrue(
            any(
                e.reason == "ball" and e.mode == "eiffel" and e.t < 20.0
                for e in decisions
            )
        )
        # 途絶中（鮮度LOST後）: フォールバック巡回に切り替わる。
        self.assertTrue(
            any(
                e.reason == "patrol"
                and e.mode == "fallback"
                and 23.0 < e.t < 40.0
                for e in decisions
            )
        )
        self.assertGreater(result.mode_time_s.get("fallback", 0.0), 0.0)
        # 復帰後: ボール直行に戻る。
        self.assertTrue(
            any(
                e.reason == "ball" and e.mode == "eiffel" and e.t > 40.0
                for e in decisions
            )
        )
        # ループが止まらず、回収が進み、相手陣地へ入らない。
        self.assertGreaterEqual(result.collected, 1)
        self.assertEqual(result.log[-1].event, "finish")
        for entry in result.log:
            self.assertIn(entry.robot_cell, result.field.own_cells)

    def test_one_side_outage_continues(self):
        config = zero_noise_config(
            seed=1,
            duration_s=60.0,
            landing_rate_per_s=0.05,
            outages={"eiffel_sw": [(10.0, 50.0)]},
        )
        result = sim_base.run_simulation(config)
        modes = {e.mode for e in result.log}
        self.assertIn("eiffel_partial", modes)
        self.assertNotIn("fallback", modes)
        # 片側途絶中も判断・移動が続く。
        decisions = [
            e for e in result.log
            if e.event == "decision" and 15.0 < e.t < 50.0
        ]
        self.assertGreater(len(decisions), 0)
        for entry in result.log:
            self.assertIn(entry.robot_cell, result.field.own_cells)

    def test_collects_initial_balls_without_outage(self):
        config = zero_noise_config(
            seed=1, duration_s=60.0, landing_rate_per_s=0.0
        )
        result = sim_base.run_simulation(config)
        self.assertGreaterEqual(result.collected, 1)
        self.assertEqual(result.spawned, 0)

    def test_landing_balls_keep_loop_running(self):
        config = zero_noise_config(
            seed=2, duration_s=60.0, landing_rate_per_s=0.1
        )
        result = sim_base.run_simulation(config)
        self.assertGreater(result.spawned, 0)
        self.assertEqual(result.log[-1].event, "finish")
        # 着弾で増え続けても判断が続いている。
        late_decisions = [
            e for e in result.log if e.event == "decision" and e.t > 50.0
        ]
        self.assertGreater(len(late_decisions), 0)

    def test_reproducibility(self):
        config = zero_noise_config(
            seed=4, duration_s=45.0, landing_rate_per_s=0.05
        )
        a = sim_base.run_simulation(config)
        b = sim_base.run_simulation(config)
        self.assertEqual(a.collected, b.collected)
        self.assertEqual(a.final_cell, b.final_cell)
        self.assertEqual(a.reasons(), b.reasons())
        self.assertEqual(a.field.walls, b.field.walls)

    def test_default_noise_run_stays_in_own_territory(self):
        # 既定ノイズ（誤検出・見落とし込み）でも止まらず越境しない。
        config = sim_base.SimConfig(
            seed=2, duration_s=60.0, landing_rate_per_s=0.05
        )
        result = sim_base.run_simulation(config)
        self.assertEqual(result.log[-1].event, "finish")
        for entry in result.log:
            self.assertIn(entry.robot_cell, result.field.own_cells)


if __name__ == "__main__":
    unittest.main()
