"""sim/montecarlo.py のテスト（短時間設定で指標と安全性を確認）。"""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))

import montecarlo


class TestMonteCarlo(unittest.TestCase):
    def test_single_match_completes_without_out_or_crossing(self):
        result = montecarlo.run_match(
            montecarlo.MatchConfig(seed=3, duration_s=300.0)
        )
        self.assertEqual(result.finished_state, "FINISH")
        self.assertEqual(result.out_of_bounds, 0)
        self.assertEqual(result.crossings, 0)
        self.assertGreaterEqual(result.collected, 1)
        self.assertGreaterEqual(result.throws, 1)
        self.assertGreater(result.own_ball_time_avg, 0.0)

    def test_outage_injection_still_finishes(self):
        # 両側途絶30秒を注入しても止まらず、フォールバック時間が付く。
        result = montecarlo.run_match(
            montecarlo.MatchConfig(
                seed=4, duration_s=300.0, outage_all=[(60.0, 90.0)]
            )
        )
        self.assertEqual(result.finished_state, "FINISH")
        self.assertEqual(result.out_of_bounds, 0)
        self.assertEqual(result.crossings, 0)
        self.assertGreater(result.fallback_time_s, 0.0)

    def test_reproducible_with_same_seed(self):
        config = montecarlo.MatchConfig(seed=5, duration_s=120.0)
        first = montecarlo.run_match(config)
        second = montecarlo.run_match(config)
        self.assertEqual(first.score_diff, second.score_diff)
        self.assertEqual(first.collected, second.collected)
        self.assertEqual(first.own_ball_time_avg, second.own_ball_time_avg)

    def test_montecarlo_summary(self):
        result = montecarlo.run_montecarlo(
            trials=2,
            base_seed=10,
            config=montecarlo.MatchConfig(duration_s=120.0),
        )
        self.assertEqual(result.trials, 2)
        self.assertIn("score_diff_mean", result.summary)
        self.assertIn("score_diff_p10", result.summary)
        self.assertEqual(result.summary["out_of_bounds_total"], 0.0)
        self.assertEqual(result.summary["crossings_total"], 0.0)
        self.assertIn("trials=2", result.format())


if __name__ == "__main__":
    unittest.main()
