import math
import statistics
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))

from field_gen import generate_field
from observation import (
    CameraModel,
    CameraParams,
    GyroModel,
    GyroParams,
    WallSensorModel,
    WallSensorParams,
    heading_deg,
)


class TestWallSensor(unittest.TestCase):
    def setUp(self):
        self.field = generate_field(0)

    def test_zero_noise_matches_truth(self):
        sensor = WallSensorModel(
            self.field, WallSensorParams.zero(), seed=1
        )
        left_of = {"N": "W", "W": "S", "S": "E", "E": "N"}
        right_of = {"N": "E", "E": "S", "S": "W", "W": "N"}
        for cell in [(0, 7), (3, 3), (7, 0), (15, 6)]:
            for heading in "NESW":
                obs = sensor.observe(cell, heading)
                self.assertEqual(
                    obs.front,
                    self.field.wall_exists(cell[0], cell[1], heading),
                )
                self.assertEqual(
                    obs.left,
                    self.field.wall_exists(
                        cell[0], cell[1], left_of[heading]
                    ),
                )
                self.assertEqual(
                    obs.right,
                    self.field.wall_exists(
                        cell[0], cell[1], right_of[heading]
                    ),
                )

    def test_partial_wall_misread(self):
        # 部分壁の辺を探し、その壁を向いて観測する。
        partial = self.field.partial_wall_edges()
        self.assertGreater(len(partial), 0)
        kind, a, b = sorted(partial)[0]
        if kind == "h":
            cell, heading = (a, b - 1), "N"
        else:
            cell, heading = (a - 1, b), "E"
        self.assertTrue(self.field.wall_exists(cell[0], cell[1], heading))
        sensor = WallSensorModel(
            self.field,
            WallSensorParams(flip_prob=0.0, partial_wall_flip_prob=1.0),
            seed=1,
        )
        obs = sensor.observe(cell, heading)
        self.assertFalse(obs.front)  # 部分壁を見落とす


class TestCamera(unittest.TestCase):
    def test_zero_noise_bearing_and_distance(self):
        camera = CameraModel(CameraParams.zero(), seed=1)
        # 機体 (0,0) 北向き（90度）。北東45度の位置にボール。
        balls = [(1, 500.0, 500.0), (2, 0.0, 900.0)]
        obs = camera.observe(0.0, 0.0, heading_deg("N"), balls)
        self.assertEqual(len(obs), 2)
        by_id = {o.ball_id: o for o in obs}
        self.assertAlmostEqual(by_id[2].bearing_deg, 0.0, places=6)
        self.assertAlmostEqual(by_id[2].distance_mm, 900.0, places=6)
        self.assertAlmostEqual(by_id[1].bearing_deg, -45.0, places=6)
        self.assertAlmostEqual(
            by_id[1].distance_mm, math.hypot(500, 500), places=6
        )

    def test_fov_and_range_limits(self):
        camera = CameraModel(CameraParams.zero(), seed=1)
        balls = [
            (1, 0.0, -500.0),     # 後方（視野外）
            (2, 0.0, 2500.0),     # 最大距離超え
            (3, 0.0, 50.0),       # 近距離死角
            (4, 0.0, 500.0),      # 視野内
        ]
        obs = camera.observe(0.0, 0.0, heading_deg("N"), balls)
        self.assertEqual([o.ball_id for o in obs], [4])

    def test_distance_noise_grows_with_distance(self):
        camera = CameraModel(
            CameraParams(miss_prob=0.0), seed=2
        )

        def distance_errors(distance_mm, samples=400):
            errors = []
            for _ in range(samples):
                obs = camera.observe(
                    0.0, 0.0, heading_deg("N"),
                    [(1, 0.0, distance_mm)],
                )
                errors.append(obs[0].distance_mm - distance_mm)
            return errors

        near = distance_errors(360.0)
        far = distance_errors(1800.0)
        # 距離の2乗に比例: 5倍の距離で標準偏差は約25倍。
        self.assertGreater(
            statistics.pstdev(far), 5.0 * statistics.pstdev(near)
        )
        self.assertLess(statistics.pstdev(near), 15.0)   # 0.36mで数mm級
        self.assertGreater(statistics.pstdev(far), 40.0)  # 1.8mで100mm級

    def test_bearing_noise_small(self):
        camera = CameraModel(CameraParams(miss_prob=0.0), seed=3)
        errors = []
        for _ in range(400):
            obs = camera.observe(
                0.0, 0.0, heading_deg("N"), [(1, 0.0, 1000.0)]
            )
            errors.append(obs[0].bearing_deg)
        # 方位ノイズは sigma 0.2度級。
        self.assertGreater(statistics.pstdev(errors), 0.1)
        self.assertLess(statistics.pstdev(errors), 0.35)


class TestGyro(unittest.TestCase):
    def test_drift_accumulates(self):
        gyro = GyroModel(
            GyroParams(
                initial_bias_deg_s=0.1,
                bias_growth_deg_s2=0.0,
                gcal_residual_deg_s=0.0,
            ),
            initial_angle_deg=90.0,
        )
        for _ in range(10):
            gyro.update(1.0, stationary=True)
        self.assertAlmostEqual(gyro.error_deg, 1.0, places=6)
        self.assertAlmostEqual(gyro.true_angle_deg, 90.0, places=6)

    def test_bias_growth_accelerates_drift(self):
        gyro = GyroModel(
            GyroParams(
                initial_bias_deg_s=0.0, bias_growth_deg_s2=0.01
            ),
            initial_angle_deg=0.0,
        )
        for _ in range(10):
            gyro.update(1.0, stationary=True)
        # bias が増えるため誤差は線形より速く育つ。
        self.assertGreater(gyro.error_deg, 0.0)
        self.assertAlmostEqual(gyro.bias_deg_s, 0.1, places=6)

    def test_gcal_resets_bias_but_keeps_angle(self):
        gyro = GyroModel(
            GyroParams(
                initial_bias_deg_s=0.1,
                bias_growth_deg_s2=0.0,
                gcal_residual_deg_s=0.0,
            ),
            initial_angle_deg=90.0,
        )
        gyro.update(10.0, stationary=True)
        self.assertAlmostEqual(gyro.error_deg, 1.0, places=6)
        angle_before = gyro.angle_deg
        self.assertTrue(gyro.gcal(stationary=True))
        # 積分角度自体は保持され、蓄積誤差は消えない。
        self.assertEqual(gyro.angle_deg, angle_before)
        self.assertAlmostEqual(gyro.error_deg, 1.0, places=6)
        # GCAL 後はドリフトが止まる。
        gyro.update(10.0, stationary=True)
        self.assertAlmostEqual(gyro.error_deg, 1.0, places=6)

    def test_gcal_rejected_while_moving(self):
        gyro = GyroModel(
            GyroParams(initial_bias_deg_s=0.1, bias_growth_deg_s2=0.0),
            initial_angle_deg=0.0,
        )
        self.assertFalse(gyro.gcal(stationary=False))
        self.assertAlmostEqual(gyro.bias_deg_s, 0.1, places=6)
        # 旋回中も真の角速度に bias が上乗せされて積分される。
        gyro.update(1.0, angular_rate_deg_s=90.0)
        self.assertAlmostEqual(gyro.true_angle_deg, 90.0, places=6)
        self.assertAlmostEqual(gyro.error_deg, 0.1, places=6)


if __name__ == "__main__":
    unittest.main()
