import sys
import unittest
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent.parent))

from ball_tracker import BallTracker
from eiffel_client import BallCell


@dataclass
class FakeCameraObs:
    bearing_deg: float
    distance_mm: float
    confidence: float = None


class TestEiffelUpdate(unittest.TestCase):
    def test_new_track_at_cell_center_low_confidence(self):
        tracker = BallTracker()
        tracker.update_eiffel(
            [BallCell(col=2, row=3, yellow_frac=0.5, source="sw")], now=10.0
        )
        tracks = tracker.tracks()
        self.assertEqual(len(tracks), 1)
        track = tracks[0]
        self.assertEqual(track.cell, (2, 3))
        self.assertAlmostEqual(track.x_mm, 2.5 * 180.0)
        self.assertAlmostEqual(track.y_mm, 3.5 * 180.0)
        self.assertAlmostEqual(track.confidence, 0.6)  # 0.4 + 0.4*0.5
        self.assertEqual(track.source, "eiffel")
        self.assertEqual(track.state, "pending")
        self.assertEqual(track.first_seen, 10.0)
        self.assertEqual(track.last_eiffel_seen, 10.0)
        self.assertIsNone(track.last_camera_seen)

    def test_tuple_input_and_update_same_cell(self):
        tracker = BallTracker()
        tracker.update_eiffel([(2, 3)], now=0.0)
        tracker.update_eiffel([(2, 3)], now=1.0)
        self.assertEqual(len(tracker.tracks()), 1)
        track = tracker.tracks()[0]
        self.assertEqual(track.first_seen, 0.0)
        self.assertEqual(track.last_seen, 1.0)

    def test_adjacent_cell_move_follows(self):
        tracker = BallTracker()
        tracker.update_eiffel([(2, 3)], now=0.0)
        tracker.update_eiffel([(3, 3)], now=1.0)
        self.assertEqual(len(tracker.tracks()), 1)
        self.assertEqual(tracker.tracks()[0].cell, (3, 3))

    def test_far_cell_creates_new_track(self):
        tracker = BallTracker()
        tracker.update_eiffel([(2, 3), (10, 10)], now=0.0)
        self.assertEqual(len(tracker.tracks()), 2)

    def test_covered_disappearance_removes_track(self):
        tracker = BallTracker(eiffel_timeout_s=2.0)
        tracker.update_eiffel([(2, 3)], now=0.0)
        covered = {(x, y) for x in range(8) for y in range(8)}
        # timeout 内は残る
        tracker.update_eiffel([], now=1.0, covered_cells=covered)
        self.assertEqual(len(tracker.tracks()), 1)
        # timeout 超えで除去される
        tracker.update_eiffel([], now=3.0, covered_cells=covered)
        self.assertEqual(len(tracker.tracks()), 0)

    def test_uncovered_disappearance_keeps_track(self):
        tracker = BallTracker(eiffel_timeout_s=2.0)
        tracker.update_eiffel([(10, 10)], now=0.0)
        covered = {(x, y) for x in range(8) for y in range(8)}
        tracker.update_eiffel([], now=10.0, covered_cells=covered)
        self.assertEqual(len(tracker.tracks()), 1)

    def test_recent_camera_track_survives_eiffel_disappearance(self):
        tracker = BallTracker(eiffel_timeout_s=2.0)
        tracker.update_eiffel([(2, 3)], now=0.0)
        # セル中心 (450, 630) をカメラで見る（機体は南、北向き）
        tracker.update_camera(
            [FakeCameraObs(bearing_deg=0.0, distance_mm=180.0)],
            robot_x_mm=450.0, robot_y_mm=450.0, robot_heading_deg=90.0,
            now=5.0,
        )
        covered = {(2, 3)}
        tracker.update_eiffel([], now=6.0, covered_cells=covered)
        self.assertEqual(len(tracker.tracks()), 1)


class TestCameraUpdate(unittest.TestCase):
    def test_camera_conversion(self):
        tracker = BallTracker()
        # 機体 (450,450) 北向き、左30度・360mm 先
        tracker.update_camera(
            [FakeCameraObs(bearing_deg=30.0, distance_mm=360.0)],
            robot_x_mm=450.0, robot_y_mm=450.0, robot_heading_deg=90.0,
            now=0.0,
        )
        track = tracker.tracks()[0]
        # 絶対方位120度: x=450+360*cos120=270, y=450+360*sin120
        self.assertAlmostEqual(track.x_mm, 270.0, places=6)
        self.assertAlmostEqual(track.y_mm, 450.0 + 360.0 * 0.8660254, places=4)
        self.assertEqual(track.source, "camera")
        self.assertEqual(track.cell, (1, 4))

    def test_fusion_raises_confidence_and_pulls_position(self):
        tracker = BallTracker()
        tracker.update_eiffel(
            [BallCell(col=2, row=3, yellow_frac=0.0, source="sw")], now=0.0
        )
        before = tracker.tracks()[0]
        conf_before = before.confidence
        x_before = before.x_mm  # セル中心 450
        # 実際のボールはセル中心より東 (540, 630)。機体は南から北向き。
        tracker.update_camera(
            [FakeCameraObs(bearing_deg=-26.565, distance_mm=201.246,
                           confidence=0.9)],
            robot_x_mm=450.0, robot_y_mm=450.0, robot_heading_deg=90.0,
            now=1.0,
        )
        self.assertEqual(len(tracker.tracks()), 1)
        track = tracker.tracks()[0]
        self.assertEqual(track.source, "both")
        self.assertGreater(track.confidence, conf_before)
        # 位置がカメラ観測 (540) 側へ強く寄る
        self.assertGreater(track.x_mm, x_before + 50.0)
        self.assertLess(track.x_mm, 540.0)
        self.assertEqual(track.last_camera_seen, 1.0)

    def test_camera_far_from_existing_creates_new(self):
        tracker = BallTracker(gate_mm=270.0)
        tracker.update_eiffel([(0, 0)], now=0.0)
        tracker.update_camera(
            [FakeCameraObs(bearing_deg=0.0, distance_mm=900.0)],
            robot_x_mm=90.0, robot_y_mm=90.0, robot_heading_deg=0.0,
            now=1.0,
        )
        self.assertEqual(len(tracker.tracks()), 2)


class TestSuppressionAndCandidates(unittest.TestCase):
    def test_suppressed_cell_no_new_track_until_expiry(self):
        tracker = BallTracker()
        tracker.suppress_cell((2, 3), until=100.0)
        self.assertTrue(tracker.is_suppressed((2, 3), now=50.0))
        tracker.update_eiffel([(2, 3)], now=50.0)
        self.assertEqual(len(tracker.tracks()), 0)
        # カメラ観測でも作らない（セル (2,3) 中心を見る）
        tracker.update_camera(
            [FakeCameraObs(bearing_deg=0.0, distance_mm=180.0)],
            robot_x_mm=450.0, robot_y_mm=450.0, robot_heading_deg=90.0,
            now=50.0,
        )
        self.assertEqual(len(tracker.tracks()), 0)
        # 期限切れ後は作る
        self.assertFalse(tracker.is_suppressed((2, 3), now=100.0))
        tracker.update_eiffel([(2, 3)], now=100.0)
        self.assertEqual(len(tracker.tracks()), 1)

    def test_candidates_order_by_distance_and_age(self):
        tracker = BallTracker()
        tracker.update_eiffel([(5, 0)], now=0.0)    # 遠いが古い
        tracker.update_eiffel([(2, 0)], now=50.0)   # 近いが新しい
        # now=60: 遠い方は滞留60秒で300mmボーナス
        cands = tracker.candidates(60.0, robot_x_mm=90.0, robot_y_mm=90.0)
        self.assertEqual([c.cell for c in cands], [(2, 0), (5, 0)])
        # 滞留ボーナスで順序が入れ替わる配置
        tracker2 = BallTracker()
        tracker2.update_eiffel([(2, 2)], now=0.0)   # 距離約509、滞留60秒
        tracker2.update_eiffel([(0, 2)], now=60.0)  # 距離360、滞留0
        cands2 = tracker2.candidates(60.0, robot_x_mm=90.0, robot_y_mm=90.0)
        # 509-300=209 < 360 なので古い方が先
        self.assertEqual([c.cell for c in cands2], [(2, 2), (0, 2)])

    def test_candidates_confidence_order_and_state_filter(self):
        tracker = BallTracker()
        tracker.update_eiffel(
            [BallCell(col=1, row=0, yellow_frac=0.0, source="sw"),
             BallCell(col=5, row=0, yellow_frac=1.0, source="sw")],
            now=0.0,
        )
        cands = tracker.candidates(0.0)
        self.assertEqual([c.cell for c in cands], [(5, 0), (1, 0)])
        # pending 以外は候補に出ない
        tracker.set_state(cands[0].track_id, "approaching")
        cands = tracker.candidates(0.0)
        self.assertEqual([c.cell for c in cands], [(1, 0)])

    def test_candidates_exclude_suppressed(self):
        tracker = BallTracker()
        tracker.update_eiffel([(2, 0)], now=0.0)
        tracker.suppress_cell((2, 0), until=100.0)
        self.assertEqual(tracker.candidates(10.0), [])

    def test_prune_stale_pending_only(self):
        tracker = BallTracker(stale_timeout_s=20.0)
        tracker.update_eiffel([(1, 0), (5, 0)], now=0.0)
        approaching = tracker.tracks()[1]
        tracker.set_state(approaching.track_id, "approaching")
        removed = tracker.prune(now=30.0)
        self.assertEqual(len(removed), 1)
        self.assertEqual([t.cell for t in tracker.tracks()], [(5, 0)])

    def test_get_remove(self):
        tracker = BallTracker()
        tracker.update_eiffel([(1, 0)], now=0.0)
        track_id = tracker.tracks()[0].track_id
        self.assertIsNotNone(tracker.get(track_id))
        self.assertTrue(tracker.remove(track_id))
        self.assertFalse(tracker.remove(track_id))
        self.assertIsNone(tracker.get(track_id))


if __name__ == "__main__":
    unittest.main()
