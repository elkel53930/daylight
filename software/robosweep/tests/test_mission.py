"""mission.py 状態機械の単体テスト（フェイク環境・偽時計）。"""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))

from config import RobosweepConfig
from field_map import FieldMap
from mission import Mission, MissionState, RobotObservation

sys.path.insert(0, str(Path(__file__).parent.parent.parent / "micromouse"))
from maze import Direction


class FakeTracker:
    def __init__(self):
        self.track_list = []
        self.suppressed = {}
        self.removed = []

    def candidates(self, now, robot_x_mm=None, robot_y_mm=None):
        return [t for t in self.track_list if t.state == "pending"]

    def get(self, track_id):
        for t in self.track_list:
            if t.track_id == track_id:
                return t
        return None

    def set_state(self, track_id, state):
        track = self.get(track_id)
        if track is not None:
            track.state = state

    def remove(self, track_id):
        self.removed.append(track_id)
        self.track_list = [
            t for t in self.track_list if t.track_id != track_id
        ]
        return True

    def suppress_cell(self, cell, until):
        self.suppressed[cell] = until

    def prune(self, now):
        pass

    def update_eiffel(self, balls, now, covered_cells=None):
        pass

    def update_camera(self, observations, x, y, heading, now):
        for t in self.track_list:
            t.last_camera_seen = now

    def tracks(self):
        return list(self.track_list)


class FakePatrol:
    def __init__(self, decision_cell=None):
        self.decision_cell = decision_cell

    def select_target(self, field_map, current, now=None, **kwargs):
        if self.decision_cell is None or self.decision_cell == current:
            return None
        return SimpleNamespace(
            cell=self.decision_cell, reason="patrol", score=0.0, distance=1
        )


class FakeApproach:
    params = SimpleNamespace(scoop_offset_mm=140.0)

    def __init__(self, kind="aligned"):
        self.kind = kind

    def plan(self, x, y, heading, ball_x, ball_y, field_map=None):
        return SimpleNamespace(
            kind=self.kind,
            target_heading_deg=90.0,
            move_mm=50.0,
            lateral_mm=0.0,
            longitudinal_mm=0.0,
        )


class FakeThrower:
    params = SimpleNamespace(heading_tol_deg=10.0)

    def __init__(self, throw_cell=(1, 8), ok=True):
        self.throw_cell = throw_cell
        self.ok = ok

    def evaluate(self, field_map, cell, heading, held_confirmed,
                 pose_confidence=1.0):
        return SimpleNamespace(
            ok=self.ok and held_confirmed,
            direction=Direction.NORTH,
            reasons=[] if self.ok else ["条件不足"],
            opponent_depth_mm=540.0,
        )

    def boundary_directions(self, field_map, cell):
        return [Direction.NORTH]

    def select_throw_cell(self, field_map, current, excluded=()):
        if self.throw_cell is None or self.throw_cell in excluded:
            return None
        return (self.throw_cell, Direction.NORTH, 0.0)


class FakeHold:
    def __init__(self):
        self.held = False
        self._raw_high = False
        self._low_count = 0

    @property
    def held_confirmed(self):
        return self.held and self._raw_high

    def on_pickup_success(self, now):
        self.held = True
        self._raw_high = False
        self._low_count = 0

    def on_throw(self, now):
        self.held = False

    def update_ball_raw(self, raw, now):
        if not self.held:
            return None
        if raw > 100:
            self._raw_high = True
            self._low_count = 0
            return None
        self._low_count += 1
        if self._low_count >= 2:
            self.held = False
            return "dropped"
        return None

    def hold_timed_out(self, now):
        return False

    def hold_age(self, now):
        return 0.0


class FakeEiffel:
    def __init__(self, lost=False):
        self.lost = lost
        self.units = []

    def poll_once_all(self, now):
        return {}

    def freshness_by_unit(self, now):
        return {}

    def latest_balls(self, now):
        return []

    def latest_cells_by_unit(self, now):
        return {}

    def all_lost(self, now):
        return self.lost


def make_track(track_id=1, cell=(1, 8)):
    return SimpleNamespace(
        track_id=track_id,
        cell=cell,
        x_mm=(cell[0] + 0.5) * 180.0,
        y_mm=(cell[1] + 0.5) * 180.0,
        confidence=0.8,
        source="camera",
        state="pending",
        first_seen=0.0,
        last_seen=0.0,
        last_eiffel_seen=None,
        last_camera_seen=0.0,
    )


class FakeEnv:
    """mission の Action を即時完了させる最小環境。"""

    def __init__(self, mission, cell=(0, 8)):
        self.mission = mission
        self.now = 0.0
        self.cell = cell
        self.heading = 90.0
        self.ball_raw = 10
        self.pending_done = None
        self.fail_kinds = set()
        self.actions = []

    def obs(self, camera=True):
        return RobotObservation(
            now=self.now,
            cell=self.cell,
            heading_deg=self.heading,
            x_mm=(self.cell[0] + 0.5) * 180.0,
            y_mm=(self.cell[1] + 0.5) * 180.0,
            action_done_id=(
                self.pending_done[0] if self.pending_done else None
            ),
            action_success=(
                self.pending_done[1] if self.pending_done else True
            ),
            action_error=(
                self.pending_done[2] if self.pending_done else ""
            ),
            camera_balls=(
                [SimpleNamespace(bearing_deg=0.0, distance_mm=200.0)]
                if camera else []
            ),
            ball_raw=self.ball_raw,
        )

    def step(self, dt=0.2, camera=True, complete=True):
        """1 tick 進める。complete=False なら動作を完了させない。"""
        self.now += dt
        action = self.mission.tick(self.now, self.obs(camera=camera))
        self.pending_done = None
        if action is not None:
            self.actions.append(action)
            if complete:
                success = action.kind not in self.fail_kinds
                if action.kind == "move_to_cell" and success:
                    self.cell = action.cell
                if action.kind == "turn_to" and success:
                    self.heading = action.heading_deg
                if action.kind == "pickup" and success:
                    self.ball_raw = 500
                if action.kind == "throw" and success:
                    self.ball_raw = 10
                self.pending_done = (
                    action.action_id,
                    success,
                    "" if success else "blocked",
                )
        return action

    def run_until(self, predicate, max_steps=100, **kwargs):
        for _ in range(max_steps):
            if predicate():
                return True
            self.step(**kwargs)
        return predicate()


def make_mission(tracker=None, patrol=None, approach=None, thrower=None,
                 hold=None, eiffel=None, **config_kwargs):
    config = RobosweepConfig(mission_auto_start=True, **config_kwargs)
    field_map = FieldMap(size=16, start_cell=(0, 8), confirm_count=1)
    # (1,8) を自陣地として確定させる。
    field_map.observe_wall_robot(0, 8, Direction.EAST, False)
    mission = Mission(
        config,
        field_map=field_map,
        patrol=patrol or FakePatrol(),
        tracker=tracker or FakeTracker(),
        approach=approach or FakeApproach(),
        thrower=thrower or FakeThrower(),
        hold=hold or FakeHold(),
        eiffel=eiffel if eiffel is not None else FakeEiffel(),
    )
    return mission


class TestMissionFlow(unittest.TestCase):
    def test_full_cycle_patrol_approach_pickup_carry_throw(self):
        tracker = FakeTracker()
        tracker.track_list.append(make_track())
        mission = make_mission(tracker=tracker)
        env = FakeEnv(mission)

        # INIT->CALIBRATE(GCAL)->WAIT_START->PATROL->ボール直行
        self.assertTrue(
            env.run_until(lambda: mission.stats["pickup_attempts"] >= 1)
        )
        # APPROACH(aligned)->PICKUP->CARRY->THROW->PATROL
        self.assertTrue(
            env.run_until(lambda: mission.stats["throws"] == 1)
        )
        self.assertEqual(mission.stats["pickup_successes"], 1)
        self.assertEqual(mission.stats["gcal_count"], 1)
        kinds = [a.kind for a in env.actions]
        self.assertIn("move_to_cell", kinds)
        self.assertIn("pickup", kinds)
        self.assertIn("throw", kinds)

    def test_interrupt_patrol_move_on_new_ball(self):
        tracker = FakeTracker()
        patrol = FakePatrol(decision_cell=(1, 8))
        mission = make_mission(tracker=tracker, patrol=patrol)
        env = FakeEnv(mission)

        # 巡回移動を開始させる。
        env.run_until(
            lambda: any(a.kind == "move_to_cell" for a in env.actions)
        )
        # 移動完了が届く前に新規ボールが出現した状況にする。
        env.pending_done = None
        tracker.track_list.append(make_track(cell=(0, 8)))
        action = env.step(complete=False)
        self.assertIsNotNone(action)
        self.assertEqual(action.kind, "stop")
        self.assertEqual(mission.stats["interrupts"], 1)

    def test_no_new_approach_when_remaining_short(self):
        tracker = FakeTracker()
        mission = make_mission(
            tracker=tracker, match_duration_s=40.0
        )
        env = FakeEnv(mission)
        # 競技開始まで進める。
        env.run_until(lambda: mission.state == MissionState.PATROL)
        # 残り30秒未満まで待機させる。
        env.run_until(lambda: env.now > 12.0)
        tracker.track_list.append(make_track())
        env.actions.clear()
        for _ in range(5):
            env.step()
        self.assertFalse(
            any(a.kind == "move_to_cell" for a in env.actions)
        )

    def test_ball_budget_give_up(self):
        tracker = FakeTracker()
        tracker.track_list.append(make_track(cell=(0, 8)))
        mission = make_mission(
            tracker=tracker,
            approach=FakeApproach(kind="move"),
            ball_budget_s=5.0,
        )
        env = FakeEnv(mission)
        env.run_until(lambda: mission.state == MissionState.APPROACH)
        # 予算超過まで接近を続けさせる。
        self.assertTrue(
            env.run_until(lambda: mission.stats["giveups"] == 1, max_steps=60)
        )
        self.assertIn((0, 8), tracker.suppressed)

    def test_drop_detection_returns_to_patrol(self):
        tracker = FakeTracker()
        tracker.track_list.append(make_track())
        hold = FakeHold()
        mission = make_mission(tracker=tracker, hold=hold)
        env = FakeEnv(mission)
        env.run_until(lambda: mission.stats["pickup_successes"] == 1)
        # 単発の raw 低下では落下にしない。
        env.ball_raw = 0
        env.step()
        self.assertTrue(hold.held)
        # 連続低下で落下判定し PATROL へ。
        env.step()
        self.assertFalse(hold.held)
        self.assertEqual(mission.stats["dropped"], 1)

    def test_repeated_move_failure_recovers(self):
        patrol = FakePatrol(decision_cell=(1, 8))
        mission = make_mission(patrol=patrol)
        env = FakeEnv(mission)
        env.fail_kinds = {"move_to_cell"}
        self.assertTrue(
            env.run_until(
                lambda: mission.stats["recoveries"] >= 1, max_steps=60
            )
        )
        # RECOVER の GCAL 後は PATROL へ戻る（止まらない）。
        env.fail_kinds = set()
        self.assertTrue(
            env.run_until(
                lambda: mission.state == MissionState.PATROL, max_steps=20
            )
        )

    def test_pickup_retry_then_give_up(self):
        tracker = FakeTracker()
        tracker.track_list.append(make_track(cell=(0, 8)))
        mission = make_mission(tracker=tracker, pickup_max_retries=1)
        env = FakeEnv(mission)
        env.fail_kinds = {"pickup"}
        self.assertTrue(
            env.run_until(lambda: mission.stats["giveups"] == 1, max_steps=60)
        )
        self.assertGreaterEqual(mission.stats["pickup_attempts"], 2)

    def test_finish_at_duration(self):
        mission = make_mission(match_duration_s=3.0)
        env = FakeEnv(mission)
        self.assertTrue(
            env.run_until(
                lambda: mission.state == MissionState.FINISH, max_steps=60
            )
        )


if __name__ == "__main__":
    unittest.main()
