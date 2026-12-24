"""robosweep_app.py のテスト（仮想時計・仮想機体・仮想 Eiffel）。"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

_ROBOSWEEP = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROBOSWEEP / "tools"))
sys.path.insert(0, str(_ROBOSWEEP / "sim"))
sys.path.insert(0, str(_ROBOSWEEP))

from config import RobosweepConfig
from app_sim import make_sim_run
from eiffel_sim import EiffelNoiseParams
from field_gen import FULL_WALL, Field
from maze import Direction, WallState
from mission import MissionState
from robosweep_app import OledUI, heading_from_deg


class FakeUI:
    def __init__(self, abort_after=None, go=True):
        self.abort_after, self.go = abort_after, go
        self.polls = 0
        self.played = []
        self.at_go = None

    def wait_go(self):
        if self.at_go:
            self.at_go()
        return self.go

    def abort_requested(self):
        self.polls += 1
        return self.abort_after is not None and self.polls > self.abort_after

    def show_run(self, run):
        pass

    def play(self, melody):
        self.played.append(melody)


def open_field(walls=()):
    """自陣に内壁が無いフィールド。境界の壁も無い（迷路を借りる実機テスト相当）。"""
    return Field(
        own_cells=frozenset((x, y) for x in range(16) for y in range(8)),
        walls={key: FULL_WALL for key in walls},
    )


class TestPatrolRun(unittest.TestCase):
    def make(self, *, ui=None, seed=1, duration=60.0, start_deg=270.0, **kwargs):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.log_path = Path(d.name) / "s.jsonl"
        config = RobosweepConfig(match_duration_s=duration, start_heading_deg=start_deg)
        kwargs.setdefault("noise", EiffelNoiseParams.zero())
        run = make_sim_run(config, ui or FakeUI(), self.log_path, seed=seed, **kwargs)
        self.addCleanup(run.logger.close)
        return run

    def events(self, name):
        records = [json.loads(x) for x in
                   self.log_path.read_text(encoding="utf-8").splitlines()]
        return [r for r in records if r["event"] == name]

    def assert_pose_consistent(self, run):
        self.assertEqual(run.cell, run.base.current_cell)
        self.assertEqual(run.navigator.pose.heading, run.base.heading)

    def test_patrols_random_fields_without_crash(self):
        for seed in range(4):  # 壁へ当たれば SimulationCrash で落ちる
            run = self.make(seed=seed, ball_cells=[], duration=120.0,
                            noise=EiffelNoiseParams())
            self.assertEqual(run.run(), MissionState.FINISH)
            self.assertGreater(len(set(run.base.visited)), 20)
            self.assert_pose_consistent(run)
            self.assertEqual(run.base.trace[-1], "MOT,0,0")
            self.assertFalse(run.base.wall_led_enabled)

    def test_goes_to_ball_and_stops_one_cell_short(self):
        run = self.make(field=open_field(), ball_cells=[(0, 3)], duration=20.0)
        run.run()
        first = self.events("ball_reached")[0]
        self.assertEqual(first["target"], [0, 3])
        self.assertEqual((first["cell"], first["heading"]), ([0, 4], "SOUTH"))
        self.assertNotIn((0, 3), run.base.visited)

    def test_never_crosses_boundary_even_without_wall(self):
        run = self.make(field=open_field(), ball_cells=[], duration=300.0, start_deg=90.0)
        run.run()
        self.assertEqual(max(y for _, y in run.base.visited), 7)
        self.assertGreater(max(x for x, _ in run.base.visited), 7)

    def test_eiffel_outage_falls_back_to_sensors(self):
        run = self.make(ball_cells=[])
        run.eiffel_sim.set_outage_all(0.0, 1e6)
        self.assertEqual(run.run(), MissionState.FINISH)
        self.assertGreater(len(set(run.base.visited)), 10)
        self.assertEqual(len(self.events("map_timeout")), 1)

    def test_waits_until_whole_map_is_confirmed(self):
        # 2台が共有する col7/8 の辺だけが確定した時点で走り出さない。
        run = self.make(field=open_field(), ball_cells=[], duration=5.0)
        run.run()
        self.assertEqual(self.events("map_ready")[0]["own_cells"], 128)

    def test_one_dead_unit_does_not_block_start(self):
        run = self.make(field=open_field(), ball_cells=[], duration=5.0)
        run.eiffel_sim.set_outage("eiffel_se", 0.0, 1e6)
        run.run()
        self.assertEqual(self.events("map_ready")[0]["own_cells"], 72)  # col7 の東辺も見えるので col8 まで

    def test_front_sensor_stops_robot_when_map_misses_wall(self):
        # (0,7) の南に壁があるのに、Eiffel は開放と報告する。
        run = self.make(field=open_field(), ball_cells=[(0, 3)], duration=20.0)
        run.base.maze.set_wall(0, 7, Direction.SOUTH, WallState.WALL)
        self.assertEqual(run.run(), MissionState.FINISH)
        self.assertEqual(run.field_map.wall(0, 7, Direction.SOUTH), WallState.WALL)
        self.assertTrue(self.events("ball_reached"))  # 迂回して着く

    def test_no_eiffel_access_before_start(self):
        ui = FakeUI()
        run = self.make(ui=ui, ball_cells=[], duration=5.0)
        fetches = []
        for unit in run.eiffel.units:
            original = unit._fetcher
            unit._fetcher = lambda *a, f=original: fetches.append(a) or f(*a)
        ui.at_go = lambda: self.assertEqual(fetches, [])
        run.run()
        self.assertTrue(fetches)

    def test_abort_stops_motors(self):
        run = self.make(ui=FakeUI(abort_after=10), ball_cells=[])
        self.assertEqual(run.run(), MissionState.SAFE_STOP)
        self.assertEqual(run.base.trace[-2:], ["ESTOP", "MOT,0,0"])
        self.assertLess(run._clock(), 60.0)

    def test_quit_before_start_does_not_move(self):
        run = self.make(ui=FakeUI(go=False))
        self.assertEqual(run.run(), MissionState.SAFE_STOP)
        self.assertEqual(run.base.visited, [(0, 7)])

    def test_low_battery_and_dead_sensor_stop(self):
        run = self.make()
        run.base.battery_v = 6.0
        self.assertEqual(run.run(), MissionState.SAFE_STOP)
        self.assertIn("battery", run.message)
        run = self.make()
        run.base.read_sensors = lambda: None
        self.assertEqual(run.run(), MissionState.SAFE_STOP)
        self.assertIn("SEN", run.message)

    def test_same_observation_is_counted_once(self):
        run = self.make(field=open_field(), ball_cells=[])
        for _ in range(10):
            run._update_map()  # 時計が進まないので観測は1つだけ
        self.assertEqual(len(run.field_map.own_cells()), 1)

    def test_distance_scale_applies_to_command(self):
        run = self.make(field=open_field(), ball_cells=[])
        run.config.drive_distance_scale = 1.05
        run.base.stop_at = lambda v, a, d: setattr(self, "commanded", d)
        run._forward_one_cell((0, 6))
        self.assertAlmostEqual(self.commanded, 189.0)

    def test_heading_from_deg(self):
        self.assertEqual(heading_from_deg(-90.0), Direction.SOUTH)
        with self.assertRaises(ValueError):
            heading_from_deg(45.0)


class FakeClient:
    def __init__(self, buttons):
        self.buttons = list(buttons)
        self.priority = None

    def connect(self, priority):
        self.priority = priority

    def display(self, img):
        pass

    def get_buttons(self):
        b = self.buttons.pop(0) if len(self.buttons) > 1 else self.buttons[0]
        if b is None:
            raise ConnectionError("preempted")
        left, right = b
        return {"left": left, "right": right}


UP, DOWN = "released", "pressed"


class TestOledUI(unittest.TestCase):
    def make(self, buttons):
        self.now = 0.0
        self.client = FakeClient(buttons)

        def sleep(s):
            self.now += s

        return OledUI(self.client, clock=lambda: self.now, sleep=sleep)

    def test_priority_and_held_button_is_not_a_press(self):
        # メニューで押した R が押されたままでも、離すまで開始しない。
        ui = self.make([(UP, DOWN), (UP, DOWN), (UP, UP), (DOWN, UP)])
        self.assertEqual(self.client.priority, 20)
        self.assertFalse(ui.wait_ready())

    def test_right_starts_and_clears_previous_abort(self):
        ui = self.make([(DOWN, UP), (UP, UP), (UP, DOWN), (UP, UP)])
        self.assertTrue(ui.abort_requested())
        self.assertTrue(ui.wait_go())
        self.now += 1.0
        self.assertFalse(ui.abort_requested())

    def test_lost_connection_aborts_run_and_leaves_menu_wait(self):
        ui = self.make([None])
        results = []
        for _ in range(ui.MAX_BUTTON_FAILURES):
            self.now += 1.0
            results.append(ui.abort_requested())
        self.assertEqual(results, [False] * (len(results) - 1) + [True])
        self.assertFalse(self.make([None]).wait_ready())


if __name__ == "__main__":
    unittest.main()
