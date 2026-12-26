"""match.py / ball_catch.py のテスト(ハード・ネットワーク非依存)。"""
import copy
import io
import json
import math
import sys
import unittest
import urllib.error
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import ball_catch
import eiffel_client
import match
import recenter
from geometry import Direction
from liner_pose import LinerPose
from mission import DEFAULTS, MissionError, plan_route
from tests.test_goto_ball import _open_status

START = LinerPose(0, 7, Direction.S)
STOP_AT = 400.0  # 模擬の試合を人が止める時刻[s]


def _maze():
    """2026-12-26 に Eiffel が固定した実際の迷路(rows[y][x] = 壁のある向き)。"""
    rows = json.loads((Path(__file__).parent / "data/maze_20261226.json").read_text())
    status = _open_status(16, 8, [])
    for c in status["combined"]["cells"]:
        for d in rows[c["row"]][c["col"]]:
            c["walls"][d] = True
    return eiffel_client.snapshot_from_status(status)


MAZE = _maze()


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += s


class World:
    """ボールと時計を持つ模擬の盤面。Eiffel と Liner の両方を兼ねる。"""

    def __init__(self, balls, catches=(), gate_opens=3.0):
        self.clock = Clock()
        self.balls = {b: 0.2 for b in balls}
        self.catches = list(catches)   # catch() の結果。尽きたら成功
        self.gate_opens = gate_opens
        self.cell, self.heading = START.cell, START.heading
        self.held = None
        self.log = []
        self.later = []                # (時刻, マス)
        self.offline_until = -1.0
        self.visible = True
        self.drain = 0.0               # 電圧の下がり方[V/s]

    # --- Eiffel ---
    def lock(self, start):
        self.log.append(("lock", self.clock.t))
        return MAZE

    def observe(self):
        self.clock.sleep(3.0)
        if self.clock.t > STOP_AT:
            raise KeyboardInterrupt  # 人が止める
        if self.clock.t < self.offline_until:
            raise eiffel_client.EiffelUnavailable("test")
        for t, b in self.later:
            if t <= self.clock.t:
                self.balls[b] = 0.2
        self.later = [x for x in self.later if x[0] > self.clock.t]
        return dict(self.balls)

    # --- Liner ---
    def front(self):
        return 800 if self.clock.t < self.gate_opens else 2

    def walls_led(self, on):
        pass

    def beep(self):
        pass

    def battery_v(self):
        return 8.0 - self.clock.t * self.drain

    def drive(self, snap, pose, leg):
        assert (pose.cell, pose.heading) == (self.cell, self.heading), "姿勢の食い違い"
        assert leg.goal not in self.balls, "ボールのあるマスへ走った"
        cells = plan_route(snap, pose.cell, leg.launch, leg.goal, DEFAULTS,
                           set(self.balls))[1] if leg.segs else [pose.cell]
        assert not set(cells) & set(self.balls), "ボールのあるマスを通る"
        self.clock.sleep(8.0)
        self.cell, self.heading = leg.goal, leg.final
        self.log.append(("drive", leg.goal))
        return LinerPose(*leg.goal, leg.final)

    def approach(self, facing):
        self.clock.sleep(3.0)
        self.log.append(("approach", facing.name))
        self.heading = facing
        return self.visible

    def catch(self):
        self.clock.sleep(6.0)
        ok = self.catches.pop(0) if self.catches else True
        self.log.append(("catch", ok))
        if ok:
            d = self.heading.delta
            self.held = (self.cell[0] + d[0], self.cell[1] + d[1])
            assert self.held in self.balls and not MAZE.wm.has_wall(*self.cell, self.heading)
            del self.balls[self.held]
        return ok

    def undo(self, facing):
        self.log.append(("undo", facing.name))

    def face(self, d):
        self.heading = d

    def fire(self):
        assert self.held and self.cell[1] == 7 and self.heading == Direction.N
        self.held = None
        self.log.append(("fire", self.cell))
        return True

    def safe(self):
        self.log.append(("safe",))

    def run(self):
        m = match.Match(self, self, copy.deepcopy(DEFAULTS), START,
                        clock=self.clock, sleep=self.clock.sleep)
        with redirect_stdout(io.StringIO()):
            try:
                self.rc = m.run()
            except KeyboardInterrupt:
                self.rc = 0
        self.match = m
        return self

    def kinds(self, k):
        return [x for x in self.log if x[0] == k]


class TestMatch(unittest.TestCase):
    def test_two_balls_then_waits_until_stopped(self):
        w = World([(5, 3), (12, 2)]).run()
        self.assertEqual(w.rc, 0)
        self.assertEqual(len(w.kinds("fire")), 2)
        self.assertEqual(w.balls, {})
        start = w.match.t0
        self.assertGreaterEqual(w.kinds("lock")[0][1], start + 2.0)  # 2秒待ってから固定
        self.assertGreater(w.clock.t, STOP_AT)
        self.assertEqual(w.log[-1], ("safe",))

    def test_retry_goes_back_to_approach(self):
        w = World([(5, 3)], catches=[False, False, False, True]).run()
        self.assertEqual(len(w.kinds("approach")), 4)
        self.assertEqual(len(w.kinds("fire")), 1)

    def test_gives_up_after_three_retries(self):
        w = World([(5, 3)], catches=[False] * 9).run()
        self.assertEqual(w.rc, 1)
        self.assertEqual(len(w.kinds("catch")), 4)
        self.assertEqual(w.log[-2:], [("undo", w.kinds("undo")[0][1]), ("safe",)])

    def test_ball_rolled_away_is_chosen_again(self):
        """失敗してボールが届かない所へ動いたら、回数を使い切らず選び直す。"""
        w = World([(5, 3)], catches=[False, True])
        seen = iter([True, False])
        original = w.approach
        w.approach = lambda f: original(f) and next(seen, True)
        w.run()
        self.assertEqual(len(w.kinds("fire")), 1)
        self.assertEqual(w.match.failed, 0)

    def test_failures_add_up_over_choosing_again(self):
        w = World([(5, 3)], catches=[False] * 9)
        seen = iter([True, False] * 9)
        original = w.approach
        w.approach = lambda f: original(f) and next(seen)
        self.assertEqual(w.run().rc, 1)
        self.assertEqual(len(w.kinds("catch")), 4)

    def test_touching_second_ball_is_avoided(self):
        """隣り合う2個を1つとみなしても、1個目を運ぶ間に2個目へ当たらない。"""
        w = World([(7, 5), (7, 6), (7, 7)]).run()  # drive() がボールのマスの通過を調べる
        self.assertEqual(w.rc, 0)
        self.assertEqual(len(w.kinds("fire")), 3)

    def test_new_ball_after_waiting(self):
        w = World([])
        w.later = [(40.0, (9, 4))]
        w.run()
        self.assertEqual(len(w.kinds("fire")), 1)

    def test_eiffel_offline_is_survived(self):
        w = World([(5, 3)])
        w.offline_until = 30.0
        w.run()
        self.assertEqual(len(w.kinds("fire")), 1)

    def test_unseen_ball_is_ignored(self):
        w = World([(5, 3)])
        w.visible = False
        w.run()
        self.assertEqual(w.kinds("catch"), [])
        # 狙い直しは間をおいて行う(400秒間で高々30回)。
        self.assertLess(len(w.kinds("approach")), 30)

    def test_ignored_ball_is_tried_again(self):
        w = World([(5, 3), (12, 2)])
        seen = iter([False])
        original = w.approach
        w.approach = lambda f: original(f) and next(seen, True)
        w.run()
        self.assertEqual(len(w.kinds("fire")), 2)

    def test_ball_blocking_the_way_out_is_taken_first(self):
        w = World([(15, 6), (5, 3), (10, 5), (11, 6)]).run()
        self.assertEqual(w.rc, 0)
        self.assertGreaterEqual(len(w.kinds("fire")), 3)

    def test_stops_on_low_battery(self):
        w = World([])
        w.drain = 0.01
        self.assertEqual(w.run().rc, 2)
        self.assertLess(w.clock.t, 150)
        self.assertEqual(w.log[-1], ("safe",))

    def test_gate_must_be_seen_before_it_opens(self):
        w = World([], gate_opens=-1.0)
        with mock.patch.object(w, "front",
                               lambda: 2 if w.clock.t < 5 or w.clock.t > 9 else 800):
            w.run()
        self.assertGreater(w.match.t0, 9.0)


class TestBalls(unittest.TestCase):
    def test_ball_on_border_is_one(self):
        self.assertEqual(len(match.real_balls({(8, 6): .19, (9, 5): .33, (9, 6): .18})), 1)

    def test_noise_and_large_area_rejected(self):
        self.assertEqual(match.real_balls({(3, 3): 0.05}), [])
        self.assertEqual(match.real_balls({(0, y): 0.4 for y in range(5)}), [])

    def test_same_layout(self):
        self.assertTrue(match.same_layout([(3, 3), (9, 1)], [(9, 1), (3, 4)]))
        self.assertFalse(match.same_layout([(3, 3)], [(3, 5)]))
        self.assertFalse(match.same_layout([(3, 3)], []))

    def test_fire_leg_is_nearest_north_cell_avoiding_balls(self):
        snap = eiffel_client.snapshot_from_status(_open_status(16, 8, []))
        leg = match.choose_fire_leg(snap, LinerPose(5, 3, Direction.N), DEFAULTS, {(5, 7)})
        self.assertEqual(leg.goal[1], 7)
        self.assertNotEqual(leg.goal, (5, 7))


class FakeEiffel(match.Eiffel):
    """HTTP だけ差し替えた Eiffel。"""

    def __init__(self, closed_first=0):
        super().__init__(copy.deepcopy(DEFAULTS))
        self.n, self.locked, self.posts, self.closed = 0, False, [], closed_first

    def status(self):
        self.n += 1
        if self.n == 2:
            raise eiffel_client.EiffelUnavailable("一瞬の切断")
        s = _open_status(16, 8, [])
        s.update(last_update=str(self.n), walls_locked=self.locked)
        s["combined"]["peer_last_update"] = str(self.n)
        if self.closed > 0:
            next(c for c in s["combined"]["cells"]
                 if (c["col"], c["row"]) == (0, 7))["walls"]["S"] = True
        return s

    def _post(self, path):
        self.posts.append(path)
        self.locked = path == "/walls/lock"
        if path == "/walls/unlock":
            self.closed -= 1


class TestEiffelLock(unittest.TestCase):
    def _lock(self, ei):
        with mock.patch.object(match.time, "sleep"), redirect_stdout(io.StringIO()):
            return ei.lock(START)

    def test_lock_survives_disconnect(self):
        ei = FakeEiffel()
        self.assertFalse(self._lock(ei).wm.has_wall(0, 7, Direction.S))
        self.assertEqual(ei.posts, ["/walls/lock"])

    def test_already_locked_is_success(self):
        ei = match.Eiffel(copy.deepcopy(DEFAULTS))
        for code, ok in ((409, True), (500, False)):
            err = urllib.error.HTTPError("u", code, "m", {}, None)
            with mock.patch.object(match.urllib.request, "urlopen", side_effect=err):
                if ok:
                    ei._post("/walls/lock")
                else:
                    with self.assertRaises(eiffel_client.EiffelUnavailable):
                        ei._post("/walls/lock")

    def test_relock_when_gate_still_seen(self):
        ei = FakeEiffel(closed_first=1)
        self._lock(ei)
        self.assertEqual(ei.posts, ["/walls/lock", "/walls/unlock", "/walls/lock"])


class Rig:
    """旋回・前後移動・ボールの見え方を計算する模擬機体(BallHandler 用)。"""

    CAM_FWD = ball_catch.CAM_AHEAD_MM

    def __init__(self, ball_xy):
        self.x = self.y = self.deg = 0.0
        self.ball = ball_xy
        self.raw = 20
        self.scale = 1.0  # 距離の見積もり誤差
        self.jogs = 0
        self.sent = []
        self.ser = mock.Mock()
        self.arm = mock.Mock()

    def send(self, cmd):
        self.sent.append(cmd)

    def stop(self):
        pass

    def wait_for(self, prefix, timeout_s):
        return prefix

    def read_sen(self, timeout_s=0.5):
        return {"ball_raw": self.raw, "odo_ang": math.radians(self.deg)}

    def turn(self, link, rad, *, settle_s=0.8):
        self.deg += math.degrees(rad)

    def turn_to(self, link, deg, **_):
        self.deg = deg
        return deg

    def jog(self, link, cmd, **_):
        k, mm = cmd.split(",")
        self.jogs += 1
        mm = float(mm) * (1 if k == "JOGFWD" else -1)
        self.x += mm * math.cos(math.radians(self.deg))
        self.y += mm * math.sin(math.radians(self.deg))
        return True

    def view(self, cam, n=3):
        a = math.radians(self.deg)
        dx = self.ball[0] - self.x - self.CAM_FWD * math.cos(a)
        dy = self.ball[1] - self.y - self.CAM_FWD * math.sin(a)
        fwd = dx * math.cos(a) + dy * math.sin(a)
        left = -dx * math.sin(a) + dy * math.cos(a)
        dist = max(36.0, math.hypot(fwd, left))
        return ball_catch.BallView(
            384 - ball_catch.FOCAL_PX * left / fwd,
            self.scale * ball_catch.DIST_K / dist)


class TestBallHandler(unittest.TestCase):
    def _with(self, rig):
        for p in (mock.patch.object(recenter, "_hold_turn", rig.turn),
                  mock.patch.object(recenter, "turn_to", rig.turn_to),
                  mock.patch.object(recenter, "_jog", rig.jog),
                  mock.patch.object(ball_catch, "look_ball", rig.view),
                  mock.patch.object(ball_catch.time, "sleep"),
                  redirect_stdout(io.StringIO())):
            p.__enter__()
            self.addCleanup(p.__exit__, None, None, None)
        return ball_catch.BallHandler(rig, rig)

    def test_approach_and_undo_return_to_start(self):
        for ball in ((180, 0), (180, 45), (160, -50), (230, 30), (275, 40)):
            with self.subTest(ball=ball):
                rig = Rig(ball)
                h = self._with(rig)
                self.assertTrue(h.approach(0.0))
                self.assertLessEqual(rig.jogs, 3)
                self.assertIsNone(ball_catch.next_move(rig.view(None)))
                h.undo(0.0)
                self.assertLess(math.hypot(rig.x, rig.y), 0.5)

    def test_approach_tolerates_distance_error(self):
        for scale in (0.95, 1.05):
            rig = Rig((230, 30))
            rig.scale = scale
            self.assertTrue(self._with(rig).approach(0.0))

    def test_failed_catch_releases_spring_and_never_fires(self):
        rig = Rig((180, 0))
        h = self._with(rig)
        with mock.patch.object(h, "_wait_sucked", return_value=False), \
                mock.patch.object(h, "_save_view") as save:
            self.assertFalse(h.catch())
        self.assertEqual(rig.sent[-1], "SRV,0")
        self.assertNotIn("SRV,180", rig.sent)
        save.assert_called_once()

    def test_fan_never_reaches_half_duty(self):
        rig = Rig((180, 0))
        self._with(rig).set_fan(255)
        self.assertEqual(rig.sent, ["FAN,127"])

    def test_no_fire_without_ball(self):
        rig = Rig((180, 0))
        self.assertFalse(self._with(rig).fire())
        self.assertNotIn("SRV,180", rig.sent)

    def test_ball_left_after_fire_is_error(self):
        rig = Rig((180, 0))
        rig.raw = 200
        with self.assertRaises(MissionError):
            self._with(rig).fire()
        self.assertEqual(rig.sent[-1], "SRV,0")


if __name__ == "__main__":
    unittest.main()
