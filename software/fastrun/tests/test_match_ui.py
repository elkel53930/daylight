"""match_ui.py のテスト(画面・機体なし)。"""
import re
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import match_ui

FAKE = ("import signal,sys,time\n"
        "def f(*_):\n    print('中断しました', flush=True); sys.exit(130)\n"
        "signal.signal(signal.SIGTERM, {handler})\n"
        "print('電圧 7.90V', flush=True)\n"
        "print('[match   0.0s] ゲートが開きました。競技開始', flush=True)\n"
        "print('[match  52.7s] 発射(1個目)', flush=True)\n"
        "time.sleep({life})\n")


class FakeClient:
    """ui_server の代わり。ブザーに接続を奪われる動きも再現する。"""
    script = []          # get_buttons の戻り値の列。最後の値を続ける

    def connect(self, priority):
        pass

    def disconnect(self):
        pass

    def play(self, melody):
        pass

    def display(self, image):
        assert image.size == (96, 64)

    def get_buttons(self):
        b = FakeClient.script.pop(0) if len(FakeClient.script) > 1 else FakeClient.script[0]
        if b == "PREEMPTED":
            raise ConnectionError(b)
        return {"left": "pressed" if b == "L" else "released",
                "right": "pressed" if b == "R" else "released"}


class TestMatchUi(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        for p in (mock.patch.object(match_ui, "_HERE", Path(tmp.name)),
                  mock.patch.dict(sys.modules, ui_client=mock.Mock(UIClient=FakeClient)),
                  mock.patch.object(match_ui, "halt_robot")):
            m = p.start()
            self.addCleanup(p.stop)
        self.halt = m

    def start(self, life=30, handler="f"):
        m = match_ui.MatchProcess(
            [sys.executable, "-c", FAKE.format(life=life, handler=handler)])
        self.addCleanup(m.stop)
        end = time.monotonic() + 5
        while not m.status.fired and time.monotonic() < end:
            time.sleep(0.02)
        return m

    def test_always_starts_from_start_cell_waiting_for_gate(self):
        self.assertEqual(match_ui.COMMAND[-4:], ["--start", "0,7", "--dir", "S"])
        self.assertNotIn("--now", match_ui.COMMAND)

    def test_button_stops_match_even_after_preemption(self):
        m = self.start()
        # 起動に使ったボタンが押されたままでも止めない。奪われた後の押下は効く。
        FakeClient.script = ["R", "R", "-", "PREEMPTED", "-", "L"]
        match_ui.run_once(match_ui.Panel(), m)
        self.assertFalse(m.running())
        self.assertEqual((m.status.reason, m.status.fired), ("STOPPED", 1))
        self.assertEqual(FakeClient.script, ["L"])
        self.halt.assert_not_called()

    def test_forced_stop_halts_robot(self):
        m = self.start(handler="signal.SIG_IGN")
        with mock.patch.object(match_ui, "STOP_WAIT_S", 0.2):
            m.stop()
        self.assertFalse(m.running())
        self.halt.assert_called_once()

    def test_stops_when_buttons_are_lost(self):
        m = self.start()
        FakeClient.script = ["PREEMPTED"]
        with mock.patch.object(match_ui, "UI_LOST_S", 0.2):
            match_ui.run_once(match_ui.Panel(), m)
        self.assertFalse(m.running())
        self.assertEqual(m.status.reason, "BUTTON LOST")

    def test_after_stop_left_is_menu_and_right_is_again(self):
        m = self.start(life=0)
        for script, again in ((["L", "-", "L"], False), (["L", "-", "R"], True)):
            FakeClient.script = script
            self.assertEqual(match_ui.ask_again(match_ui.Panel(), m), again)

    def test_reasons(self):
        for line, want in (
                ("Eiffel に接続できません: x", "NO EIFFEL"),
                ("電圧または通信が正常ではありません: None", "NO MOTOR MCU"),
                ("電圧または通信が正常ではありません: {'vbatt': 9.0}", "BATTERY NG"),
                ("[match 9.0s] 中止: 電池が 6.60V です。充電してください(発射 1個)", "LOW BATTERY"),
                ("[match 9.0s] 中止: 走行に失敗しました(衝突=(3, 160.0, 0.1))。ログ: x", "HIT WALL"),
                ("[match 9.0s] 中止: 走行に失敗しました(衝突=None)。ログ: x", "DRIVE TIMEOUT"),
                ("[match 9.0s] 中止: recenter 失敗(両軸とも補正できず): {}", "LOST POSITION"),
                ("[match 9.0s] 中止: 発射後もボールが残っています", "BALL STUCK"),
                ("[match 9.0s] やり直してもキャッチできないので終了します", "CATCH FAIL"),
                ("serial.serialutil.SerialException: could not open port", "NO MOTOR MCU"),
                ("ZeroDivisionError: division by zero", "ERROR"),
                ("[match 9.0s] 中止: 何か", "ERROR")):
            s = match_ui.Status()
            s.feed(line, 0)
            self.assertEqual((s.reason, s.trouble), (want, True), line)
            self.assertTrue(s.advice)

    def test_every_abort_has_its_own_message(self):
        """MissionError を増やしたら、画面の表示も用意する。"""
        root = Path(match_ui.__file__).parent
        for name in ("match.py", "ball_catch.py"):
            for msg in re.findall(r'raise MissionError\(f?"([^"]*)"', (root / name).read_text()):
                s = match_ui.Status()
                s.feed("[match 9.0s] 中止: " + msg, 0)
                self.assertNotEqual(s.reason, "ERROR", msg)

    def test_progress_and_planning_lines_are_not_reasons(self):
        s = match_ui.Status()
        for line, state in (
                ("[match 9.0s] ボール(15, 4) → 停止マス(14, 4)(14マス)", "BALL 15,4"),
                ("[plan] ボール(3, 3) は後回し: 北端へ行ける経路がありません", "BALL 15,4"),
                ("[eiffel] http://eiffel1:5000/status.json へ接続できません: x", "WAIT EIFFEL"),
                ("[match 9.0s] ボールを待っています", "WAIT BALL")):
            s.feed(line, 0)
            self.assertEqual((s.state, s.reason), (state, ""), line)

    def test_silent_exit_is_reported(self):
        m = match_ui.MatchProcess([sys.executable, "-c", "raise SystemExit(7)"])
        FakeClient.script = ["-"]
        match_ui.run_once(match_ui.Panel(), m)
        self.assertEqual((m.status.reason, m.status.advice), ("CRASHED", "exit code 7"))


if __name__ == "__main__":
    unittest.main()
