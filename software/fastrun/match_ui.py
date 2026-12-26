#!/usr/bin/env python3
"""match_ui.py — 本体の画面とボタンで match.py を動かす(default_app のメニューから起動)。

起動すると必ず (0,7) 南向き・スタートゲート待ちから始める。
  動作中:   左右どちらのボタンでも停止(持ち上げて止めるとき用)
  停止後:   左 = メニューへ戻る / 右 = もう一度最初から(スタート位置に置いてから押す)

match.py は別プロセスで動かし、止めるときは SIGTERM(車輪・ファンを止めて終了する)。
応答がなければ強制終了し、ここから直接モーターを止める。ブザー(notify.py)が画面と
ボタンの接続を一時的に奪うため、切れたらつなぎ直す。つながらない間は止める手段が
なくなるので、長く続いたら試合を止める。
"""
from __future__ import annotations

import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Optional

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE.parent / "ui"))

COMMAND = [sys.executable, "-u", str(_HERE / "match.py"), "--start", "0,7", "--dir", "S"]
PRIORITY = 20
POLL_S = 0.05
PAGE_S = 2.0         # 異常終了の画面を切り替える間隔
UI_LOST_S = 5.0      # 画面・ボタンとつながらないまま、この時間続いたら試合を止める
STOP_WAIT_S = 5.0    # SIGTERM から強制終了までの待ち時間
FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"

# match.py の出力 → 画面の文字(画面に日本語フォントがないため英字)。上から順に調べる。
_STATES = [
    (r"ゲートが見えません", "CLOSE GATE"),
    (r"ゲートを確認", "WAIT GATE"),
    (r"競技開始", "START!"),
    (r"壁を固定しました", "WALLS OK"),
    (r"ボール\((\d+), (\d+)\) →", r"BALL \1,\2"),
    (r"キャッチ失敗\((\d+)回目\)", r"MISS \1"),
    (r"キャッチ成功", "CAUGHT"),
    (r"発射位置 \((\d+), (\d+)\)", r"FIRE AT \1,\2"),
    (r"\] 発射\((\d+)個目\)", "FIRED"),
    (r"ボールを待っています", "WAIT BALL"),
    (r"ふさがれています", "BLOCKED"),
]
# 動かずに待っている状態(異常ではないが、理由を知らせる)。
_WAITS = [
    (r"^\[eiffel\] スタートの前がまだ壁|^\[eiffel\] 2号機の固定", "RELOCK WALL"),
    (r"^\[eiffel\] (http|/walls)|Eiffel を待っています", "WAIT EIFFEL"),
]

# 終了・停止の理由 → (見出し, 対処)。上から順に調べ、どれでもなければ ERROR と内容を出す。
_REASONS = [
    (r"Eiffel に接続できません", "NO EIFFEL", "check eiffel1"),
    (r"電池が", "LOW BATTERY", "charge it"),
    (r"電圧または通信.*None", "NO MOTOR MCU", "check USB/power"),
    (r"電圧または通信", "BATTERY NG", "need 6.7-8.5V"),
    (r"すでに動いています", "ALREADY RUN", "stop the other"),
    (r"ジャイロの校正", "GYRO NG", "keep it still"),
    (r"走行に失敗.*衝突=\(", "HIT WALL", "put it back"),
    (r"走行に失敗", "DRIVE TIMEOUT", "put it back"),
    (r"recenter 失敗", "LOST POSITION", "wall not seen"),
    (r"向けません|旋回に失敗|向きを読めません", "TURN FAIL", "check wheels"),
    (r"前後移動", "MOVE FAIL", "check wheels"),
    (r"やり直してもキャッチできない", "CATCH FAIL", "missed 4 times"),
    (r"リロードサーボ", "SERVO FAIL", "check launcher"),
    (r"発射後もボールが", "BALL STUCK", "check launcher"),
    (r"ボールセンサ|SANG", "NO MOTOR MCU", "check USB/power"),
    (r"到達不能|経路|範囲外", "NO ROUTE", "check walls"),
    (r"combined|cell の形|迷路 dict", "EIFFEL DATA NG", "check eiffel1"),
    (r"SerialException|could not open port", "NO MOTOR MCU", "check USB/power"),
]
# 終了を知らせる行。経路の検討中などに出る似た文字を、理由と取り違えないため。
_FATAL = re.compile(r"中止: |終了します$|^Eiffel に接続できません|^電圧または|すでに動いています$"
                    r"|^ジャイロの校正に失敗|^[\w.]*(Error|Exception|Unavailable)\b")


class Status:
    """match.py の出力から読み取った、画面に出す状態。"""

    def __init__(self) -> None:
        self.state = "PREPARING"
        self.reason = ""      # 終わった理由の見出し
        self.advice = ""      # 対処
        self.trouble = False  # 人が止めたのではなく、自分で止まった
        self.fired = 0
        self.started: Optional[float] = None
        self.volt = ""

    def feed(self, line: str, now: float) -> None:
        if _FATAL.search(line):
            if not self.reason:
                self.trouble = True
                self.reason, self.advice = next(
                    ((title, advice) for p, title, advice in _REASONS if re.search(p, line)),
                    ("ERROR", re.sub(r"[^ -~]+", "", line)[-16:].strip() or "see log"))
            return
        for pattern, text in _WAITS:
            if re.search(pattern, line):
                self.state = text
                return
        if m := re.match(r"電圧 ([\d.]+)V", line):
            self.volt = m[1]
        for pattern, text in _STATES:
            if m := re.search(pattern, line):
                self.state = m.expand(text)
                if text == "FIRED":
                    self.fired = int(m[1])
                if text == "START!":
                    self.started = now
                return


class MatchProcess:
    """match.py の起動・停止。"""

    def __init__(self, command=COMMAND) -> None:
        self.status = Status()
        self.elapsed: Optional[float] = None
        log_dir = _HERE / "logs"
        log_dir.mkdir(exist_ok=True)
        self._log = open(log_dir / f"match_{time.strftime('%Y%m%d_%H%M%S')}.txt", "wb")
        self._proc = subprocess.Popen(command, stdout=subprocess.PIPE,
                                      stderr=subprocess.STDOUT, cwd=_HERE)
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self) -> None:
        with self._log:
            for raw in self._proc.stdout:
                self._log.write(raw)
                self._log.flush()
                self.status.feed(raw.decode("utf-8", "replace").strip(), time.monotonic())

    def running(self) -> bool:
        return self._proc.poll() is None

    def returncode(self) -> Optional[int]:
        return self._proc.returncode

    def seconds(self) -> Optional[int]:
        """競技開始からの秒数。止まった後は止まった時点のまま。"""
        if self.status.started is None:
            return None
        if self.running() or self.elapsed is None:
            self.elapsed = time.monotonic() - self.status.started
        return int(self.elapsed)

    def stop(self) -> None:
        if self.running():
            self._proc.terminate()
            try:
                self._proc.wait(STOP_WAIT_S)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait()
                halt_robot()
        self._reader.join(1.0)


def halt_robot() -> None:
    """match.py を強制終了したとき、車輪・ファンを止め、バネを緩める。"""
    try:
        from mob_link import MobLink
        with MobLink() as link:
            for cmd in ("", "MOT,0,0", "FAN,0", "SRV,0", "WALL,0"):
                link.send(cmd)
    except Exception as e:
        print(f"直接の停止に失敗: {e}")


class Panel:
    """画面とボタン。接続が切れても自動でつなぎ直す。"""

    def __init__(self) -> None:
        self._client = None
        self._shown = None
        self._armed = False   # 一度離されたのを見るまで、押されていても無視する
        self.last_ok = time.monotonic()

    def _connect(self):
        if self._client is None:
            from ui_client import UIClient
            client = UIClient()
            client.connect(priority=PRIORITY)
            self._client = client
            self._shown = None
        return self._client

    def _drop(self) -> None:
        if self._client is not None:
            self._client.disconnect()
            self._client = None

    def lost_s(self) -> float:
        return time.monotonic() - self.last_ok

    def ignore_held(self) -> None:
        """今押されているボタンを、次の画面の操作とみなさない。"""
        self._armed = False

    def poll(self) -> Optional[str]:
        """新しく押されたボタン("left"/"right")。なければ None。"""
        try:
            buttons = self._connect().get_buttons()
        except (OSError, ConnectionError):
            self._drop()
            return None
        self.last_ok = time.monotonic()
        down = [k for k in ("left", "right") if buttons.get(k, "released") != "released"]
        if not down:
            self._armed = True
            return None
        if not self._armed:
            return None
        self._armed = False
        return down[0]

    def play(self, melody: str) -> None:
        try:
            self._connect().play(melody)
        except (OSError, ConnectionError):
            self._drop()

    def show(self, *lines: str, trouble: bool = False) -> None:
        if lines == self._shown and self._client is not None:
            return
        try:
            self._connect().display(render(lines, trouble))
            self._shown = lines
        except (OSError, ConnectionError):
            self._drop()

    def close(self) -> None:
        self._drop()


def render(lines, trouble: bool = False):
    """1行目を見出しとして描く。trouble なら見出しを赤地にし、1行だけなら大きな×を出す。"""
    from PIL import Image, ImageDraw, ImageFont
    image = Image.new("RGB", (96, 64), (0, 0, 0))
    draw = ImageDraw.Draw(image)
    if trouble and len(lines) == 1:
        for x0, x1 in ((26, 70), (70, 26)):
            draw.line((x0, 3, x1, 43), fill=(255, 0, 0), width=11)
        size = 15
        while draw.textlength(lines[0], font=ImageFont.truetype(FONT_PATH, size)) > 96:
            size -= 1
        draw.text((48, 56), lines[0], fill=(255, 255, 255), anchor="mm",
                  font=ImageFont.truetype(FONT_PATH, size))
        return image
    if trouble:
        draw.rectangle((0, 0, 95, 15), fill=(220, 0, 0))
    for i, text in enumerate(lines):
        size = 13 if i == 0 else 10
        font = ImageFont.truetype(FONT_PATH, size)
        while draw.textlength(text, font=font) > 96 and size > 7:
            size -= 1
            font = ImageFont.truetype(FONT_PATH, size)
        color = (255, 255, 0) if i == 0 and not trouble else (255, 255, 255)
        draw.text((0, 0 if i == 0 else 4 + 12 * i), text, fill=color, font=font)
    return image


def run_once(panel, match) -> None:
    """1試合。終わるか、ボタンで止めるまで。"""
    panel.ignore_held()
    while match.running():
        s, t = match.status, match.seconds()
        panel.show(s.state, f"{s.volt or '-'}V" if t is None else f"{t}s  balls {s.fired}",
                   "", "", "ANY BTN: STOP")
        if panel.poll():
            match.status.reason = "STOPPED"
            panel.show("STOPPING")
            break
        if panel.lost_s() > UI_LOST_S:
            match.status.reason = "BUTTON LOST"
            match.status.advice = "check ui_server"
            match.status.trouble = True
            break
        time.sleep(POLL_S)
    match.stop()
    if not match.status.reason:  # 理由を出さずに終わった
        match.status.reason = "CRASHED"
        match.status.advice = f"exit code {match.returncode()}"
        match.status.trouble = True


def ask_again(panel, match) -> bool:
    """結果を出し、もう一度なら True、メニューへ戻るなら False。"""
    panel.ignore_held()
    s, t = match.status, match.seconds()
    if s.trouble:
        panel.play("ggg   ccc")
    began = time.monotonic()
    while True:
        # 異常のときは、離れていても分かる大きな×と、対処の画面を交互に出す。
        if s.trouble and int((time.monotonic() - began) / PAGE_S) % 2 == 0:
            panel.show(s.reason, trouble=True)
        else:
            panel.show(s.reason, s.advice,
                       f"balls {s.fired}" + ("" if t is None else f"  {t}s"),
                       "R: AGAIN(0,7 S)", "L: MENU", trouble=s.trouble)
        pressed = panel.poll()
        if pressed:
            return pressed == "right"
        time.sleep(POLL_S)


def main() -> int:
    def quit_(*_):
        raise SystemExit(0)
    signal.signal(signal.SIGTERM, quit_)
    panel = Panel()
    match = None
    try:
        while True:
            panel.last_ok = time.monotonic()
            match = MatchProcess()
            run_once(panel, match)
            if not ask_again(panel, match):
                return 0
    finally:
        if match is not None:
            match.stop()
        panel.close()


if __name__ == "__main__":
    raise SystemExit(main())
