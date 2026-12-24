#!/usr/bin/env python3
"""ロボスイープ実機アプリ（骨格: Eiffel 接続 → 地図取得 → 巡回／ボール直行）。

実機:
    python3 robosweep_app.py
シミュレーション（ハードウェア・Eiffel 不要、仮想時計なので数秒で終わる）:
    python3 robosweep_app.py --sim 1 --no-ui --autostart

操作（ui_server がある場合）:
    R: 準備（GCAL）→ もう一度 R で開始      L: 中断／終了
ui_server が無い場合はコンソールで Enter 開始 / Ctrl+C 中断。

いまの範囲と割り切り:
- 回収・投擲はしない。ボールの1セル手前で止まって正対し、記録と音で知らせる
  （接近制御なしでボールのセルへ入ると、押して動かしてしまうため）。
  mission.py の状態機械との接続は、カメラとアームをつなぐ段階で行う。
- 1セルごとに停止し、前壁センサで確かめてから進む。地図が誤っていても
  壁へ走り込まないことを速さより優先する。
- 境界（既定 row7/8 間）は壁が無くても越えない。
- 巡回の「確認済み」は機体が実際に通ったセルだけにする。Eiffel が空と
  見たセルも含めると全セルが同点になり、隣の2セルを往復するだけになる。
- Eiffel への接続は開始操作の後に始める（規定4-3: 開始前の地図取得禁止）。
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Set, Tuple

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE.parent / "ui"))
sys.path.insert(0, str(_HERE.parent / "micromouse"))
sys.path.insert(0, str(_HERE / "tools"))
sys.path.insert(0, str(_HERE))

from config import RobosweepConfig  # noqa: E402  (micromouse の config より先)
from eiffel_client import EiffelClient, Freshness  # noqa: E402
from errors import AbortRequested, MobileBaseError  # noqa: E402
from explorer import WallObservation, observation_to_absolute  # noqa: E402
from field_map import Cell, EdgeKey, FieldMap, edge_key  # noqa: E402
from maze import Direction, Pose, WallState  # noqa: E402
from mission import MissionState  # noqa: E402
from navigator import Navigator  # noqa: E402
from patrol import PatrolPolicy  # noqa: E402
from session_log import SessionLogger, ball_count, load, summarize  # noqa: E402
from wall_detector import SensorFrame, WallDetector  # noqa: E402
from _common import output_path  # noqa: E402

MELODY_START = "ceg"
MELODY_BALL = "GG"
MELODY_FINISH = "CCGG"
MELODY_ERROR = "CcCc"

PRE_MOVE_WARNING_S = 1.0   # 動き出す前に音で知らせてから待つ時間
UNREACHABLE_EXCLUDE_S = 10.0
IDLE_WAIT_S = 0.2

_TURN_RAD = {1: -math.pi / 2, 2: math.pi, 3: math.pi / 2}  # 時計回り90度の回数 → 左が正


def heading_from_deg(deg: float) -> Direction:
    """0=東・反時計回り正の角度を方位へ。90度刻み以外は設定ミスとして弾く。"""
    table = {0: Direction.EAST, 90: Direction.NORTH,
             180: Direction.WEST, 270: Direction.SOUTH}
    if deg % 360 not in table:
        raise ValueError(f"start_heading_deg は 90 度刻みで指定する: {deg}")
    return table[deg % 360]


class PatrolRun:
    """1回の走行。base は MobileBase か、同じインターフェースのシミュレータ。"""

    def __init__(
        self,
        config: RobosweepConfig,
        base,
        eiffel: EiffelClient,
        ui,
        logger: SessionLogger,
        *,
        threaded_poll: bool = True,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ):
        self.config = config
        self.base = base
        self.eiffel = eiffel
        self.ui = ui
        self.logger = logger
        self._threaded_poll = threaded_poll
        self._clock = clock
        self._sleep = sleep

        self.field_map = FieldMap(
            size=config.field_size,
            start_cell=config.start_cell,
            confirm_count=config.map_confirm_count,
        )
        self._close_boundary()
        x, y = config.start_cell
        self.navigator = Navigator(
            self.field_map,
            pose=Pose(x=x, y=y, heading=heading_from_deg(config.start_heading_deg)),
        )
        self.patrol = PatrolPolicy(config)
        self.detector = WallDetector(
            left_threshold=config.wall_left_threshold,
            right_threshold=config.wall_right_threshold,
            front_threshold=config.wall_front_threshold,
        )
        self.state = MissionState.INIT
        self.message = ""
        self.last_frame: Optional[SensorFrame] = None
        self._sensor_failures = 0
        self._last_gcal = 0.0
        self._ingested_at: Dict[str, float] = {}
        self._ingest_count: Dict[str, int] = {}
        self._front_seen: Set[EdgeKey] = set()
        self._excluded_until: Dict[Cell, float] = {}
        # 巡回中の目標と、未知辺を通ってよいか。着くまで変えない。
        self._patrol_target: Optional[Tuple[Cell, bool]] = None

    # ---- 状態・記録 ----

    @property
    def cell(self) -> Cell:
        return self.navigator.cell

    def _set_state(self, state: MissionState) -> None:
        self.state = state
        self._log("state")
        self.ui.show_run(self)

    def _log(self, event: str = "tick", **extra) -> None:
        self.logger.log(
            self.state.value, ball_count(self.eiffel), event,
            cell=self.cell, heading=self.navigator.pose.heading.name,
            vbatt=self.last_frame.vbatt if self.last_frame else None, **extra,
        )

    # ---- 走行全体 ----

    def run(self) -> MissionState:
        """準備 → 開始待ち → 巡回。どう終わってもモータは止まっている。"""
        try:
            self._prepare()
            self._set_state(MissionState.WAIT_START)
            if not self.ui.wait_go():
                raise AbortRequested("開始前に終了")
            self.ui.play(MELODY_START)
            self._sleep(PRE_MOVE_WARNING_S)
            if self._threaded_poll:
                self.eiffel.start()
            self._patrol_loop()
            self._set_state(MissionState.FINISH)
        except (AbortRequested, KeyboardInterrupt) as e:
            self.base.emergency_stop()
            self._stop_with(str(e) or "Ctrl+C")
        except MobileBaseError as e:
            self.base.emergency_stop()
            self._stop_with(str(e))
        except BaseException:
            self.base.emergency_stop()
            raise
        finally:
            self.base.motors_off()
            self.base.wall_led(False)
            if self._threaded_poll:
                self.eiffel.stop()
        return self.state

    def _stop_with(self, message: str) -> None:
        self.message = message
        self._set_state(MissionState.SAFE_STOP)
        self._log("stopped", message=message)

    def _prepare(self) -> None:
        self._set_state(MissionState.CALIBRATE)
        self.base.wall_led(True)
        self._sense()
        self._sleep(1.0)  # ボタンを押した手の揺れが収まるのを待つ
        self._gcal()
        self.base.reset_distance()
        self.base.reset_angle()

    def _patrol_loop(self) -> None:
        started = self._clock()
        self._set_state(MissionState.PATROL)
        self._wait_for_map()
        self.field_map.mark_confirmed_empty(self.cell, self._clock())
        while self._clock() - started < self.config.match_duration_s:
            self._check_abort()
            self._update_map()
            self._sense()
            if self._clock() - self._last_gcal >= self.config.gcal_interval_s:
                self._gcal()
            self._log()
            self.ui.show_run(self)
            if not self._step():
                self._sleep(IDLE_WAIT_S)

    def _check_abort(self) -> None:
        # 走行・応答待ちの最中は MobileBase の abort_check が見ている。
        if self.ui.abort_requested():
            raise AbortRequested("aborted by user")

    def _gcal(self) -> None:
        self.base.gyro_calibrate()
        self._last_gcal = self._clock()
        self._log("gcal")

    # ---- 観測 ----

    def _close_boundary(self) -> None:
        """陣地境界を壁として書き込み、計画が相手陣地へ向かないようにする。"""
        b = self.field_map.boundary_row
        if b is not None:
            for x in range(self.field_map.size):
                self.field_map.maze.set_wall(x, b - 1, Direction.NORTH, WallState.WALL)

    def _wait_for_map(self) -> None:
        """Eiffel の地図がそろうまで待つ。来なければ機体センサで進む。

        応答している台すべてから、確定に要る回数の観測を受け取るまで待つ。
        辺の確定だけでは判定しない。2台が共有する col7/8 の辺は2票ずつ
        入って先に確定し、地図の大半が未確定のまま走り出してしまうため。
        自陣セル数でも判定しない。機体の壁センサだけでも増えるため。
        """
        confirmed = 0
        deadline = self._clock() + self.config.map_wait_s
        while self._clock() < deadline:
            self._check_abort()
            confirmed += self._update_map()
            live = [u.name for u in self.eiffel.units
                    if u.freshness() != Freshness.LOST]
            if confirmed and live and all(
                    self._ingest_count.get(name, 0) >= self.config.map_confirm_count
                    for name in live):
                self._log("map_ready", own_cells=len(self.field_map.own_cells()))
                return
            self._sleep(IDLE_WAIT_S)
        self._log("map_timeout", errors={
            u.name: u.last_error for u in self.eiffel.units})

    def _update_map(self) -> int:
        """Eiffel の新しい観測を地図へ入れ、新たに確定した辺の数を返す。"""
        confirmed = 0
        if not self._threaded_poll:
            self.eiffel.poll_once_all()
        for unit in self.eiffel.units:
            obs = unit.latest()
            # 同じ観測を何度も数えると、確定に要る「複数回一致」が崩れる。
            if obs is None or self._ingested_at.get(unit.name) == obs.received_at:
                continue
            self._ingested_at[unit.name] = obs.received_at
            self._ingest_count[unit.name] = self._ingest_count.get(unit.name, 0) + 1
            result = self.field_map.ingest_eiffel_cells(
                obs.cells, source=unit.name, now=obs.received_at)
            confirmed += len(result.newly_confirmed)
        return confirmed

    def _ball_cells(self) -> List[Cell]:
        return [b.cell for b in self.eiffel.latest_balls()]

    def _sense(self) -> WallObservation:
        """停止中にセンサを1回読み、電圧を確かめて壁を地図へ書く。"""
        frame = self.base.read_sensors()
        while frame is None:
            self._sensor_failures += 1
            if self._sensor_failures >= self.config.sensor_max_consecutive_failures:
                raise MobileBaseError("SEN no response")
            frame = self.base.read_sensors()
        self._sensor_failures = 0
        self.last_frame = frame
        if frame.vbatt < self.config.battery_min_v:
            raise MobileBaseError(f"battery low {frame.vbatt:.2f}V")
        walls = self.detector.detect(frame)
        self._observe_walls(walls)
        return walls

    def _observe_walls(self, walls: WallObservation) -> None:
        x, y = self.cell
        heading = self.navigator.pose.heading
        balls = set(self._ball_cells())
        for d, exists in observation_to_absolute(heading, walls).items():
            nx, ny = self._neighbor(d)
            if not self._enterable((nx, ny)):
                continue  # 外周と境界は既知。センサの値で開けない
            key = edge_key(x, y, d)
            if d == heading:
                if exists and (nx, ny) in balls:
                    continue  # ボールの反射を壁として残さない
                self._front_seen.add(key)
            elif key in self._front_seen:
                # 斜め向きの横センサより、正対した前センサを信じる。両者が
                # 食い違うと、同じ場所で向きを変え続けてしまう。
                continue
            self.field_map.observe_wall_robot(x, y, d, exists)

    def _neighbor(self, d: Direction) -> Cell:
        dx, dy = d.vector
        return self.cell[0] + dx, self.cell[1] + dy

    def _enterable(self, cell: Cell) -> bool:
        b = self.field_map.boundary_row
        return self.field_map.in_bounds(*cell) and (b is None or cell[1] < b)

    # ---- 判断と移動 ----

    def _step(self) -> bool:
        """目標へ最大1セル進む。することが無ければ False。"""
        now = self._clock()
        balls = self._ball_cells()
        choice = self._choose_target(now, balls)
        if choice is None:
            return False
        goal, reason, unknown_as_open = choice
        if goal == self.cell:
            self._report_ball(goal)
            return True
        route = self.navigator.plan_to(goal, unknown_as_open=unknown_as_open)
        if route is None:
            self._exclude(goal, UNREACHABLE_EXCLUDE_S)
            return True

        next_cell = route.path[1]
        if next_cell in balls and reason != "ball":
            # 報告済みのボールが道をふさいでいる。踏まずに別の目標へ。
            self._exclude(goal, UNREACHABLE_EXCLUDE_S)
            return True
        self._turn_toward(next_cell)
        if next_cell in balls:
            self._report_ball(next_cell)
            return True
        # 走り出す直前に、いま向いている正面を読み直す。
        if self._sense().front:
            self._log("blocked", target=goal, next_cell=next_cell)
            return True
        self._forward_one_cell(next_cell)
        return True

    def _choose_target(
        self, now: float, balls: List[Cell]
    ) -> Optional[Tuple[Cell, str, bool]]:
        """ボール → 続行中の巡回目標 → 新しい巡回目標、の順に選ぶ。"""
        fallback = self.eiffel.all_lost()
        excluded = {c for c, until in self._excluded_until.items() if until > now}

        def select(unknown_as_open: bool):
            return self.patrol.select_target(
                self.field_map, self.cell, now=now, ball_cells=balls,
                excluded=excluded, unknown_as_open=unknown_as_open)

        decision = select(fallback)
        if decision is not None and decision.reason == "ball":
            self._patrol_target = None
            return decision.cell, "ball", fallback

        if self._patrol_target is not None:
            goal, unknown_as_open = self._patrol_target
            if goal != self.cell and goal not in excluded:
                return goal, "patrol", unknown_as_open

        unknown_as_open = fallback
        if decision is None and not fallback:
            # 地図で行ける先が無い。未知の辺をセンサで確かめに行く。
            unknown_as_open = True
            decision = select(True)
        if decision is None:
            self._patrol_target = None
            return None
        self._log("target", target=decision.cell, reason=decision.reason)
        if decision.reason == "patrol":
            self._patrol_target = (decision.cell, unknown_as_open)
        return decision.cell, decision.reason, unknown_as_open

    def _exclude(self, cell: Cell, seconds: float) -> None:
        self._excluded_until[cell] = self._clock() + seconds

    def _report_ball(self, cell: Cell) -> None:
        self._log("ball_reached", target=cell)
        self.ui.play(MELODY_BALL)
        self._exclude(cell, self.config.ball_suppress_s)

    def _turn_toward(self, next_cell: Cell) -> None:
        pose = self.navigator.pose
        want = next(d for d in Direction if self._neighbor(d) == next_cell)
        quarter = (int(want) - int(pose.heading)) % 4
        if quarter:
            self.base.turn(_TURN_RAD[quarter])
            self.navigator.pose = Pose(x=pose.x, y=pose.y, heading=want)

    def _forward_one_cell(self, next_cell: Cell) -> None:
        if not self._enterable(next_cell):
            raise MobileBaseError(f"refused to enter {next_cell}")
        cfg = self.config
        self.base.stop_at(cfg.drive_speed_mmps, cfg.drive_accel_mmps2,
                          cfg.cell_size_mm * cfg.drive_distance_scale)
        self.navigator.pose = Pose(
            x=next_cell[0], y=next_cell[1], heading=self.navigator.pose.heading)
        self.field_map.mark_confirmed_empty(next_cell, self._clock())


class ConsoleUI:
    """ui_server が無い環境用。中断は Ctrl+C。"""

    def __init__(self, autostart: bool = False):
        self.autostart = autostart
        self._shown = None

    def _ask(self, prompt: str) -> bool:
        if self.autostart:
            return True
        try:
            input(prompt)
            return True
        except EOFError:
            return False

    def wait_ready(self) -> bool:
        return self._ask("機体をスタートに置いて Enter（準備開始）: ")

    def wait_go(self) -> bool:
        return self._ask("Enter で走行開始: ")

    def ask_retry(self, run: PatrolRun) -> bool:
        return False

    def abort_requested(self) -> bool:
        return False

    def show_run(self, run: PatrolRun) -> None:
        shown = (run.state, run.cell)
        if shown != self._shown:
            self._shown = shown
            print(f"[{run.state.value}] cell={run.cell} "
                  f"{run.navigator.pose.heading.name} balls={ball_count(run.eiffel)}")

    def play(self, melody: str) -> None:
        pass

    def close(self) -> None:
        pass


class OledUI:
    """ui_server 経由の OLED・ボタン・ブザー。

    表示と音の失敗では走行を止めない。ただしボタンを読めない状態が続いたら
    （接続断・横取り）、止める手段が無くなるので中断扱いにする。
    """

    POLL_INTERVAL_S = 0.15
    MAX_BUTTON_FAILURES = 5

    def __init__(self, client=None, *, priority: int = 20,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep):
        from PIL import Image, ImageDraw

        self._image = Image
        self._draw_module = ImageDraw
        if client is None:
            from ui_client import UIClient

            client = UIClient()
        self.client = client
        self.client.connect(priority=priority)
        self._clock = clock
        self._sleep = sleep
        self._last_poll = -math.inf
        self._button_failures = 0
        self._abort = False

    def _draw(self, *lines: str) -> None:
        try:
            img = self._image.new("RGB", (96, 64), "black")
            d = self._draw_module.Draw(img)
            for i, line in enumerate(lines[:5]):
                d.text((2, 2 + i * 12), line[:16], fill="white")
            self.client.display(img)
        except Exception:
            pass

    def play(self, melody: str) -> None:
        try:
            self.client.play(melody)
        except Exception:
            pass

    def _buttons(self) -> Optional[dict]:
        try:
            buttons = self.client.get_buttons()
        except Exception:
            self._button_failures += 1
            return None
        self._button_failures = 0
        return buttons

    @property
    def _lost(self) -> bool:
        return self._button_failures >= self.MAX_BUTTON_FAILURES

    def _wait_right(self) -> bool:
        """R なら True、L または接続断なら False（メニューへ戻れるように）。"""
        released = False
        while not self._lost:
            b = self._buttons()
            if b is not None:
                right = b.get("right") != "released"
                left = b.get("left") != "released"
                if released and (left or right):
                    self._abort = False
                    return right and not left
                released = released or not (left or right)
            self._sleep(0.05)
        return False

    def wait_ready(self) -> bool:
        self._draw("ROBOSWEEP", "", "R: Prepare", "L: Quit")
        return self._wait_right()

    def wait_go(self) -> bool:
        self._draw("READY", "", "R: Start", "L: Quit")
        return self._wait_right()

    def ask_retry(self, run: PatrolRun) -> bool:
        self._draw(run.state.value, run.message[:16], run.message[16:32],
                   "R: Retry", "L: Quit")
        return self._wait_right()

    def abort_requested(self) -> bool:
        if self._abort:
            return True
        now = self._clock()
        if now - self._last_poll < self.POLL_INTERVAL_S:
            return False
        self._last_poll = now
        b = self._buttons()
        pressed = b is not None and b.get("left") != "released"
        self._abort = pressed or self._lost
        return self._abort

    def show_run(self, run: PatrolRun) -> None:
        x, y = run.cell
        balls = ball_count(run.eiffel)
        self._draw(
            run.state.value,
            f"cell ({x},{y}) {run.navigator.pose.heading.name[0]}",
            f"balls {'?' if balls is None else balls}",
            f"{run.last_frame.vbatt:.2f}V" if run.last_frame else "",
            "L: Stop" if run.state == MissionState.PATROL else "",
        )
        if run.state == MissionState.FINISH:
            self.play(MELODY_FINISH)
        elif run.state == MissionState.SAFE_STOP:
            self.play(MELODY_ERROR)

    def close(self) -> None:
        self.client.disconnect()


def make_run(args, config: RobosweepConfig, ui, log_path: Path) -> PatrolRun:
    if args.sim is not None:
        sys.path.insert(0, str(_HERE / "sim"))
        from app_sim import make_sim_run

        return make_sim_run(config, ui, log_path, seed=args.sim)

    from mobile_base import MobileBase

    base = MobileBase(
        args.port or config.port, args.baud or config.baud,
        timeout_s=config.command_timeout_s, abort_check=ui.abort_requested,
    )
    return PatrolRun(config, base, EiffelClient(config), ui, SessionLogger(log_path))


def run_once(args, config: RobosweepConfig, ui) -> PatrolRun:
    log_path = output_path(None, config, "session", ".jsonl")
    run = make_run(args, config, ui, log_path)
    try:
        run.run()
    finally:
        run.logger.close()
        run.base.close()
    print(f"\n=== {run.state.value} {run.message} ===")
    print(summarize(load(log_path)))
    print(f"ログ: {log_path}")
    return run


def _raise_interrupt(signum, frame) -> None:
    raise KeyboardInterrupt


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Daylight robosweep")
    ap.add_argument("--port", default=None, help="mob シリアルポート")
    ap.add_argument("--baud", type=int, default=None)
    ap.add_argument("--config", type=Path, default=None, help="設定 YAML のパス")
    ap.add_argument("--duration", type=float, default=None, help="走行時間 [秒]")
    ap.add_argument("--sim", type=int, metavar="SEED", default=None,
                    help="シミュレーション（フィールド生成のシード）")
    ap.add_argument("--no-ui", action="store_true", help="ui_server を使わない")
    ap.add_argument("--autostart", action="store_true",
                    help="入力を待たず開始（コンソールのみ）")
    args = ap.parse_args(argv)
    config = RobosweepConfig.load(args.config)
    if args.duration is not None:
        config.match_duration_s = args.duration
    signal.signal(signal.SIGTERM, _raise_interrupt)

    ui = None
    if not args.no_ui:
        try:
            ui = OledUI()
        except Exception as e:
            print(f"ui_server に接続できないためコンソールで動作: {e}")
    if ui is None:
        ui = ConsoleUI(autostart=args.autostart)

    try:
        while ui.wait_ready():
            try:
                run = run_once(args, config, ui)
            except (MobileBaseError, OSError) as e:
                # シリアルを開けない場合（SerialException は OSError）など。
                print(f"エラー: {e}")
                return 1
            if not ui.ask_retry(run):
                return 0 if run.state == MissionState.FINISH else 1
        return 0
    except KeyboardInterrupt:
        print()
        return 1
    finally:
        ui.close()


if __name__ == "__main__":
    raise SystemExit(main())
