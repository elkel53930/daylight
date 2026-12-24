"""最小の競技ループ（M2 シミュレータ統合）。

field_gen（真のフィールド）＋ ball_dynamics（ボール・着弾）＋
eiffel_sim（Eiffel 観測）＋ M1 の EiffelClient / FieldMap /
PatrolPolicy / Navigator を接続し、セル単位移動で競技ループを回す。

挙動（設計案 第3.2・6節の M2 範囲）:
- Eiffel 正常時: ボールセルへ直行（reason="ball"）。ボールが無ければ
  未確認セル（Eiffel 死角）の補完巡回、無ければ待機して Eiffel を監視。
- 片側途絶: 生存側の情報で継続（mode="eiffel_partial"）。
  途絶側の担当領域は未確認時間が伸びるため補完巡回対象になる。
- 両側途絶（鮮度 LOST）: フォールバック巡回へ縮退
  （unknown_as_open=True、reason="patrol"）。機体壁センサ観測で
  地図を補いながら巡回し、復帰したらボール直行へ戻る。
- ボールセル到達でそのボールを回収済みとして除去する。
  接近・回収・投擲の詳細は M3（mission.py）の範囲。
- 相手着弾プロセスでボールが増え続けてもループは止まらない。
- 真の壁に阻まれた移動（地図の誤り・未知辺の楽観）は接触として
  地図へ真値を反映し、再計画する。相手陣地へは決して入らない。

時刻は仮想時計（tick 刻み）で進み、シード固定で再現可能。
実行ログ（時刻・モード・目標・理由・鮮度）を記録して返す。
"""

from __future__ import annotations

import random
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

# robosweep/config.py と micromouse/config.py が同名のため、
# 親ディレクトリ（robosweep）を micromouse より前に置く。
sys.path.insert(0, str(Path(__file__).parent.parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent))

from maze import Direction, Pose  # noqa: E402

from config import RobosweepConfig  # noqa: E402
from eiffel_client import EiffelClient, Freshness  # noqa: E402
from field_map import FieldMap  # noqa: E402
from navigator import Navigator  # noqa: E402
from patrol import PatrolPolicy  # noqa: E402

from ball_dynamics import BallDynamicsParams, BallWorld  # noqa: E402
from eiffel_sim import EiffelNoiseParams, EiffelSim  # noqa: E402
from field_gen import Cell, Field, FieldGenParams, dir_name, generate_field  # noqa: E402
from observation import WallSensorModel, WallSensorParams  # noqa: E402

_DIR_BY_NAME = {
    "N": Direction.NORTH,
    "E": Direction.EAST,
    "S": Direction.SOUTH,
    "W": Direction.WEST,
}
_LEFT = {"N": "W", "W": "S", "S": "E", "E": "N"}
_RIGHT = {"N": "E", "E": "S", "S": "W", "W": "N"}
# Eiffel 担当領域（全体座標）。eiffel_sim.UNITS と対応する。
_COVERAGE = {
    "eiffel_sw": [(c, r) for r in range(0, 8) for c in range(0, 8)],
    "eiffel_nw": [(c, r) for r in range(8, 16) for c in range(0, 8)],
}


@dataclass
class SimConfig:
    """競技ループシミュレーションの設定。"""

    seed: int = 0
    duration_s: float = 300.0        # 競技時間（規定5分）
    tick_s: float = 0.2              # ループ刻み（Eiffel 5FPSに合わせる）
    cell_move_s: float = 0.6         # 1セル移動の時間コスト
    turn_s: float = 0.4              # 旋回が入る移動の追加コスト
    start_heading: str = "N"         # スタートゲート方向（未確認のためパラメータ）
    initial_balls: int = 2
    initial_ball_positions_mm: Optional[Sequence[Tuple[float, float]]] = None
    landing_rate_per_s: float = 0.03  # 相手着弾レート（約33秒に1個）
    patrol_wait_age_s: float = 5.0   # 未確認時間がこれ未満なら巡回せず待機
    ball_target_exclude_s: float = 10.0  # 空振りしたボールセルの除外時間
    field_params: FieldGenParams = field(default_factory=FieldGenParams)
    eiffel_params: EiffelNoiseParams = field(default_factory=EiffelNoiseParams)
    ball_params: BallDynamicsParams = field(default_factory=BallDynamicsParams)
    wall_sensor_params: WallSensorParams = field(default_factory=WallSensorParams)
    # 途絶注入: 両側 / 台ごと の時間区間リスト [(start_s, end_s), ...]
    outage_all: Sequence[Tuple[float, float]] = ()
    outages: Dict[str, Sequence[Tuple[float, float]]] = field(default_factory=dict)


@dataclass(frozen=True)
class SimLogEntry:
    """実行ログ1件。"""

    t: float
    mode: str                        # eiffel / eiffel_partial / fallback
    robot_cell: Cell
    target: Optional[Cell]
    reason: Optional[str]            # ball / patrol / None（待機・イベント）
    freshness: Dict[str, str]        # 台名 -> OK/DEGRADED/LOST
    balls_in_field: int
    event: str                       # decision / waiting / collected / blocked / mode_change / spawned / out_of_bounds / start / finish


@dataclass
class SimResult:
    """競技ループ1試合分の結果。"""

    log: List[SimLogEntry]
    collected: int
    spawned: int                     # 着弾プロセスで増えたボール数
    out_of_bounds: int
    final_cell: Cell
    field: Field
    duration_s: float
    mode_time_s: Dict[str, float]    # モードごとの滞在時間

    def reasons(self) -> List[str]:
        """判断ログの理由列（切り替え確認用）。"""
        return [
            e.reason for e in self.log
            if e.event == "decision" and e.reason is not None
        ]


class Simulation:
    """競技ループ1試合。run() で最後まで回し SimResult を返す。"""

    def __init__(
        self,
        config: Optional[SimConfig] = None,
        *,
        robosweep_config: Optional[RobosweepConfig] = None,
    ):
        self.config = config or SimConfig()
        cfg = self.config
        self.robosweep_config = robosweep_config or RobosweepConfig()

        # シードから各要素の乱数を決定的に派生させる。
        master = random.Random(cfg.seed)
        field_seed = master.getrandbits(32)
        ball_seed = master.getrandbits(32)
        eiffel_seed = master.getrandbits(32)
        sensor_seed = master.getrandbits(32)

        self.field = generate_field(field_seed, cfg.field_params)

        ball_params = cfg.ball_params
        ball_params.landing_rate_per_s = cfg.landing_rate_per_s
        self.ball_world = BallWorld(
            self.field, ball_params, seed=ball_seed
        )
        self.ball_world.place_initial_balls(
            cfg.initial_balls,
            positions_mm=cfg.initial_ball_positions_mm,
        )

        self.now: float = 0.0
        self.robot_cell: Cell = self.robosweep_config.start_cell
        self.heading: str = dir_name(cfg.start_heading)

        self.eiffel_sim = EiffelSim(
            self.field,
            self.ball_world.ball_positions_mm,
            cfg.eiffel_params,
            clock=lambda: self.now,
            robot_cell_provider=lambda: self.robot_cell,
            seed=eiffel_seed,
        )
        for start_s, end_s in cfg.outage_all:
            self.eiffel_sim.set_outage_all(start_s, end_s)
        for unit_name, intervals in cfg.outages.items():
            for start_s, end_s in intervals:
                self.eiffel_sim.set_outage(unit_name, start_s, end_s)

        self.client = EiffelClient(
            self.robosweep_config,
            fetcher=self.eiffel_sim.fetcher,
            clock=lambda: self.now,
        )
        self.field_map = FieldMap(
            size=self.robosweep_config.field_size,
            start_cell=self.robosweep_config.start_cell,
            confirm_count=self.robosweep_config.map_confirm_count,
        )
        self.patrol = PatrolPolicy(self.robosweep_config)
        self.navigator = Navigator(
            self.field_map,
            pose=Pose(
                x=self.robot_cell[0],
                y=self.robot_cell[1],
                heading=_DIR_BY_NAME[self.heading],
            ),
        )
        self.wall_sensor = WallSensorModel(
            self.field, cfg.wall_sensor_params, seed=sensor_seed
        )

        self.mode: str = "eiffel"
        self.log: List[SimLogEntry] = []
        self.collected = 0
        self.spawned = 0
        self.out_of_bounds = 0
        self._mode_time: Dict[str, float] = {}
        self._excluded_until: Dict[Cell, float] = {}
        self._move_to: Optional[Cell] = None
        self._move_remaining_s: float = 0.0
        self._move_heading: Optional[str] = None
        self._current_target: Optional[Cell] = None
        self._waiting = False

    # ---- ログ・モード ----

    def _freshness_strs(self) -> Dict[str, str]:
        return {
            name: f.value
            for name, f in self.client.freshness_by_unit(self.now).items()
        }

    def _record(
        self,
        event: str,
        *,
        target: Optional[Cell] = None,
        reason: Optional[str] = None,
    ) -> None:
        self.log.append(
            SimLogEntry(
                t=self.now,
                mode=self.mode,
                robot_cell=self.robot_cell,
                target=target,
                reason=reason,
                freshness=self._freshness_strs(),
                balls_in_field=len(self.ball_world.balls),
                event=event,
            )
        )

    def _update_mode(self) -> None:
        freshness = self.client.freshness_by_unit(self.now)
        if all(f == Freshness.LOST for f in freshness.values()):
            new_mode = "fallback"
        elif any(f == Freshness.LOST for f in freshness.values()):
            new_mode = "eiffel_partial"
        else:
            new_mode = "eiffel"
        if new_mode != self.mode:
            self.mode = new_mode
            self._record("mode_change")

    # ---- Eiffel 取り込み ----

    def _poll_and_ingest(self) -> None:
        new_frames = self.client.poll_once_all(self.now)
        cells_by_unit = self.client.latest_cells_by_unit(self.now)
        for unit in self.client.units:
            if not new_frames.get(unit.name):
                continue
            self.field_map.ingest_eiffel_cells(
                cells_by_unit[unit.name], source=unit.name, now=self.now
            )
            # 担当領域でボールが報告されなかったセルは確認済みにする。
            obs = unit.latest()
            ball_cells = {b.cell for b in obs.balls} if obs else set()
            for cell in _COVERAGE[unit.name]:
                if cell not in ball_cells:
                    self.field_map.mark_confirmed_empty(cell, self.now)

    # ---- 機体観測・回収 ----

    def _observe_walls_robot(self) -> None:
        obs = self.wall_sensor.observe(self.robot_cell, self.heading)
        x, y = self.robot_cell
        vectors = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
        for direction, exists in (
            (_LEFT[self.heading], obs.left),
            (self.heading, obs.front),
            (_RIGHT[self.heading], obs.right),
        ):
            dx, dy = vectors[direction]
            if not self.field_map.in_bounds(x + dx, y + dy):
                # 外周壁は既知として扱い、センサ見落としで開けない
                # （Maze が外周壁の開放を禁止している）。
                continue
            self.field_map.observe_wall_robot(
                x, y, _DIR_BY_NAME[direction], exists
            )

    def _collect_balls_here(self) -> int:
        """現在セルのボールを回収済みとして除去する（M2 の簡易扱い）。"""
        balls = self.ball_world.balls_in_cell(self.robot_cell)
        for ball in balls:
            self.ball_world.remove_ball(ball.ball_id)
            self.collected += 1
            self._record("collected", target=self.robot_cell)
        return len(balls)

    # ---- 判断と移動 ----

    def _decide(self) -> None:
        """セル中心での目標選定と次の一歩の開始。"""
        self._collect_balls_here()
        fallback = self.mode == "fallback"
        ball_cells: List[Cell] = []
        if not fallback:
            ball_cells = [b.cell for b in self.client.latest_balls(self.now)]
        excluded = [
            cell for cell, until in self._excluded_until.items()
            if until > self.now
        ]
        decision = self.patrol.select_target(
            self.field_map,
            self.robot_cell,
            now=self.now,
            ball_cells=ball_cells,
            excluded=excluded,
            unknown_as_open=fallback,
        )
        if decision is None:
            if not fallback and self._explore_dead_zone(excluded):
                return
            self._wait()
            return

        # Eiffel 正常時、確認済みセルばかりなら通常巡回はせず、
        # 死角（担当領域外の自陣地など未確認領域）の補完巡回を試みる。
        # それも無ければ待機して Eiffel を監視する。
        if (
            decision.reason == "patrol"
            and not fallback
            and self.field_map.unconfirmed_age(decision.cell, self.now)
            < self.config.patrol_wait_age_s
        ):
            if self._explore_dead_zone(excluded):
                return
            self._wait()
            return

        self._execute_decision(decision, unknown_as_open=fallback)

    def _explore_dead_zone(self, excluded: List[Cell]) -> bool:
        """未確認領域への補完巡回（フロンティア探索）を試みる。

        Eiffel 担当領域外の自陣地（北への張り出し）や片側途絶側は
        地図が未確定で通常計画では到達できないため、未知辺を通行可と
        仮定して向かう。境界壁に阻まれたら接触として地図へ反映され、
        相手陣地へ入ることはない。探索先が無ければ False（待機）。
        """
        decision = self.patrol.select_target(
            self.field_map,
            self.robot_cell,
            now=self.now,
            ball_cells=(),
            excluded=excluded,
            unknown_as_open=True,
        )
        if decision is None or decision.cell == self.robot_cell:
            return False
        age = self.field_map.unconfirmed_age(decision.cell, self.now)
        if age < self.config.patrol_wait_age_s:
            return False
        self._execute_decision(decision, unknown_as_open=True)
        return True

    def _execute_decision(self, decision, *, unknown_as_open: bool) -> None:
        if decision.cell == self.robot_cell:
            # 目標セルに既にいる。ボール直行なら空振り（誤検出・誤帰属）
            # としてしばらく除外し、次の判断へ回す。
            if decision.reason == "ball":
                self._excluded_until[decision.cell] = (
                    self.now + self.config.ball_target_exclude_s
                )
                self.field_map.mark_confirmed_empty(decision.cell, self.now)
            self._wait()
            return

        route = self.navigator.plan_to(
            decision.cell, unknown_as_open=unknown_as_open
        )
        if route is None or route.distance_cells == 0:
            self._excluded_until[decision.cell] = (
                self.now + self.config.ball_target_exclude_s
            )
            self._wait()
            return

        self._waiting = False
        self._current_target = decision.cell
        self._record(
            "decision", target=decision.cell, reason=decision.reason
        )
        self._start_step(route.path[1], decision)

    def _wait(self) -> None:
        if not self._waiting:
            self._waiting = True
            self._record("waiting")

    def _start_step(self, next_cell: Cell, decision) -> None:
        x, y = self.robot_cell
        step = (next_cell[0] - x, next_cell[1] - y)
        direction = next(
            name for name, vec in (("N", (0, 1)), ("E", (1, 0)),
                                   ("S", (0, -1)), ("W", (-1, 0)))
            if vec == step
        )
        # 真の壁・相手陣地への移動は接触として止め、地図へ真値を入れる。
        if self.field.wall_exists(x, y, direction) or (
            next_cell in self.field.opponent_cells
        ):
            self.field_map.observe_wall_robot(
                x, y, _DIR_BY_NAME[direction], True
            )
            self._record(
                "blocked", target=decision.cell, reason=decision.reason
            )
            return
        duration = self.config.cell_move_s
        if direction != self.heading:
            duration += self.config.turn_s
        self._move_to = next_cell
        self._move_heading = direction
        self._move_remaining_s = duration

    def _advance_movement(self, dt: float) -> None:
        if self._move_to is None:
            return
        self._move_remaining_s -= dt
        if self._move_remaining_s > 0:
            return
        # 到着: 姿勢を更新し、壁観測と回収判定を行う。
        self.robot_cell = self._move_to
        self.heading = self._move_heading or self.heading
        self._move_to = None
        self._move_heading = None
        self.navigator.pose = Pose(
            x=self.robot_cell[0],
            y=self.robot_cell[1],
            heading=_DIR_BY_NAME[self.heading],
        )
        self.field_map.mark_confirmed_empty(self.robot_cell, self.now)
        self._observe_walls_robot()
        self._collect_balls_here()

    # ---- メインループ ----

    def run(self) -> SimResult:
        cfg = self.config
        # 開始時点: Eiffel 取得・壁観測・最初の判断。
        self._poll_and_ingest()
        self._update_mode()
        self._observe_walls_robot()
        self._record("start")
        self._decide()

        while self.now < cfg.duration_s - 1e-9:
            dt = min(cfg.tick_s, cfg.duration_s - self.now)
            for event in self.ball_world.step(dt):
                if event.kind == "spawned":
                    self.spawned += 1
                elif event.kind == "out_of_bounds":
                    self.out_of_bounds += 1
                    self._record("out_of_bounds")
            self.now += dt
            self._mode_time[self.mode] = self._mode_time.get(self.mode, 0.0) + dt
            self._poll_and_ingest()
            self._update_mode()
            self._advance_movement(dt)
            if self._move_to is None:
                self._decide()

        self._record("finish")
        return SimResult(
            log=self.log,
            collected=self.collected,
            spawned=self.spawned,
            out_of_bounds=self.out_of_bounds,
            final_cell=self.robot_cell,
            field=self.field,
            duration_s=cfg.duration_s,
            mode_time_s=dict(self._mode_time),
        )


def run_simulation(config: Optional[SimConfig] = None) -> SimResult:
    """設定から1試合回して結果を返す便利関数。"""
    return Simulation(config).run()
