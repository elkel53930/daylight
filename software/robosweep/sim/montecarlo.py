"""モンテカルロ実行と評価指標の集計（設計案 第6.5節）。

mission.py の状態機械を、真のフィールド・ボール・Eiffel 観測・
機体センサ観測を持つシミュレーション環境で駆動し、5分試合を
繰り返して指標を集計する:

- 得点差（5回判定の合計。判定時刻は既定で60秒間隔、ランダム化可）
- 自陣ボール数の時間平均（滞留の少なさ）
- 回収数・回収成功率、投擲数・相手陣地着弾数
- 場外・越境（どちらもゼロが必須条件）
- 発見遅れ（着弾→トラッカー登録）、処理時間（発見→投擲）
- RECOVER 回数、Eiffel 途絶注入時の劣化（シナリオ比較）

環境モデル（係数は dataclass で差し替え、ベンチ実測で更新する前提）:
- 移動はセル中心間を cell_move_s（旋回追加 turn_s）で進む。
  真の壁・相手セルへは進めず、接触として失敗を返す（越境しない）。
- 接近の move_forward / turn_to は連続姿勢で実行し、壁線分との
  衝突・相手セル進入をチェックする。
- 回収成否は approach.catch_probability（位置ずれに対する確率）。
- 投擲は方向・飛距離のガウス分散で着弾位置を決める。相手陣地に
  落ちれば相手ボール数+1、自陣に戻ればボールとして再出現、
  盤外なら場外として記録する。
- 相手は着弾プロセス（ポアソン）でボールを投げ返してくる。
  着弾のたびに相手ボール数を1減らす（下限0。相手の回収は
  モデル化しない近似）。
- ジャイロドリフトは observation.GyroModel。推定方位に誤差が乗り、
  停止時 GCAL で bias が戻る（蓄積誤差は消えない）。
- 保持中の落下を低確率で入れる。

高速化: ボール世界の時間発展は ball_step_interval_s ごとにまとめて
進める（着弾タイミングの粗さと引き換え）。Eiffel 地図取り込みは
mission 側で間引いている。乱数はシード固定で再現可能。
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import random
import statistics
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).parent.parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent))

from maze import Direction  # noqa: E402
from path_planner import plan_cell_path  # noqa: E402

from approach import catch_probability  # noqa: E402
from config import RobosweepConfig  # noqa: E402
from eiffel_client import EiffelClient, Freshness  # noqa: E402
from field_map import FieldMap  # noqa: E402
from mission import Action, Mission, RobotObservation  # noqa: E402

from ball_dynamics import BallDynamicsParams, BallWorld  # noqa: E402
from eiffel_sim import EiffelNoiseParams, EiffelSim  # noqa: E402
from field_gen import Cell, Field, FieldGenParams, generate_field  # noqa: E402
from observation import (  # noqa: E402
    CameraModel,
    CameraParams,
    GyroModel,
    GyroParams,
    WallSensorModel,
    WallSensorParams,
)

_DIR_VECTORS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
_HEADING_DEG = {"E": 0.0, "N": 90.0, "W": 180.0, "S": 270.0}
_COVERAGE = {
    "eiffel_sw": [(c, r) for r in range(0, 8) for c in range(0, 8)],
    "eiffel_se": [(c, r) for r in range(0, 8) for c in range(8, 16)],
}


@dataclass
class MatchConfig:
    """1試合の設定。"""

    seed: int = 0
    duration_s: float = 300.0
    tick_s: float = 0.2
    ball_step_interval_s: float = 0.5
    initial_balls: int = 2
    landing_rate_per_s: float = 0.03
    judge_times_s: Tuple[float, ...] = (60.0, 120.0, 180.0, 240.0, 300.0)
    random_judge_times: bool = False
    outage_all: Sequence[Tuple[float, float]] = ()
    outages: Dict[str, Sequence[Tuple[float, float]]] = field(default_factory=dict)
    # 機体・動作の時間コストと確率係数（ベンチ実測で差し替え）
    cell_move_s: float = 0.6
    turn_s: float = 0.4
    turn_rate_deg_s: float = 180.0
    move_speed_mm_s: float = 300.0
    pickup_duration_s: float = 4.0
    throw_duration_s: float = 1.0
    gcal_duration_s: float = 0.5
    drop_rate_per_s: float = 0.001
    # 飛距離は1セル分（2026-12-24 本人）。ばらつきは仮置き。
    throw_distance_mean_mm: float = 180.0
    throw_distance_sigma_mm: float = 45.0
    throw_direction_sigma_deg: float = 8.0
    ball_raw_adc_error_prob: float = 0.02
    field_params: FieldGenParams = field(default_factory=FieldGenParams)
    eiffel_params: EiffelNoiseParams = field(default_factory=EiffelNoiseParams)
    ball_params: BallDynamicsParams = field(default_factory=BallDynamicsParams)
    wall_sensor_params: WallSensorParams = field(default_factory=WallSensorParams)
    camera_params: CameraParams = field(default_factory=CameraParams)
    gyro_params: GyroParams = field(default_factory=GyroParams)


@dataclass
class MatchResult:
    """1試合分の評価指標。"""

    seed: int
    score_diff: int
    points_us: int
    points_them: int
    own_ball_time_avg: float
    collected: int
    pickup_attempts: int
    pickup_success_rate: float
    throws: int
    throw_opponent_landings: int
    throw_adjacent_landings: int  # 境界隣接セル（相手がすぐ拾える位置）への着弾
    throw_landing_depth_avg_mm: Optional[float]
    throw_own_returns: int
    out_of_bounds: int
    crossings: int
    spawned: int
    dropped: int
    final_own_balls: int
    final_opponent_balls: int
    recoveries: int
    giveups: int
    interrupts: int
    gcal_count: int
    discovery_delay_avg_s: Optional[float]
    processing_time_avg_s: Optional[float]
    fallback_time_s: float
    state_time_s: Dict[str, float]
    finished_state: str
    duration_s: float


@dataclass
class MonteCarloResult:
    trials: int
    results: List[MatchResult]
    summary: Dict[str, float]

    def format(self) -> str:
        s = self.summary
        lines = [
            f"trials={self.trials}",
            f"score_diff mean={s['score_diff_mean']:.2f} "
            f"p10={s['score_diff_p10']:.1f} min={s['score_diff_min']:.0f}",
            f"own_ball_time_avg mean={s['own_ball_time_avg_mean']:.2f}",
            f"collected mean={s['collected_mean']:.2f} "
            f"pickup_success_rate={s['pickup_success_rate']:.2f}",
            f"throws mean={s['throws_mean']:.2f} "
            f"opponent_landings mean={s['throw_opponent_landings_mean']:.2f} "
            f"own_returns mean={s['throw_own_returns_mean']:.2f}",
            f"out_of_bounds total={s['out_of_bounds_total']:.0f} "
            f"crossings total={s['crossings_total']:.0f}",
            f"finished FINISH {s['finished_finish_count']:.0f}/{self.trials}",
            f"recoveries mean={s['recoveries_mean']:.2f} "
            f"giveups mean={s['giveups_mean']:.2f} "
            f"fallback_time mean={s['fallback_time_mean_s']:.1f}s",
        ]
        if "discovery_delay_avg_s" in s:
            lines.append(
                f"discovery_delay avg={s['discovery_delay_avg_s']:.1f}s "
                f"processing_time avg={s.get('processing_time_avg_s', float('nan')):.1f}s"
            )
        return "\n".join(lines)


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _nearest_cardinal(heading_deg: float) -> str:
    return min(
        _HEADING_DEG,
        key=lambda name: abs(_wrap_deg(heading_deg - _HEADING_DEG[name])),
    )


class MatchEnvironment:
    """mission を駆動するシミュレーション環境（1試合）。"""

    def __init__(
        self,
        config: Optional[MatchConfig] = None,
        *,
        robosweep_config: Optional[RobosweepConfig] = None,
    ):
        self.config = config or MatchConfig()
        cfg = self.config
        base_cfg = robosweep_config or RobosweepConfig()
        self.robosweep_config = dataclasses.replace(
            base_cfg,
            mission_auto_start=True,
            match_duration_s=cfg.duration_s,
        )

        master = random.Random(cfg.seed)
        field_seed = master.getrandbits(32)
        ball_seed = master.getrandbits(32)
        eiffel_seed = master.getrandbits(32)
        sensor_seed = master.getrandbits(32)
        self.rng = random.Random(master.getrandbits(32))

        self.field: Field = generate_field(field_seed, cfg.field_params)
        ball_params = dataclasses.replace(
            cfg.ball_params, landing_rate_per_s=cfg.landing_rate_per_s
        )
        self.ball_world = BallWorld(self.field, ball_params, seed=ball_seed)
        self.ball_world.place_initial_balls(cfg.initial_balls)

        self.now = 0.0
        start = self.robosweep_config.start_cell
        self.robot_x, self.robot_y = self.field.cell_center_mm(start)
        self.heading_deg = self.robosweep_config.start_heading_deg
        self.held = False
        self.opponent_balls = cfg.initial_balls

        self.eiffel_sim = EiffelSim(
            self.field,
            self.ball_world.ball_positions_mm,
            cfg.eiffel_params,
            clock=lambda: self.now,
            robot_cell_provider=lambda: self.robot_cell(),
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
            start_cell=start,
            confirm_count=self.robosweep_config.map_confirm_count,
        )
        self.mission = Mission(
            self.robosweep_config,
            field_map=self.field_map,
            eiffel=self.client,
        )
        self.wall_sensor = WallSensorModel(
            self.field, cfg.wall_sensor_params, seed=sensor_seed
        )
        self.camera = CameraModel(cfg.camera_params, seed=sensor_seed + 1)
        self.gyro = GyroModel(
            cfg.gyro_params,
            initial_angle_deg=self.heading_deg,
            seed=sensor_seed + 2,
        )
        self._wall_segments = self.field.wall_segments_mm()

        # 実行中の動作
        self._action: Optional[Action] = None
        self._action_remaining_s: float = 0.0
        self._waypoints: List[Tuple[float, float, Cell]] = []
        self._segment_from: Optional[Tuple[float, float]] = None
        self._segment_to: Optional[Tuple[float, float]] = None
        self._segment_total_s: float = 0.0
        self._turn_from_deg: float = self.heading_deg
        self._turn_to_deg: float = self.heading_deg
        self._turn_total_s: float = 0.0
        self._done_id: Optional[int] = None
        self._done_success: bool = True
        self._done_error: str = ""
        self._wall_obs_pending: bool = True

        # 指標
        self.spawned = 0
        self.out_of_bounds = 0
        self.crossings = 0
        self._in_opponent = False
        self.dropped = 0
        self.throw_opponent_landings = 0
        self.throw_adjacent_landings = 0
        self._throw_landing_depths: List[float] = []
        self.throw_own_returns = 0
        self._own_integral = 0.0
        self._match_elapsed = 0.0
        self._judge_times = self._make_judge_times()
        self._judge_index = 0
        self.points_us = 0
        self.points_them = 0
        self._spawned_at: Dict[int, float] = {
            b.ball_id: 0.0 for b in self.ball_world.balls.values()
        }
        self._discovered: Dict[int, float] = {}
        self._discovery_delays: List[float] = []
        self._processing_times: List[float] = []
        self._discovery_queue: List[float] = []
        self._fallback_time = 0.0
        self._ball_step_accum = 0.0

    def _make_judge_times(self) -> List[float]:
        cfg = self.config
        if cfg.random_judge_times:
            times = sorted(
                self.rng.uniform(0.0, cfg.duration_s) for _ in range(5)
            )
            return times
        return [t for t in cfg.judge_times_s if t <= cfg.duration_s]

    def _set_heading(self, heading_deg: float) -> None:
        """真方位を変更し、旋回分をジャイロモデルへも反映する。"""
        delta = _wrap_deg(heading_deg - self.heading_deg)
        self.heading_deg = heading_deg
        self.gyro.rotate(delta)

    def robot_cell(self) -> Cell:
        return self.field.cell_of_mm(self.robot_x, self.robot_y)

    def own_ball_count(self) -> int:
        return len(self.ball_world.balls) + (1 if self.held else 0)

    # ---- 動作の開始 ----

    def _start_action(self, action: Action) -> None:
        cfg = self.config
        self._action = action
        self._segment_from = None
        self._segment_to = None
        self._waypoints = []

        if action.kind == "stop":
            self._action_remaining_s = 0.0
            self._finish_action(True)
            return
        if action.kind == "wait":
            self._action_remaining_s = action.wait_s
            return
        if action.kind == "gcal":
            self._action_remaining_s = cfg.gcal_duration_s
            return
        if action.kind == "pickup":
            self._action_remaining_s = cfg.pickup_duration_s
            return
        if action.kind == "throw":
            self._action_remaining_s = cfg.throw_duration_s
            return
        if action.kind == "turn_to":
            target_est = (
                action.heading_deg
                if action.heading_deg is not None
                else self.heading_deg
            )  # 0.0（東）は有効な目標方位なので or で落とさない
            # 推定方位が目標になるよう真方位を回す（ジャイロ誤差ぶんずれる）。
            target_true = target_est - self.gyro.error_deg
            diff = _wrap_deg(target_true - self.heading_deg)
            self._turn_from_deg = self.heading_deg
            self._turn_to_deg = self.heading_deg + diff
            self._turn_total_s = max(
                0.3, abs(diff) / cfg.turn_rate_deg_s + 0.2
            )
            self._action_remaining_s = self._turn_total_s
            return
        if action.kind == "move_forward":
            rad = math.radians(self.heading_deg)
            dist = action.move_mm
            target_x = self.robot_x + dist * math.cos(rad)
            target_y = self.robot_y + dist * math.sin(rad)
            blocked_at = self._forward_blocked_fraction(target_x, target_y)
            if blocked_at is not None:
                # 壁・相手セル手前で止まって失敗を返す。
                frac = max(0.0, blocked_at - 0.05)
                target_x = self.robot_x + dist * frac * math.cos(rad)
                target_y = self.robot_y + dist * frac * math.sin(rad)
                self._segment_from = (self.robot_x, self.robot_y)
                self._segment_to = (target_x, target_y)
                travel = abs(dist) * frac
                self._segment_total_s = max(
                    0.1, travel / cfg.move_speed_mm_s
                )
                self._action_remaining_s = self._segment_total_s
                self._done_error = "blocked"
                return
            self._segment_from = (self.robot_x, self.robot_y)
            self._segment_to = (target_x, target_y)
            self._segment_total_s = max(
                0.1, abs(dist) / cfg.move_speed_mm_s
            )
            self._action_remaining_s = self._segment_total_s
            self._done_error = ""
            return
        if action.kind == "move_to_cell":
            assert action.cell is not None
            path = plan_cell_path(
                self.field_map.maze,
                self.robot_cell(),
                [action.cell],
                unknown_as_open=action.unknown_as_open,
            )
            if path is None or len(path) < 2:
                self._action_remaining_s = 0.1
                self._done_error = "no_route"
                return
            self._done_error = ""
            self._waypoints = [
                (*self.field.cell_center_mm(cell), cell) for cell in path[1:]
            ]
            self._begin_next_segment()
            return
        self._action_remaining_s = 0.0
        self._finish_action(True)

    def _begin_next_segment(self) -> None:
        """セル中心間移動の次セグメントを開始する。"""
        cfg = self.config
        if not self._waypoints:
            self._finish_action(True)
            return
        target_x, target_y, target_cell = self._waypoints[0]
        current = self.robot_cell()
        step = (target_cell[0] - current[0], target_cell[1] - current[1])
        direction = next(
            (name for name, vec in _DIR_VECTORS.items() if vec == step),
            None,
        )
        if direction is None:
            # 連続移動でセルがずれている場合は直接中心へ寄せる。
            self._segment_from = (self.robot_x, self.robot_y)
            self._segment_to = (target_x, target_y)
            dist = math.hypot(target_x - self.robot_x, target_y - self.robot_y)
            self._segment_total_s = max(0.1, dist / cfg.move_speed_mm_s)
            self._action_remaining_s = self._segment_total_s
            return
        if self.field.wall_exists(current[0], current[1], direction) or (
            target_cell in self.field.opponent_cells
        ):
            # 真の壁・相手陣地には入らない。接触として失敗し、
            # 壁観測で地図へ真値を反映させる（その方向を向いた扱い）。
            self._set_heading(_HEADING_DEG[direction])
            self._waypoints = []
            self._action_remaining_s = 0.2
            self._done_error = "blocked"
            self._wall_obs_pending = True
            return
        duration = cfg.cell_move_s
        if _nearest_cardinal(self.heading_deg) != direction:
            duration += cfg.turn_s
        self._set_heading(_HEADING_DEG[direction])
        self._segment_from = (self.robot_x, self.robot_y)
        self._segment_to = (target_x, target_y)
        self._segment_total_s = duration
        self._action_remaining_s = duration

    def _forward_blocked_fraction(
        self, target_x: float, target_y: float
    ) -> Optional[float]:
        """前進経路が壁・相手セル・盤外に当たる位置の割合（無ければNone）。"""
        x0, y0 = self.robot_x, self.robot_y
        steps = 20
        for i in range(1, steps + 1):
            frac = i / steps
            x = x0 + (target_x - x0) * frac
            y = y0 + (target_y - y0) * frac
            cell = self.field.cell_of_mm(x, y)
            if not self.field.in_bounds(*cell):
                return frac
            if cell in self.field.opponent_cells:
                return frac
        # 壁線分との交差判定（交差位置の割合を返す）。
        earliest = None
        for _key, x1, y1, x2, y2 in self._wall_segments:
            frac = _segment_intersection_fraction(
                x0, y0, target_x, target_y, x1, y1, x2, y2
            )
            if frac is not None and (earliest is None or frac < earliest):
                earliest = frac
        return earliest

    def _finish_action(self, success: bool, error: str = "") -> None:
        if self._action is None:
            return
        self._done_id = self._action.action_id
        self._done_success = success
        self._done_error = error or self._done_error
        self._action = None
        self._waypoints = []
        self._segment_from = None
        self._segment_to = None
        self._wall_obs_pending = True

    # ---- 動作の進行 ----

    def _advance_action(self, dt: float) -> None:
        if self._action is None:
            self.gyro.update(dt, angular_rate_deg_s=0.0, stationary=True)
            return
        action = self._action
        remaining = self._action_remaining_s - dt

        if action.kind == "turn_to":
            total = self._turn_total_s
            elapsed = total - max(0.0, remaining)
            frac = min(1.0, elapsed / total) if total > 0 else 1.0
            new_heading = self._turn_from_deg + (
                self._turn_to_deg - self._turn_from_deg
            ) * frac
            rate = (new_heading - self.heading_deg) / dt if dt > 0 else 0.0
            self.heading_deg = new_heading
            self.gyro.update(dt, angular_rate_deg_s=rate)
        elif self._segment_from is not None and self._segment_to is not None:
            total = self._segment_total_s
            elapsed = total - max(0.0, remaining)
            frac = min(1.0, elapsed / total) if total > 0 else 1.0
            self.robot_x = self._segment_from[0] + (
                self._segment_to[0] - self._segment_from[0]
            ) * frac
            self.robot_y = self._segment_from[1] + (
                self._segment_to[1] - self._segment_from[1]
            ) * frac
            self.gyro.update(dt, angular_rate_deg_s=0.0)
        else:
            self.gyro.update(dt, angular_rate_deg_s=0.0, stationary=True)

        self._action_remaining_s = remaining
        if remaining > 0:
            return

        # 完了処理。
        if action.kind == "move_to_cell" and self._waypoints:
            if self._done_error == "blocked":
                self._finish_action(False, "blocked")
                return
            self._waypoints.pop(0)
            self._segment_from = None
            self._segment_to = None
            if self._waypoints:
                self._begin_next_segment()
                return
            self._finish_action(True)
            return
        if action.kind == "move_forward" and self._done_error == "blocked":
            self._finish_action(False, "blocked")
            return
        if action.kind == "gcal":
            self.gyro.gcal(stationary=True)
            self._finish_action(True)
            return
        if action.kind == "pickup":
            success = self._resolve_pickup()
            self._finish_action(success, "" if success else "pickup_failed")
            return
        if action.kind == "throw":
            self._resolve_throw()
            self._finish_action(True)
            return
        if self._done_error:
            self._finish_action(False, self._done_error)
            return
        self._finish_action(True)

    def _resolve_pickup(self) -> bool:
        """回収成否を確率モデルで決める。"""
        rad = math.radians(self.heading_deg)
        scoop_offset = self.mission.approach.params.scoop_offset_mm
        scoop_x = self.robot_x + scoop_offset * math.cos(rad)
        scoop_y = self.robot_y + scoop_offset * math.sin(rad)
        best = None
        best_dist = 1e18
        for ball in self.ball_world.balls.values():
            dist = math.hypot(ball.x_mm - scoop_x, ball.y_mm - scoop_y)
            if dist < best_dist:
                best_dist = dist
                best = ball
        if best is None or best_dist > 280.0:
            return False
        dx = best.x_mm - self.robot_x
        dy = best.y_mm - self.robot_y
        longitudinal = dx * math.cos(rad) + dy * math.sin(rad) - scoop_offset
        lateral = -dx * math.sin(rad) + dy * math.cos(rad)
        cell = best.cell(self.field.cell_mm)
        near_wall = any(
            self.field.wall_exists(cell[0], cell[1], name)
            for name in _DIR_VECTORS
        )
        prob = catch_probability(
            lateral, longitudinal, near_wall=near_wall
        )
        if self.rng.random() < prob:
            self.ball_world.remove_ball(best.ball_id)
            self.held = True
            if self._discovery_queue:
                discovered_at = self._discovery_queue.pop(0)
                self._processing_times.append(self.now - discovered_at)
            return True
        # 失敗時はボールを少し押し出すことがある。
        if best_dist < 120.0:
            best.x_mm += 30.0 * math.cos(rad)
            best.y_mm += 30.0 * math.sin(rad)
        return False

    def _resolve_throw(self) -> None:
        cfg = self.config
        self.held = False
        direction_deg = self.heading_deg + self.rng.gauss(
            0.0, cfg.throw_direction_sigma_deg
        )
        distance = max(
            0.0,
            self.rng.gauss(
                cfg.throw_distance_mean_mm, cfg.throw_distance_sigma_mm
            ),
        )
        rad = math.radians(direction_deg)
        land_x = self.robot_x + distance * math.cos(rad)
        land_y = self.robot_y + distance * math.sin(rad)
        width = self.field.width_mm
        if not (0.0 <= land_x <= width and 0.0 <= land_y <= width):
            self.out_of_bounds += 1
            return
        cell = self.field.cell_of_mm(land_x, land_y)
        if cell in self.field.opponent_cells:
            self.opponent_balls += 1
            self.throw_opponent_landings += 1
            # 境界線（row7/8間 = y=1440mm）からの奥行き。飛距離1セルでは
            # 隣セル（row8）に落ちるのが通常で、相手がすぐ拾い返せる。
            depth_mm = land_y - (self.field.size // 2) * self.field.cell_mm
            self._throw_landing_depths.append(depth_mm)
            if cell[1] == self.field.size // 2:
                self.throw_adjacent_landings += 1
            return
        # 自陣に戻ってきたボールは再び回収対象になる。
        ball = self.ball_world.add_ball(
            land_x, land_y,
            vx_mm_s=200.0 * math.cos(rad),
            vy_mm_s=200.0 * math.sin(rad),
            flying=True,
            flight_time_s=0.3,
        )
        self._spawned_at[ball.ball_id] = self.now
        self.throw_own_returns += 1

    # ---- 観測の構築 ----

    def _build_observation(self) -> RobotObservation:
        cell = self.robot_cell()
        heading_est = self.heading_deg + self.gyro.error_deg
        camera_balls = self.camera.observe(
            self.robot_x,
            self.robot_y,
            self.heading_deg,
            self.ball_world.ball_positions_mm(),
        )
        wall_obs: List[Tuple[Direction, bool]] = []
        if self._wall_obs_pending and self._action is None:
            self._wall_obs_pending = False
            obs = self.wall_sensor.observe(
                cell, _nearest_cardinal(self.heading_deg)
            )
            heading = _nearest_cardinal(self.heading_deg)
            left = {"N": "W", "W": "S", "S": "E", "E": "N"}[heading]
            right = {"N": "E", "E": "S", "S": "W", "W": "N"}[heading]
            name_to_dir = {
                "N": Direction.NORTH,
                "E": Direction.EAST,
                "S": Direction.SOUTH,
                "W": Direction.WEST,
            }
            wall_obs = [
                (name_to_dir[left], obs.left),
                (name_to_dir[heading], obs.front),
                (name_to_dir[right], obs.right),
            ]
        if self.held:
            ball_raw = (
                0
                if self.rng.random() < self.config.ball_raw_adc_error_prob
                else 500
            )
        else:
            ball_raw = 10
        observation = RobotObservation(
            now=self.now,
            cell=cell,
            heading_deg=heading_est % 360.0,
            x_mm=self.robot_x,
            y_mm=self.robot_y,
            pose_confidence=1.0,
            action_done_id=self._done_id,
            action_success=self._done_success,
            action_error=self._done_error,
            camera_balls=camera_balls,
            wall_observations=wall_obs,
            ball_raw=ball_raw,
            moving=self._action is not None,
        )
        self._done_id = None
        self._done_error = ""
        return observation

    # ---- メインループ ----

    def run(self) -> MatchResult:
        cfg = self.config
        max_time = cfg.duration_s + 30.0
        while self.now < max_time:
            obs = self._build_observation()
            action = self.mission.tick(self.now, obs)
            if action is not None:
                if action.kind == "stop" and self._action is not None:
                    # 実行中動作のキャンセル。
                    self._action = None
                    self._waypoints = []
                    self._segment_from = None
                    self._segment_to = None
                self._start_action(action)
            if self.mission.finished and self._action is None:
                break

            dt = cfg.tick_s
            self.now += dt

            # ボール世界（まとめて進める）。
            self._ball_step_accum += dt
            if self._ball_step_accum >= cfg.ball_step_interval_s:
                step_dt = self._ball_step_accum
                self._ball_step_accum = 0.0
                for event in self.ball_world.step(step_dt):
                    if event.kind == "spawned":
                        self.spawned += 1
                        self.opponent_balls = max(0, self.opponent_balls - 1)
                        self._spawned_at[event.ball_id] = self.now
                    elif event.kind == "out_of_bounds":
                        self.out_of_bounds += 1

            self._advance_action(dt)

            # 保持中の落下。
            if self.held and self.rng.random() < cfg.drop_rate_per_s * dt:
                self.held = False
                self.dropped += 1
                rad = math.radians(self.heading_deg)
                ball = self.ball_world.add_ball(
                    self.robot_x + 120.0 * math.cos(rad),
                    self.robot_y + 120.0 * math.sin(rad),
                )
                self._spawned_at[ball.ball_id] = self.now

            width = self.field.width_mm
            self.robot_x = min(max(self.robot_x, 1.0), width - 1.0)
            self.robot_y = min(max(self.robot_y, 1.0), width - 1.0)

            # 越境チェック（中心が相手セルに入ったら記録）。
            in_opponent = self.robot_cell() in self.field.opponent_cells
            if in_opponent and not self._in_opponent:
                self.crossings += 1
            self._in_opponent = in_opponent

            # 競技時間の積算・判定・発見遅れ。
            if self.mission._started_at is not None:
                self._match_elapsed += dt
                self._own_integral += self.own_ball_count() * dt
                freshness = self.client.freshness_by_unit(self.now)
                if all(f == Freshness.LOST for f in freshness.values()):
                    self._fallback_time += dt
                while (
                    self._judge_index < len(self._judge_times)
                    and self._match_elapsed >= self._judge_times[self._judge_index]
                ):
                    own = self.own_ball_count()
                    if own < self.opponent_balls:
                        self.points_us += 1
                    elif own > self.opponent_balls:
                        self.points_them += 1
                    self._judge_index += 1
                self._update_discovery()

        stats = self.mission.stats
        attempts = stats["pickup_attempts"]
        elapsed = max(self._match_elapsed, 1e-9)
        return MatchResult(
            seed=cfg.seed,
            score_diff=self.points_us - self.points_them,
            points_us=self.points_us,
            points_them=self.points_them,
            own_ball_time_avg=self._own_integral / elapsed,
            collected=stats["pickup_successes"],
            pickup_attempts=attempts,
            pickup_success_rate=(
                stats["pickup_successes"] / attempts if attempts else 0.0
            ),
            throws=stats["throws"],
            throw_opponent_landings=self.throw_opponent_landings,
            throw_adjacent_landings=self.throw_adjacent_landings,
            throw_landing_depth_avg_mm=(
                statistics.mean(self._throw_landing_depths)
                if self._throw_landing_depths else None
            ),
            throw_own_returns=self.throw_own_returns,
            out_of_bounds=self.out_of_bounds,
            crossings=self.crossings,
            spawned=self.spawned,
            dropped=self.dropped,
            final_own_balls=self.own_ball_count(),
            final_opponent_balls=self.opponent_balls,
            recoveries=stats["recoveries"],
            giveups=stats["giveups"],
            interrupts=stats["interrupts"],
            gcal_count=stats["gcal_count"],
            discovery_delay_avg_s=(
                statistics.mean(self._discovery_delays)
                if self._discovery_delays
                else None
            ),
            processing_time_avg_s=(
                statistics.mean(self._processing_times)
                if self._processing_times
                else None
            ),
            fallback_time_s=self._fallback_time,
            state_time_s=dict(self.mission.state_time_s),
            finished_state=self.mission.state.value,
            duration_s=cfg.duration_s,
        )

    def _update_discovery(self) -> None:
        """トラッカー登録と真のボールの対応から発見遅れを測る。"""
        for track in self.mission.tracker.tracks():
            for ball in self.ball_world.balls.values():
                if ball.ball_id in self._discovered:
                    continue
                dist = math.hypot(
                    ball.x_mm - track.x_mm, ball.y_mm - track.y_mm
                )
                if dist <= 270.0:
                    self._discovered[ball.ball_id] = self.now
                    spawned_at = self._spawned_at.get(ball.ball_id, self.now)
                    self._discovery_delays.append(self.now - spawned_at)
                    self._discovery_queue.append(self.now)


def _segment_intersection_fraction(
    x0: float, y0: float, x1: float, y1: float,
    x2: float, y2: float, x3: float, y3: float,
) -> Optional[float]:
    """線分 (x0,y0)->(x1,y1) が壁線分と交わる位置の割合。無ければ None。"""
    dx, dy = x1 - x0, y1 - y0
    ex, ey = x3 - x2, y3 - y2
    denom = dx * ey - dy * ex
    if abs(denom) < 1e-12:
        return None
    t = ((x2 - x0) * ey - (y2 - y0) * ex) / denom
    u = ((x2 - x0) * dy - (y2 - y0) * dx) / denom
    if 0.0 < t <= 1.0 and 0.0 <= u <= 1.0:
        return t
    return None


def run_match(
    config: Optional[MatchConfig] = None,
    *,
    robosweep_config: Optional[RobosweepConfig] = None,
) -> MatchResult:
    """1試合実行して指標を返す。"""
    return MatchEnvironment(config, robosweep_config=robosweep_config).run()


def _percentile(values: Sequence[float], q: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int(q * len(ordered))))
    return float(ordered[index])


def run_montecarlo(
    trials: int = 20,
    *,
    base_seed: int = 0,
    config: Optional[MatchConfig] = None,
    robosweep_config: Optional[RobosweepConfig] = None,
) -> MonteCarloResult:
    """シードを変えて trials 試合実行し、指標を集計する。"""
    template = config or MatchConfig()
    results: List[MatchResult] = []
    for i in range(trials):
        match_config = dataclasses.replace(template, seed=base_seed + i)
        results.append(
            run_match(match_config, robosweep_config=robosweep_config)
        )

    def mean_of(attr: str) -> float:
        return statistics.mean(getattr(r, attr) for r in results)

    total_attempts = sum(r.pickup_attempts for r in results)
    total_success = sum(r.collected for r in results)
    summary: Dict[str, float] = {
        "score_diff_mean": mean_of("score_diff"),
        "score_diff_p10": _percentile(
            [r.score_diff for r in results], 0.10
        ),
        "score_diff_min": float(min(r.score_diff for r in results)),
        "own_ball_time_avg_mean": mean_of("own_ball_time_avg"),
        "collected_mean": mean_of("collected"),
        "pickup_success_rate": (
            total_success / total_attempts if total_attempts else 0.0
        ),
        "throws_mean": mean_of("throws"),
        "throw_opponent_landings_mean": mean_of("throw_opponent_landings"),
        "throw_adjacent_landings_mean": mean_of("throw_adjacent_landings"),
        "throw_own_returns_mean": mean_of("throw_own_returns"),
        "out_of_bounds_total": float(sum(r.out_of_bounds for r in results)),
        "crossings_total": float(sum(r.crossings for r in results)),
        "recoveries_mean": mean_of("recoveries"),
        "giveups_mean": mean_of("giveups"),
        "fallback_time_mean_s": mean_of("fallback_time_s"),
        "finished_finish_count": float(
            sum(1 for r in results if r.finished_state == "FINISH")
        ),
    }
    delays = [
        r.discovery_delay_avg_s
        for r in results
        if r.discovery_delay_avg_s is not None
    ]
    if delays:
        summary["discovery_delay_avg_s"] = statistics.mean(delays)
    processing = [
        r.processing_time_avg_s
        for r in results
        if r.processing_time_avg_s is not None
    ]
    if processing:
        summary["processing_time_avg_s"] = statistics.mean(processing)
    return MonteCarloResult(trials=trials, results=results, summary=summary)


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="ロボスイープ モンテカルロ評価"
    )
    parser.add_argument("--trials", type=int, default=20)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--landing-rate", type=float, default=0.03)
    parser.add_argument(
        "--outage-all",
        type=str,
        default="",
        help="両側途絶区間 '開始:終了'（秒）。例: 100:130",
    )
    args = parser.parse_args(argv)

    outage_all: List[Tuple[float, float]] = []
    if args.outage_all:
        start_s, end_s = args.outage_all.split(":")
        outage_all.append((float(start_s), float(end_s)))
    config = MatchConfig(
        landing_rate_per_s=args.landing_rate, outage_all=outage_all
    )
    result = run_montecarlo(
        trials=args.trials, base_seed=args.seed, config=config
    )
    print(result.format())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
