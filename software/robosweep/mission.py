"""競技状態機械（設計案 第3節、ハードウェア非依存）。

mission は実機・シミュレータのどちらとも直接結び付かない。呼び出し側
（実機アダプタ／シミュレータ環境）が毎 tick、観測 RobotObservation を
渡し、mission が返す Action（移動・旋回・回収・投擲・GCAL・待機）を
実行して、完了を action_done_id で知らせる形にする。これにより
フェイク環境と偽時計で単体テストでき、同じ状態機械をシミュレータ
（sim/montecarlo.py）と実機で共用できる。

状態は設計案 第3.1節の11状態:
INIT / CALIBRATE / WAIT_START / PATROL / APPROACH / PICKUP / CARRY /
THROW / RECOVER / SAFE_STOP / FINISH。

原則（設計案 第1.2・3.7節）:
- 止まらない。異常時は ERROR で停止せず、縮退して巡回へ戻る。
  SAFE_STOP は電圧低下・復帰失敗の繰り返しなど最終手段のみ。
- Eiffel 常時監視: 待機・補完巡回中は新規ボール出現で即割り込み、
  接近・回収・保持中は現在の処理を優先し新規ボールはキューに残す。
- Eiffel 両側途絶時は機体センサのみのフォールバック巡回へ縮退する。
- ボール1個の処理に時間予算（既定45秒）を設け、超過したら諦める。
- 残り30秒未満は新規接近を開始せず、保持中なら投擲を優先する。
- 停止機会（待機・回収後・投擲前など）に定期 GCAL してジャイロ
  ドリフトを抑える（モーターを止めれば競技中でもし直せる）。
- 競技開始前の Eiffel 地図取得はしない（規定4-3）。
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, str(Path(__file__).parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent))

from maze import Direction, Pose  # noqa: E402

from approach import ApproachController, ApproachParams  # noqa: E402
from ball_tracker import BallTracker  # noqa: E402
from config import RobosweepConfig  # noqa: E402
from eiffel_client import Freshness  # noqa: E402
from field_map import Cell, CellKind, FieldMap  # noqa: E402
from navigator import Navigator  # noqa: E402
from patrol import PatrolPolicy  # noqa: E402
from thrower import HoldManager, Thrower  # noqa: E402

_DIR_HEADING_DEG = {
    Direction.EAST: 0.0,
    Direction.NORTH: 90.0,
    Direction.WEST: 180.0,
    Direction.SOUTH: 270.0,
}

# Eiffel 担当領域（全体座標）。eiffel_sim.UNITS / 設計案 第2.4節と対応。
_EIFFEL_COVERAGE = {
    "eiffel_sw": [(c, r) for r in range(0, 8) for c in range(0, 8)],
    "eiffel_nw": [(c, r) for r in range(8, 16) for c in range(0, 8)],
}


class MissionState(Enum):
    INIT = "INIT"
    CALIBRATE = "CALIBRATE"
    WAIT_START = "WAIT_START"
    PATROL = "PATROL"
    APPROACH = "APPROACH"
    PICKUP = "PICKUP"
    CARRY = "CARRY"
    THROW = "THROW"
    RECOVER = "RECOVER"
    SAFE_STOP = "SAFE_STOP"
    FINISH = "FINISH"


@dataclass
class Action:
    """mission が環境へ発行する1つの動作指令。

    kind: wait / move_to_cell / turn_to / move_forward / pickup /
          throw / gcal / stop
    環境は実行完了時に RobotObservation.action_done_id へ action_id を
    入れて知らせる。stop は実行中の動作のキャンセル要求も兼ねる。
    """

    kind: str
    action_id: int
    cell: Optional[Cell] = None
    heading_deg: Optional[float] = None
    move_mm: float = 0.0
    unknown_as_open: bool = False
    wait_s: float = 0.0


@dataclass
class RobotObservation:
    """環境から mission への観測1回分。

    cell / x_mm / y_mm / heading_deg は推定姿勢（自己位置推定の結果）。
    camera_balls は方位・距離観測（bearing_deg / distance_mm 属性を
    持つオブジェクト列）。wall_observations は (Direction, 壁有無) の列で、
    セル中心での壁センサ観測を想定する。
    """

    now: float
    cell: Cell
    heading_deg: float
    x_mm: float
    y_mm: float
    pose_confidence: float = 1.0
    action_done_id: Optional[int] = None
    action_success: bool = True
    action_error: str = ""
    camera_balls: Sequence = ()
    wall_observations: Sequence[Tuple[Direction, bool]] = ()
    ball_raw: int = 0
    battery_v: float = 8.0
    start_pressed: bool = False
    moving: bool = False


@dataclass(frozen=True)
class MissionEvent:
    t: float
    state: str
    event: str
    detail: str = ""


class Mission:
    """ロボスイープ競技状態機械。tick(now, obs) で1ステップ進める。"""

    def __init__(
        self,
        config: Optional[RobosweepConfig] = None,
        *,
        field_map: Optional[FieldMap] = None,
        navigator: Optional[Navigator] = None,
        patrol: Optional[PatrolPolicy] = None,
        tracker: Optional[BallTracker] = None,
        approach: Optional[ApproachController] = None,
        thrower: Optional[Thrower] = None,
        hold: Optional[HoldManager] = None,
        eiffel=None,
    ):
        self.config = config or RobosweepConfig()
        cfg = self.config
        self.field_map = field_map or FieldMap(
            size=cfg.field_size,
            start_cell=cfg.start_cell,
            confirm_count=cfg.map_confirm_count,
        )
        self.navigator = navigator or Navigator(self.field_map)
        self.patrol = patrol or PatrolPolicy(cfg)
        self.tracker = tracker or BallTracker(
            cell_size_mm=cfg.cell_size_mm,
            age_bonus_mm_per_s=cfg.ball_age_bonus_mm_per_s,
            age_bonus_cap_mm=cfg.ball_age_bonus_cap_mm,
        )
        self.approach = approach or ApproachController(
            ApproachParams(
                lateral_tol_mm=cfg.approach_lateral_tol_mm,
                longitudinal_tol_mm=cfg.approach_longitudinal_tol_mm,
            )
        )
        self.thrower = thrower or Thrower(cell_size_mm=cfg.cell_size_mm)
        self.hold = hold or HoldManager()
        # eiffel は EiffelClient 互換（poll_once_all / latest_balls /
        # latest_cells_by_unit / freshness_by_unit / units）。None なら
        # 常時フォールバック巡回として扱う。
        self.eiffel = eiffel

        self.state = MissionState.INIT
        self.log: List[MissionEvent] = []
        self.stats: Dict[str, int] = {
            "pickup_attempts": 0,
            "pickup_successes": 0,
            "throws": 0,
            "giveups": 0,
            "recoveries": 0,
            "gcal_count": 0,
            "interrupts": 0,
            "blocked": 0,
            "dropped": 0,
            "action_failures": 0,
        }
        self.state_time_s: Dict[str, float] = {}

        self._action_seq = 0
        self._pending: Optional[Action] = None
        self._pending_since: float = 0.0
        self._move_purpose: Optional[str] = None  # ball/patrol/deadzone/throw/carry
        self._move_target: Optional[Cell] = None
        self._started_at: Optional[float] = None
        self._last_tick_at: Optional[float] = None
        self._last_gcal_at: float = -1e9
        self._last_map_ingest_at: float = -1e9
        self._own_cell_count: int = 1

        self._target_track_id: Optional[int] = None
        self._target_started_at: float = 0.0
        self._approach_steps: int = 0
        self._search_turns: int = 0
        self._approach_resets: int = 0
        self._pickup_retries: int = 0
        self._backoff_pending: bool = False
        self._consecutive_failures: int = 0
        self._recover_failures: int = 0
        self._throw_excluded: Set[Cell] = set()
        self._throw_attempts: int = 0
        self._excluded_until: Dict[Cell, float] = {}
        self._stop_issued: bool = False
        self._known_track_ids: Set[int] = set()

    # ---- 基本ヘルパー ----

    @property
    def finished(self) -> bool:
        return self.state in (MissionState.FINISH, MissionState.SAFE_STOP)

    def remaining_s(self, now: float) -> float:
        if self._started_at is None:
            return self.config.match_duration_s
        return max(0.0, self.config.match_duration_s - (now - self._started_at))

    def _record(self, now: float, event: str, detail: str = "") -> None:
        self.log.append(MissionEvent(now, self.state.value, event, detail))

    def _set_state(self, now: float, state: MissionState) -> None:
        if state != self.state:
            self._record(now, "state_change", f"{self.state.value}->{state.value}")
            self.state = state

    def _issue(self, now: float, kind: str, **kwargs) -> Action:
        self._action_seq += 1
        action = Action(kind=kind, action_id=self._action_seq, **kwargs)
        self._pending = action
        self._pending_since = now
        return action

    def _fallback(self, now: float) -> bool:
        """Eiffel 両側途絶（または未接続）でフォールバック巡回すべきか。"""
        if self.eiffel is None:
            return True
        return self.eiffel.all_lost(now)

    def _gcal_due(self, now: float) -> bool:
        return now - self._last_gcal_at >= self.config.gcal_interval_s

    # ---- メイン tick ----

    def tick(self, now: float, obs: RobotObservation) -> Optional[Action]:
        cfg = self.config
        if self._last_tick_at is not None:
            dt = max(0.0, now - self._last_tick_at)
            key = self.state.value
            self.state_time_s[key] = self.state_time_s.get(key, 0.0) + dt
        self._last_tick_at = now

        # 推定姿勢を Navigator へ反映（経路計画の起点）。
        heading_dir = min(
            _DIR_HEADING_DEG,
            key=lambda d: abs((obs.heading_deg - _DIR_HEADING_DEG[d] + 180) % 360 - 180),
        )
        self.navigator.pose = Pose(x=obs.cell[0], y=obs.cell[1], heading=heading_dir)

        # 機体壁観測は Eiffel より優先して地図へ確定させる。
        for direction, exists in obs.wall_observations:
            dx, dy = direction.vector
            if self.field_map.in_bounds(obs.cell[0] + dx, obs.cell[1] + dy):
                self.field_map.observe_wall_robot(
                    obs.cell[0], obs.cell[1], direction, exists
                )

        # 保持状態の監視（単発の ADC エラーでは落下にしない）。
        if self.hold.held:
            if self.hold.update_ball_raw(obs.ball_raw, now) == "dropped":
                self.stats["dropped"] += 1
                self._record(now, "dropped", f"cell={obs.cell}")
                self._throw_excluded.clear()
                if self.state in (MissionState.CARRY, MissionState.THROW):
                    self._set_state(now, MissionState.PATROL)

        # 競技タイマ満了。
        if (
            self._started_at is not None
            and self.remaining_s(now) <= 0.0
            and self.state not in (MissionState.FINISH, MissionState.SAFE_STOP)
        ):
            self._set_state(now, MissionState.FINISH)
            self._pending = None
            return self._issue(now, "stop")

        # 電圧低下: 保持中なら投擲を済ませてから、そうでなければ安全停止。
        if (
            obs.battery_v < cfg.battery_min_v
            and self._started_at is not None
            and not self.hold.held
            and self.state not in (MissionState.FINISH, MissionState.SAFE_STOP)
        ):
            self._record(now, "battery_low", f"{obs.battery_v:.2f}V")
            self._set_state(now, MissionState.SAFE_STOP)
            self._pending = None
            return self._issue(now, "stop")

        # Eiffel 監視とボール追跡（競技開始後のみ。規定4-3）。
        if self._started_at is not None:
            self._poll_eiffel(now)
            if obs.camera_balls:
                self.tracker.update_camera(
                    obs.camera_balls, obs.x_mm, obs.y_mm, obs.heading_deg, now
                )
            self.tracker.prune(now)

        # 動作完了の処理。
        if self._pending is not None:
            if obs.action_done_id == self._pending.action_id:
                action = self._pending
                self._pending = None
                self._on_action_done(now, obs, action)
            else:
                # 実行中: 割り込みとタイムアウトだけ監視する。
                interrupt = self._check_interrupt(now, obs)
                if interrupt is not None:
                    return interrupt
                if now - self._pending_since > 60.0:
                    # 指令が返ってこない異常。停止して復帰へ。
                    self._record(now, "action_timeout", self._pending.kind)
                    self._pending = None
                    return self._enter_recover(now, obs)
                return None

        if self.finished:
            return None
        return self._decide(now, obs)

    # ---- Eiffel 取り込み ----

    def _poll_eiffel(self, now: float) -> None:
        if self.eiffel is None:
            return
        new_frames = self.eiffel.poll_once_all(now)
        freshness = self.eiffel.freshness_by_unit(now)

        # 地図取り込みは、地図が育つまでは毎フレーム、安定後は間引く
        # （取り込みは 128 セル分で重いため）。
        interval = (
            0.0
            if self._own_cell_count < 64
            else self.config.map_ingest_interval_s
        )
        if now - self._last_map_ingest_at >= interval:
            cells_by_unit = self.eiffel.latest_cells_by_unit(now)
            ingested = False
            for unit in self.eiffel.units:
                if new_frames.get(unit.name) and cells_by_unit.get(unit.name):
                    self.field_map.ingest_eiffel_cells(
                        cells_by_unit[unit.name], source=unit.name, now=now
                    )
                    ingested = True
            if ingested:
                self._last_map_ingest_at = now
                self._own_cell_count = len(self.field_map.own_cells())

        # ボールセルと確認済みセルの更新。
        covered: List[Cell] = []
        for unit in self.eiffel.units:
            if freshness.get(unit.name) != Freshness.LOST:
                covered.extend(_EIFFEL_COVERAGE.get(unit.name, []))
        balls = self.eiffel.latest_balls(now)
        self.tracker.update_eiffel(balls, now, covered_cells=covered or None)
        ball_cells = {b.cell for b in balls}
        for cell in covered:
            if cell not in ball_cells:
                self.field_map.mark_confirmed_empty(cell, now)

    # ---- 割り込み ----

    def _check_interrupt(
        self, now: float, obs: RobotObservation
    ) -> Optional[Action]:
        """待機・巡回移動中の新規ボール出現で目標を切り替える。"""
        if self.state != MissionState.PATROL or self.hold.held:
            return None
        if self._move_purpose not in ("patrol", "deadzone", "wait"):
            return None
        if self.remaining_s(now) < self.config.no_new_approach_remaining_s:
            return None
        candidates = self.tracker.candidates(
            now, robot_x_mm=obs.x_mm, robot_y_mm=obs.y_mm
        )
        for cand in candidates:
            if cand.cell == self._move_target:
                continue
            if self.field_map.cell_kind(*cand.cell) == CellKind.OPPONENT:
                continue
            if (
                self.field_map.cell_kind(*cand.cell) == CellKind.UNKNOWN
                and cand.source == "eiffel"
            ):
                continue
            self.stats["interrupts"] += 1
            self._record(now, "interrupt", f"ball cell={cand.cell}")
            self._move_purpose = None
            self._move_target = None
            return self._issue(now, "stop")
        return None

    # ---- 動作完了 ----

    def _on_action_done(
        self, now: float, obs: RobotObservation, action: Action
    ) -> None:
        if action.kind == "gcal":
            if obs.action_success:
                self._last_gcal_at = now
                self.stats["gcal_count"] += 1
            if self.state == MissionState.CALIBRATE:
                self._set_state(now, MissionState.WAIT_START)
            elif self.state == MissionState.RECOVER:
                if obs.action_success:
                    self._recover_failures = 0
                    self._set_state(now, MissionState.PATROL)
                elif self._recover_failures > self.config.recover_max_failures:
                    self._set_state(now, MissionState.SAFE_STOP)
            return

        if action.kind == "stop":
            # 割り込みキャンセル後の再判断、または終了処理。
            return

        if action.kind == "wait":
            return

        if not obs.action_success:
            self.stats["action_failures"] += 1
            self._consecutive_failures += 1
            self._record(
                now, "action_failed",
                f"{action.kind} {obs.action_error}",
            )
            if action.kind == "move_to_cell":
                self.stats["blocked"] += 1
                if self._move_target is not None:
                    self._excluded_until[self._move_target] = now + 10.0
                self._move_purpose = None
                self._move_target = None
                if self.state == MissionState.CARRY:
                    pass  # CARRY のまま次候補を選ぶ
                elif self.state == MissionState.PATROL:
                    pass
                if self._consecutive_failures >= 3:
                    self._enter_recover(now, obs)
                return
            if action.kind in ("turn_to", "move_forward"):
                if self.state == MissionState.APPROACH:
                    if self._consecutive_failures >= 2:
                        # 壁際で寄せられないボールは諦めて巡回へ戻る
                        # （RECOVER を繰り返して止まらないため）。
                        self._record(now, "approach_blocked_give_up")
                        self._consecutive_failures = 0
                        self._give_up_target(now, obs)
                    else:
                        self._backoff_pending = True
                    return
                if self._consecutive_failures >= 3:
                    self._enter_recover(now, obs)
                return
            if action.kind == "pickup":
                self._on_pickup_result(now, obs, success=False)
                return
            if action.kind == "throw":
                # リリース失敗。保持が残っていれば次位置で再試行。
                if self.hold.held:
                    self._throw_excluded.add(obs.cell)
                    self._set_state(now, MissionState.CARRY)
                else:
                    self._set_state(now, MissionState.PATROL)
                return
            return

        self._consecutive_failures = 0
        if action.kind in ("move_to_cell", "pickup", "throw"):
            self._recover_failures = 0
        if action.kind == "move_to_cell":
            purpose = self._move_purpose
            target = self._move_target
            self._move_purpose = None
            self._move_target = None
            self.field_map.mark_confirmed_empty(obs.cell, now)
            if purpose == "ball":
                self._set_state(now, MissionState.APPROACH)
                self._approach_steps = 0
                self._search_turns = 0
            elif purpose == "throw":
                self._set_state(now, MissionState.THROW)
            # patrol / deadzone / carry は同状態のまま再判断する。
            self._record(now, "arrived", f"purpose={purpose} cell={target}")
            return
        if action.kind == "pickup":
            self._on_pickup_result(now, obs, success=True)
            return
        if action.kind == "throw":
            self.hold.on_throw(now)
            self.stats["throws"] += 1
            self._throw_excluded.clear()
            self._throw_attempts = 0
            self.field_map.mark_confirmed_empty(obs.cell, now)
            self._record(now, "thrown", f"cell={obs.cell}")
            self._set_state(now, MissionState.PATROL)
            return
        # turn_to / move_forward は同状態で再判断。

    def _on_pickup_result(
        self, now: float, obs: RobotObservation, *, success: bool
    ) -> None:
        if success:
            self.stats["pickup_successes"] += 1
            self.hold.on_pickup_success(now)
            if self._target_track_id is not None:
                self.tracker.remove(self._target_track_id)
                self._target_track_id = None
            self._pickup_retries = 0
            self._throw_excluded.clear()
            self._throw_attempts = 0
            self._record(now, "pickup_success", f"cell={obs.cell}")
            self._set_state(now, MissionState.CARRY)
            return
        self._pickup_retries += 1
        self._record(now, "pickup_failed", f"retry={self._pickup_retries}")
        if self._pickup_retries <= self.config.pickup_max_retries:
            self._backoff_pending = True
            self._approach_steps = 0
            self._set_state(now, MissionState.APPROACH)
        else:
            self._give_up_target(now, obs)

    def _give_up_target(self, now: float, obs: RobotObservation) -> None:
        self.stats["giveups"] += 1
        track = (
            self.tracker.get(self._target_track_id)
            if self._target_track_id is not None
            else None
        )
        cell = track.cell if track is not None else obs.cell
        self.tracker.suppress_cell(cell, now + self.config.ball_suppress_s)
        if track is not None:
            self.tracker.remove(track.track_id)
        self._target_track_id = None
        self._pickup_retries = 0
        self._record(now, "give_up", f"cell={cell}")
        self._set_state(now, MissionState.PATROL)

    def _enter_recover(
        self, now: float, obs: RobotObservation
    ) -> Optional[Action]:
        self.stats["recoveries"] += 1
        self._recover_failures += 1
        self._consecutive_failures = 0
        self._move_purpose = None
        self._move_target = None
        self._record(now, "recover", f"failures={self._recover_failures}")
        # SAFE_STOP は復帰動作そのものが繰り返し失敗した場合のみ
        # （設計3.6）。復帰が成功する限り巡回へ戻り続ける。
        self._set_state(now, MissionState.RECOVER)
        return self._decide(now, obs)

    # ---- 状態ごとの判断 ----

    def _decide(self, now: float, obs: RobotObservation) -> Optional[Action]:
        state = self.state
        if state == MissionState.INIT:
            self._set_state(now, MissionState.CALIBRATE)
            return self._decide(now, obs)
        if state == MissionState.CALIBRATE:
            return self._issue(now, "gcal")
        if state == MissionState.WAIT_START:
            if self.config.mission_auto_start or obs.start_pressed:
                self._started_at = now
                self._record(now, "match_start")
                self._set_state(now, MissionState.PATROL)
                return self._decide(now, obs)
            self._move_purpose = "wait"
            return self._issue(now, "wait", wait_s=0.5)
        if state == MissionState.PATROL:
            return self._decide_patrol(now, obs)
        if state == MissionState.APPROACH:
            return self._decide_approach(now, obs)
        if state == MissionState.PICKUP:
            self.stats["pickup_attempts"] += 1
            return self._issue(now, "pickup")
        if state == MissionState.CARRY:
            return self._decide_carry(now, obs)
        if state == MissionState.THROW:
            return self._decide_throw(now, obs)
        if state == MissionState.RECOVER:
            # 静止して GCAL し、地図と姿勢を清算してから巡回へ戻る。
            return self._issue(now, "gcal")
        return None

    def _decide_patrol(
        self, now: float, obs: RobotObservation
    ) -> Optional[Action]:
        cfg = self.config
        if self.hold.held:
            self._set_state(now, MissionState.CARRY)
            return self._decide_carry(now, obs)

        fallback = self._fallback(now)
        excluded = [
            cell for cell, until in self._excluded_until.items() if until > now
        ]

        # ボール直行（残り時間が十分なときのみ新規開始）。
        if self.remaining_s(now) >= cfg.no_new_approach_remaining_s:
            candidates = self.tracker.candidates(
                now, robot_x_mm=obs.x_mm, robot_y_mm=obs.y_mm
            )
            # 接近中だった目標（割り込み・接触で PATROL に戻った場合）は
            # candidates に出ないため、先頭へ戻して再開する。
            if self._target_track_id is not None:
                current = self.tracker.get(self._target_track_id)
                if current is not None and all(
                    c.track_id != current.track_id for c in candidates
                ):
                    candidates = [current] + list(candidates)
            for cand in candidates:
                if cand.cell in excluded:
                    continue
                if not self.field_map.in_bounds(*cand.cell):
                    continue
                if self.field_map.cell_kind(*cand.cell) == CellKind.OPPONENT:
                    continue
                if (
                    self.field_map.cell_kind(*cand.cell) == CellKind.UNKNOWN
                    and not fallback
                    and cand.source == "eiffel"
                ):
                    # 陣地未確定セルへの Eiffel 情報だけでの直行はしない
                    # （地図が育てば自陣と確定する。カメラで見えたものは可）。
                    continue
                if self._target_track_id != cand.track_id:
                    self._target_track_id = cand.track_id
                    self._target_started_at = now
                    self._pickup_retries = 0
                    self._approach_resets = 0
                    self.tracker.set_state(cand.track_id, "approaching")
                if cand.cell == obs.cell:
                    self._set_state(now, MissionState.APPROACH)
                    self._approach_steps = 0
                    self._search_turns = 0
                    return self._decide_approach(now, obs)
                self._move_purpose = "ball"
                self._move_target = cand.cell
                return self._issue(
                    now, "move_to_cell",
                    cell=cand.cell, unknown_as_open=fallback,
                )

        # 補完巡回／フォールバック巡回。
        decision = self.patrol.select_target(
            self.field_map, obs.cell, now=now,
            ball_cells=(), excluded=excluded, unknown_as_open=fallback,
        )
        if decision is not None and decision.cell != obs.cell:
            age = self.field_map.unconfirmed_age(decision.cell, now)
            if fallback or age >= cfg.patrol_wait_age_s:
                self._move_purpose = "patrol"
                self._move_target = decision.cell
                return self._issue(
                    now, "move_to_cell",
                    cell=decision.cell, unknown_as_open=fallback,
                )
        if not fallback:
            # Eiffel 死角（担当領域外の自陣地など）の補完巡回。
            dead = self.patrol.select_target(
                self.field_map, obs.cell, now=now,
                ball_cells=(), excluded=excluded, unknown_as_open=True,
            )
            if dead is not None and dead.cell != obs.cell:
                age = self.field_map.unconfirmed_age(dead.cell, now)
                if age >= cfg.patrol_wait_age_s:
                    self._move_purpose = "deadzone"
                    self._move_target = dead.cell
                    return self._issue(
                        now, "move_to_cell",
                        cell=dead.cell, unknown_as_open=True,
                    )

        # 待機して Eiffel を監視する。停止機会に GCAL。
        if self._gcal_due(now):
            return self._issue(now, "gcal")
        self._move_purpose = "wait"
        self._move_target = None
        return self._issue(now, "wait", wait_s=0.5)

    def _decide_approach(
        self, now: float, obs: RobotObservation
    ) -> Optional[Action]:
        cfg = self.config
        # 処理予算超過・残り時間不足では固執しない。
        if now - self._target_started_at > cfg.ball_budget_s:
            self._record(now, "budget_exceeded")
            self._give_up_target(now, obs)
            return self._decide_patrol(now, obs)

        track = (
            self.tracker.get(self._target_track_id)
            if self._target_track_id is not None
            else None
        )
        if track is None:
            # 目標が消えた（誤検出・相手回収など）。巡回へ戻る。
            self._target_track_id = None
            self._set_state(now, MissionState.PATROL)
            return self._decide_patrol(now, obs)

        if self._backoff_pending:
            self._backoff_pending = False
            return self._issue(now, "move_forward", move_mm=-60.0)

        # カメラで最近見えていない場合は旋回して再撮影する。
        camera_fresh = (
            track.last_camera_seen is not None
            and now - track.last_camera_seen <= 3.0
        )
        if not camera_fresh and not obs.camera_balls:
            if self._search_turns < cfg.approach_search_turns:
                self._search_turns += 1
                import math

                bearing = math.degrees(
                    math.atan2(track.y_mm - obs.y_mm, track.x_mm - obs.x_mm)
                )
                # 1回目は推定方位、2回目は反対側も見る。
                target = bearing + (0.0 if self._search_turns == 1 else 120.0)
                return self._issue(
                    now, "turn_to", heading_deg=target % 360.0
                )
            # Eiffel が最近まで見ているなら、ボールはそこにある。
            # 諦めて抑制する前に、セル中心へ寄せ直して再接近する
            # （カメラ死角・遮蔽で見失っただけの可能性が高い）。
            eiffel_fresh = (
                track.last_eiffel_seen is not None
                and now - track.last_eiffel_seen <= 3.0
            )
            if eiffel_fresh and self._approach_resets < 2:
                self._approach_resets += 1
                self._search_turns = 0
                self._approach_steps = 0
                self._record(now, "ball_lost_reposition", f"cell={track.cell}")
                if track.cell == obs.cell:
                    return self._issue(
                        now, "move_forward", move_mm=-90.0
                    )
                self._move_purpose = "ball"
                self._move_target = track.cell
                self._set_state(now, MissionState.PATROL)
                return self._issue(
                    now, "move_to_cell", cell=track.cell,
                    unknown_as_open=False,
                )
            self._record(now, "ball_lost")
            self._give_up_target(now, obs)
            return self._decide_patrol(now, obs)

        plan = self.approach.plan(
            obs.x_mm, obs.y_mm, obs.heading_deg,
            track.x_mm, track.y_mm, field_map=self.field_map,
        )
        if self._approach_steps >= cfg.approach_max_steps:
            # 収束し切らなくても十分近ければ、諦めるより回収を試す
            # （吸引は多少のずれを許容する前提。係数はベンチ実測で更新）。
            if (
                getattr(plan, "distance_mm", 1e9) <= 280.0
                and abs(getattr(plan, "lateral_mm", 1e9)) <= 80.0
                and abs(getattr(plan, "longitudinal_mm", 1e9)) <= 100.0
            ):
                self._record(now, "approach_close_pickup")
                self._set_state(now, MissionState.PICKUP)
                return self._decide(now, obs)
            self._record(now, "approach_not_converged")
            self._give_up_target(now, obs)
            return self._decide_patrol(now, obs)

        if plan.kind == "aligned":
            self._set_state(now, MissionState.PICKUP)
            return self._decide(now, obs)
        self._approach_steps += 1
        if plan.kind == "turn":
            return self._issue(
                now, "turn_to", heading_deg=plan.target_heading_deg
            )
        return self._issue(now, "move_forward", move_mm=plan.move_mm)

    def _decide_carry(
        self, now: float, obs: RobotObservation
    ) -> Optional[Action]:
        if not self.hold.held:
            self._set_state(now, MissionState.PATROL)
            return self._decide_patrol(now, obs)

        # 回収直後など停止機会に GCAL（投擲方位の確度のため）。
        if self._gcal_due(now):
            return self._issue(now, "gcal")

        # 残りわずかで現在位置から安全に投げられるなら即投擲。
        if self.remaining_s(now) < self.config.throw_now_remaining_s:
            decision = self.thrower.evaluate(
                self.field_map, obs.cell, obs.heading_deg,
                held_confirmed=self.hold.held_confirmed,
                pose_confidence=obs.pose_confidence,
            )
            if decision.ok:
                self._set_state(now, MissionState.THROW)
                return self._decide_throw(now, obs)

        excluded = set(self._throw_excluded) | {
            cell for cell, until in self._excluded_until.items()
            if until > now
        }
        selected = self.thrower.select_throw_cell(
            self.field_map, obs.cell, excluded=excluded
        )
        if selected is not None:
            cell, _direction, _cost = selected
            if cell == obs.cell:
                self._set_state(now, MissionState.THROW)
                return self._decide_throw(now, obs)
            self._move_purpose = "throw"
            self._move_target = cell
            return self._issue(
                now, "move_to_cell", cell=cell, unknown_as_open=False
            )

        # 境界がまだ判明していない等で投擲位置が無い。保持したまま
        # 補完巡回して地図を育てる（安全でない投擲はしない）。
        if self.hold.hold_timed_out(now):
            self._record(now, "hold_timeout_no_throw_cell")
        fallback = self._fallback(now)
        decision = self.patrol.select_target(
            self.field_map, obs.cell, now=now,
            ball_cells=(), excluded=list(excluded), unknown_as_open=True,
        )
        if decision is not None and decision.cell != obs.cell:
            self._move_purpose = "carry"
            self._move_target = decision.cell
            return self._issue(
                now, "move_to_cell",
                cell=decision.cell, unknown_as_open=True,
            )
        self._move_purpose = "wait"
        return self._issue(now, "wait", wait_s=0.5)

    def _decide_throw(
        self, now: float, obs: RobotObservation
    ) -> Optional[Action]:
        if not self.hold.held:
            self._set_state(now, MissionState.PATROL)
            return self._decide_patrol(now, obs)

        if not self.hold.held_confirmed:
            # 回収直後は ball_raw の確認がまだ来ていない。位置を
            # 除外せず、確認を待つ（低下が続けば落下判定が働く）。
            self._move_purpose = "wait"
            return self._issue(now, "wait", wait_s=0.2)

        # 境界方向へ正確に正対してから判定する（方位のずれで
        # コーン端が相手陣地を外れる判定落ちを防ぐ）。
        directions = self.thrower.boundary_directions(self.field_map, obs.cell)
        if directions:
            errors = [
                (
                    abs(
                        (obs.heading_deg - _DIR_HEADING_DEG[d] + 180) % 360
                        - 180
                    ),
                    d,
                )
                for d in directions
            ]
            error, direction = min(errors)
            if error > 2.0:
                return self._issue(
                    now, "turn_to", heading_deg=_DIR_HEADING_DEG[direction]
                )

        decision = self.thrower.evaluate(
            self.field_map, obs.cell, obs.heading_deg,
            held_confirmed=self.hold.held_confirmed,
            pose_confidence=obs.pose_confidence,
        )
        if decision.ok:
            return self._issue(
                now, "throw", heading_deg=obs.heading_deg
            )

        # 境界方向へ正対し直せば投げられる場合は旋回する。
        # 既にどれかの境界方向へ正対している場合は旋回しない
        # （隅セルで2方向を行き来するループ防止）。
        directions = self.thrower.boundary_directions(self.field_map, obs.cell)
        errors = [
            (
                abs((obs.heading_deg - _DIR_HEADING_DEG[d] + 180) % 360 - 180),
                d,
            )
            for d in directions
        ]
        if errors and min(e for e, _d in errors) > (
            self.thrower.params.heading_tol_deg
        ):
            _error, direction = min(errors)
            return self._issue(
                now, "turn_to", heading_deg=_DIR_HEADING_DEG[direction]
            )

        # この位置では条件を満たせない。別位置を探す。
        self._throw_attempts += 1
        self._record(
            now, "throw_rejected",
            f"cell={obs.cell} reasons={decision.reasons}",
        )
        self._throw_excluded.add(obs.cell)
        if self._throw_attempts > 5:
            # 全候補を除外し切ったら除外を解いて待機・再探索する
            # （保持したまま止まらない）。
            self._throw_excluded.clear()
            self._throw_attempts = 0
            self._move_purpose = "wait"
            self._set_state(now, MissionState.CARRY)
            return self._issue(now, "wait", wait_s=1.0)
        self._set_state(now, MissionState.CARRY)
        return self._decide_carry(now, obs)
