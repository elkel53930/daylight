"""ボール（半径35mm、連続座標）の配置・着弾・転がり。

設計案 第6.2節。ボールはセル中心とは限らない連続座標 (x_mm, y_mm) で
保持し、セルは所属判定にだけ使う。簡易2Dモデル:

- 転がり: 速度を持ち、摩擦（指数減衰）で減速し、壁線分
  （field_gen の壁、部分壁は短い線分）で反発係数付き反射する。
- 飛行: 投擲直後など壁高50mmを越える間は flying 状態とし、壁衝突を
  無視する。flight_time_s 経過で着弾（landed イベント）し、残速度で
  転がり始める。
- 場外: 中心が外周（0..2880mm）を越えたら out_of_bounds イベントを
  出してボールを除去する。転がり中のボールは外周壁で反射するため
  通常は場外にならない。飛行で外周を越えた場合が場外負け相当。
- 相手着弾プロセス: ポアソン間隔（レート指定）で自陣地のランダム位置に
  ボールが増える。着弾位置は境界近くに偏らせる重み付けができる
  （相手が境界越しに投げ込むため）。

座標系は field_gen と同じ（原点はセル (0,0) の南西隅、mm、東+/北+）。
"""

from __future__ import annotations

import math
import random
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parent.parent))

from field_gen import Cell, Field  # noqa: E402

BALL_RADIUS_MM = 35.0


@dataclass
class BallDynamicsParams:
    """ボール物理・着弾プロセスの係数。ベンチ実測で差し替える前提。"""

    radius_mm: float = BALL_RADIUS_MM
    restitution: float = 0.5        # 壁反射の反発係数（法線成分）
    friction_per_s: float = 0.8     # 転がり摩擦の指数減衰率 [1/s]
    stop_speed_mm_s: float = 5.0    # これ以下で停止とみなす速度
    landing_rate_per_s: float = 0.0  # 相手着弾のポアソンレート（0で無効）
    # 着弾位置の境界偏り: 重み = (1-alpha) + alpha*exp(-境界距離/tau)。
    # alpha=0 で自陣地一様、alpha=1 で境界近くに強く偏る。
    # 相手の投擲も飛距離1セル想定で、着弾は境界隣接セルに強く偏る
    # （仮置き。転がりで内側へ入る分は速度モデルで再現する）。
    landing_boundary_alpha: float = 0.85
    landing_boundary_tau_cells: float = 0.7
    landing_speed_mm_s: float = 300.0  # 着弾直後の転がり初速（平均）
    landing_speed_sigma_mm_s: float = 150.0


@dataclass
class Ball:
    """ボール1個。位置・速度は連続座標 [mm], [mm/s]。"""

    ball_id: int
    x_mm: float
    y_mm: float
    vx_mm_s: float = 0.0
    vy_mm_s: float = 0.0
    radius_mm: float = BALL_RADIUS_MM
    flying: bool = False            # 飛行中は壁衝突を無視する
    flight_time_s: float = 0.0      # 着弾までの残り飛行時間
    spawned_at: float = 0.0         # 配置・着弾時刻（滞留時間の計測用）

    @property
    def speed_mm_s(self) -> float:
        return math.hypot(self.vx_mm_s, self.vy_mm_s)

    def cell(self, cell_mm: float = 180.0) -> Cell:
        """所属セル。盤外では範囲外の座標をそのまま返す。"""
        return (int(self.x_mm // cell_mm), int(self.y_mm // cell_mm))


@dataclass(frozen=True)
class BallEvent:
    """ボール世界のイベント（ログ・評価指標用）。"""

    kind: str       # spawned / landed / wall_bounce / stopped / out_of_bounds
    ball_id: int
    t: float
    x_mm: float
    y_mm: float


class BallWorld:
    """フィールド上の全ボールと着弾プロセスを保持する世界。"""

    def __init__(
        self,
        field_obj: Field,
        params: Optional[BallDynamicsParams] = None,
        *,
        seed: Optional[int] = None,
        rng: Optional[random.Random] = None,
    ):
        self.field = field_obj
        self.params = params or BallDynamicsParams()
        self.rng = rng or random.Random(seed)
        self.balls: Dict[int, Ball] = {}
        self.now: float = 0.0
        self._next_id = 1
        self._wall_segments = field_obj.wall_segments_mm()
        self._next_landing_at: Optional[float] = None
        if self.params.landing_rate_per_s > 0:
            self._schedule_next_landing(from_t=0.0)
        # 着弾セルの重み（境界距離ベース）を事前計算する。
        self._landing_cells: List[Cell] = sorted(field_obj.own_cells)
        self._landing_weights: List[float] = [
            self._landing_weight(cell) for cell in self._landing_cells
        ]

    # ---- 配置 ----

    def add_ball(
        self,
        x_mm: float,
        y_mm: float,
        *,
        vx_mm_s: float = 0.0,
        vy_mm_s: float = 0.0,
        flying: bool = False,
        flight_time_s: float = 0.0,
    ) -> Ball:
        ball = Ball(
            ball_id=self._next_id,
            x_mm=x_mm,
            y_mm=y_mm,
            vx_mm_s=vx_mm_s,
            vy_mm_s=vy_mm_s,
            radius_mm=self.params.radius_mm,
            flying=flying,
            flight_time_s=flight_time_s,
            spawned_at=self.now,
        )
        self._next_id += 1
        self.balls[ball.ball_id] = ball
        return ball

    def remove_ball(self, ball_id: int) -> Optional[Ball]:
        return self.balls.pop(ball_id, None)

    def place_initial_balls(
        self,
        count: int = 2,
        positions_mm: Optional[Sequence[Tuple[float, float]]] = None,
    ) -> List[Ball]:
        """開始時ボール（規定では各陣地2個、位置は事前公表）を置く。

        positions_mm 未指定なら自陣地セルから重複なしでランダムに選び、
        セル中心付近へ置く。
        """
        placed: List[Ball] = []
        if positions_mm is not None:
            for x_mm, y_mm in positions_mm:
                placed.append(self.add_ball(x_mm, y_mm))
            return placed
        cells = self.rng.sample(
            sorted(self.field.own_cells), min(count, len(self.field.own_cells))
        )
        for cell in cells:
            cx, cy = self.field.cell_center_mm(cell)
            # セル中心とは限らない位置に置く（半径ぶん内側へ寄せる）。
            margin = self.params.radius_mm
            half = self.field.cell_mm / 2.0 - margin
            x = cx + self.rng.uniform(-half, half)
            y = cy + self.rng.uniform(-half, half)
            placed.append(self.add_ball(x, y))
        return placed

    def balls_in_cell(self, cell: Cell) -> List[Ball]:
        return [
            b for b in self.balls.values()
            if b.cell(self.field.cell_mm) == cell
        ]

    def ball_positions_mm(self) -> List[Tuple[int, float, float]]:
        """(ball_id, x_mm, y_mm) の一覧。観測モデルへの入力用。"""
        return [(b.ball_id, b.x_mm, b.y_mm) for b in self.balls.values()]

    # ---- 着弾プロセス ----

    def _boundary_distance_cells(self, cell: Cell) -> int:
        """境界セルまでのマンハッタン距離（境界セル自身は0）。"""
        boundary = self.field.boundary_cells()
        if cell in boundary:
            return 0
        # 自陣地内 BFS（壁は無視し、陣地形状だけを見る近似）。
        seen = {cell}
        frontier = [cell]
        dist = 0
        while frontier:
            dist += 1
            nxt = []
            for x, y in frontier:
                for dx, dy in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                    nb = (x + dx, y + dy)
                    if nb in seen or nb not in self.field.own_cells:
                        continue
                    if nb in boundary:
                        return dist
                    seen.add(nb)
                    nxt.append(nb)
            frontier = nxt
        return dist

    def _landing_weight(self, cell: Cell) -> float:
        p = self.params
        d = self._boundary_distance_cells(cell)
        return (1.0 - p.landing_boundary_alpha) + p.landing_boundary_alpha * math.exp(
            -d / max(p.landing_boundary_tau_cells, 1e-9)
        )

    def _schedule_next_landing(self, from_t: float) -> None:
        rate = self.params.landing_rate_per_s
        self._next_landing_at = from_t + self.rng.expovariate(rate)

    def spawn_landing_ball(self) -> Ball:
        """着弾プロセスのボール1個を自陣地へ増やす。"""
        cell = self.rng.choices(
            self._landing_cells, weights=self._landing_weights, k=1
        )[0]
        margin = self.params.radius_mm
        x = cell[0] * self.field.cell_mm + self.rng.uniform(
            margin, self.field.cell_mm - margin
        )
        y = cell[1] * self.field.cell_mm + self.rng.uniform(
            margin, self.field.cell_mm - margin
        )
        speed = max(
            0.0,
            self.rng.gauss(
                self.params.landing_speed_mm_s,
                self.params.landing_speed_sigma_mm_s,
            ),
        )
        angle = self.rng.uniform(0.0, 2.0 * math.pi)
        return self.add_ball(
            x, y,
            vx_mm_s=speed * math.cos(angle),
            vy_mm_s=speed * math.sin(angle),
        )

    # ---- 時間発展 ----

    def step(self, dt: float) -> List[BallEvent]:
        """dt 秒進める。着弾・反射・着地・場外のイベントを返す。"""
        if dt < 0:
            raise ValueError("dt must be non-negative")
        events: List[BallEvent] = []
        t_end = self.now + dt

        # 着弾プロセス（ポアソン間隔）。step 内で複数回起きうるため、
        # 着弾時刻で区切って既存ボールの移動時間を欠かさない。
        while (
            self._next_landing_at is not None
            and self._next_landing_at <= t_end
        ):
            segment = self._next_landing_at - self.now
            if segment > 0:
                events.extend(
                    self._move_balls(segment, self._next_landing_at)
                )
            self.now = self._next_landing_at
            ball = self.spawn_landing_ball()
            events.append(
                BallEvent("spawned", ball.ball_id, self.now, ball.x_mm, ball.y_mm)
            )
            self._schedule_next_landing(from_t=self.now)

        remaining = t_end - self.now
        self.now = t_end
        if remaining > 0:
            events.extend(self._move_balls(remaining, t_end))
        return events

    def _move_balls(self, dt: float, t_end: float) -> List[BallEvent]:
        events: List[BallEvent] = []
        # すり抜け防止: 1サブステップの移動量を半径以下に抑える。
        max_speed = max(
            (b.speed_mm_s for b in self.balls.values()), default=0.0
        )
        if max_speed > 0:
            substeps = int(math.ceil(max_speed * dt / self.params.radius_mm))
            substeps = max(1, min(substeps, 200))
        else:
            substeps = 1
        sub_dt = dt / substeps

        for _ in range(substeps):
            for ball in list(self.balls.values()):
                self._move_ball(ball, sub_dt, t_end, events)
        return events

    def _move_ball(
        self, ball: Ball, dt: float, t: float, events: List[BallEvent]
    ) -> None:
        if ball.flying:
            ball.flight_time_s -= dt
            if ball.flight_time_s <= 0:
                ball.flying = False
                events.append(
                    BallEvent("landed", ball.ball_id, t, ball.x_mm, ball.y_mm)
                )
        else:
            # 転がり摩擦（指数減衰）。飛行中は空気抵抗を無視する近似。
            decay = math.exp(-self.params.friction_per_s * dt)
            ball.vx_mm_s *= decay
            ball.vy_mm_s *= decay
            if 0 < ball.speed_mm_s < self.params.stop_speed_mm_s:
                ball.vx_mm_s = 0.0
                ball.vy_mm_s = 0.0
                events.append(
                    BallEvent("stopped", ball.ball_id, t, ball.x_mm, ball.y_mm)
                )

        ball.x_mm += ball.vx_mm_s * dt
        ball.y_mm += ball.vy_mm_s * dt

        # 場外判定（中心が外周を越えたら場外）。
        width = self.field.width_mm
        if not (0.0 <= ball.x_mm <= width and 0.0 <= ball.y_mm <= width):
            events.append(
                BallEvent(
                    "out_of_bounds", ball.ball_id, t, ball.x_mm, ball.y_mm
                )
            )
            self.balls.pop(ball.ball_id, None)
            return

        if not ball.flying:
            self._collide_with_walls(ball, t, events)

    def _collide_with_walls(
        self, ball: Ball, t: float, events: List[BallEvent]
    ) -> None:
        """壁線分との円衝突。めり込みを押し戻し、法線成分を反射する。"""
        r = ball.radius_mm
        for _key, x1, y1, x2, y2 in self._wall_segments:
            # 線分上の最近点。
            dx, dy = x2 - x1, y2 - y1
            length_sq = dx * dx + dy * dy
            if length_sq == 0:
                continue
            u = ((ball.x_mm - x1) * dx + (ball.y_mm - y1) * dy) / length_sq
            u = max(0.0, min(1.0, u))
            cx, cy = x1 + u * dx, y1 + u * dy
            nx, ny = ball.x_mm - cx, ball.y_mm - cy
            dist = math.hypot(nx, ny)
            if dist >= r:
                continue
            if dist < 1e-9:
                # 中心が線分上にある退化ケース: 線分の法線方向へ押し出す。
                seg_len = math.sqrt(length_sq)
                nx, ny = -dy / seg_len, dx / seg_len
                dist = 0.0
            else:
                nx, ny = nx / dist, ny / dist
            # めり込み解消。
            ball.x_mm = cx + nx * r
            ball.y_mm = cy + ny * r
            # 速度の法線成分を反発係数付きで反射（近づいているときのみ）。
            vn = ball.vx_mm_s * nx + ball.vy_mm_s * ny
            if vn < 0:
                e = self.params.restitution
                ball.vx_mm_s -= (1.0 + e) * vn * nx
                ball.vy_mm_s -= (1.0 + e) * vn * ny
                events.append(
                    BallEvent(
                        "wall_bounce", ball.ball_id, t, ball.x_mm, ball.y_mm
                    )
                )
