"""巡回・ボール直行の目標選定ポリシー（ハードウェア非依存）。

設計案 第3.2節:
- Eiffel がボールセルを示している間は、近いボール・長く残っている
  ボールを優先して直行する。
- ボールが無い間は、未確認時間が長く着弾しやすいセルを優先する
  補完巡回／フォールバック巡回を行う。
  スコア = 未確認時間[s] * 着弾優先度重み - 移動コスト重み * 距離[セル]

目標は自陣地セルに限定する（相手陣地セルを目標に含めない）。
到達不能な候補は除外して次候補を選ぶ（ERROR で止まらない）。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Iterable, List, Optional, Sequence, Set, Tuple

from config import RobosweepConfig
from field_map import Cell, CellKind, FieldMap

# 着弾優先度重み: セル -> 重み。既定は境界セルを重くする。
LandingWeight = Callable[[Cell], float]


@dataclass(frozen=True)
class PatrolDecision:
    """目標選定の結果。"""

    cell: Cell
    reason: str        # "ball"（ボール直行）/ "patrol"（巡回）
    score: float
    distance: int      # 現在セルからの距離[セル]


class PatrolPolicy:
    def __init__(
        self,
        config: Optional[RobosweepConfig] = None,
        *,
        landing_weight: Optional[LandingWeight] = None,
    ):
        self.config = config or RobosweepConfig()
        self._landing_weight = landing_weight

    def select_target(
        self,
        field_map: FieldMap,
        current_cell: Cell,
        *,
        now: float,
        ball_cells: Iterable[Cell] = (),
        excluded: Iterable[Cell] = (),
        unknown_as_open: bool = False,
    ) -> Optional[PatrolDecision]:
        """次の目標セルを選ぶ。候補が無ければ None。

        unknown_as_open=True は Eiffel 途絶時のフォールバック探索用で、
        未知辺を通行可と仮定し、未確定セルも巡回対象に含める。
        """
        excluded_set = set(excluded)
        dist = field_map.distance_map(
            [current_cell], unknown_as_open=unknown_as_open
        )
        own = field_map.own_cells()

        # 1. ボールセル優先: 到達可能な自陣地ボールのうち最も近いもの。
        ball_decision = self._select_ball(
            field_map, dist, own, ball_cells, excluded_set,
            unknown_as_open=unknown_as_open,
        )
        if ball_decision is not None:
            return ball_decision

        # 2. 巡回: 未確認時間と着弾重みでスコアリングする。
        return self._select_patrol(
            field_map, dist, own, current_cell, now, excluded_set,
            unknown_as_open=unknown_as_open,
        )

    def _select_ball(
        self,
        field_map: FieldMap,
        dist: List[List[int]],
        own: Set[Cell],
        ball_cells: Iterable[Cell],
        excluded: Set[Cell],
        *,
        unknown_as_open: bool,
    ) -> Optional[PatrolDecision]:
        best: Optional[PatrolDecision] = None
        for cell in ball_cells:
            cell = (int(cell[0]), int(cell[1]))
            if cell in excluded or not field_map.in_bounds(*cell):
                continue
            # 相手陣地と確定したセルは目標にしない。自陣地未確定でも
            # フォールバック探索中（unknown_as_open）は候補に残す。
            kind = field_map.cell_kind(*cell, own=own)
            if kind == CellKind.OPPONENT:
                continue
            if kind == CellKind.UNKNOWN and not unknown_as_open:
                continue
            d = dist[cell[1]][cell[0]]
            if d >= 10 ** 9:
                continue
            # 近いボールを優先。スコアは距離の負値（大きいほど優先）。
            decision = PatrolDecision(
                cell=cell, reason="ball", score=-float(d), distance=d
            )
            if best is None or decision.score > best.score:
                best = decision
        return best

    def _select_patrol(
        self,
        field_map: FieldMap,
        dist: List[List[int]],
        own: Set[Cell],
        current_cell: Cell,
        now: float,
        excluded: Set[Cell],
        *,
        unknown_as_open: bool,
    ) -> Optional[PatrolDecision]:
        boundary = field_map.boundary_cells()
        best: Optional[PatrolDecision] = None
        for y in range(field_map.size):
            for x in range(field_map.size):
                cell = (x, y)
                if cell == current_cell or cell in excluded:
                    continue
                kind = field_map.cell_kind(x, y, own=own)
                if kind == CellKind.OPPONENT:
                    continue
                if kind == CellKind.UNKNOWN and not unknown_as_open:
                    continue
                d = dist[y][x]
                if d >= 10 ** 9:
                    continue
                age = field_map.unconfirmed_age(cell, now)
                # 未確認（無限大）は競技時間ぶんとして扱い、発散を防ぐ。
                if age == float("inf"):
                    age = self.config.match_duration_s
                weight = self._weight(field_map, cell, own, boundary)
                score = age * weight - self.config.patrol_travel_cost_weight * d
                decision = PatrolDecision(
                    cell=cell, reason="patrol", score=score, distance=d
                )
                if best is None or decision.score > best.score:
                    best = decision
        return best

    def _weight(
        self,
        field_map: FieldMap,
        cell: Cell,
        own: Set[Cell],
        boundary: Set[Cell],
    ) -> float:
        if self._landing_weight is not None:
            return self._landing_weight(cell)
        if cell in boundary:
            return self.config.patrol_boundary_weight
        # 未確定セルに隣接する自陣地セルは、死角確認の価値が高い。
        x, y = cell
        for dx, dy in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            nx, ny = x + dx, y + dy
            if field_map.in_bounds(nx, ny) and (nx, ny) not in own:
                if field_map.cell_kind(nx, ny, own=own) == CellKind.UNKNOWN:
                    return self.config.patrol_unknown_adjacent_weight
        return 1.0
