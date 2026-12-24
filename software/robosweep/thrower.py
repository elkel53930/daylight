"""投擲位置・向きの判定と保持状態管理（設計案 第7節）。

場外負けを絶対に出さないため、投擲は設計7.2の条件を全て満たす
ときだけ許可する。1つでも欠けたら理由を列挙して不可とし、上位は
条件を満たす位置へ移動するか保持したまま巡回する。

座標系: col=x（東が+）、row=y（北が+）、1セル180mm、連続座標 mm の
原点はセル (0,0) の南西隅。角度は度、0=東、反時計回り正
（北90、西180、南270）。
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent))

from maze import Direction, INF, WallState  # noqa: E402

from field_map import Cell, CellKind  # noqa: E402

# field_map が micromouse を先頭へ入れるため、自ディレクトリを戻す
# （micromouse/config.py が robosweep/config.py を隠さないように）。
sys.path.insert(0, str(Path(__file__).parent))

_DIRECTION_HEADING_DEG = {
    Direction.EAST: 0.0,
    Direction.NORTH: 90.0,
    Direction.WEST: 180.0,
    Direction.SOUTH: 270.0,
}


@dataclass
class ThrowParams:
    """投擲パラメータ。

    飛距離は1セル分しかない（2026-12-24 本人）。境界に隣接する
    自陣セル (x,7) の中心から北へ投げて、境界の向こうの (x,8) 付近に落ちる
    のが限界で、相手陣地の奥へは届かない。ばらつきは仮置きで
    ベンチ実測で差し替える。
    """

    heading_tol_deg: float = 10.0        # 境界壁への正対許容（設計7.2）
    cone_half_angle_deg: float = 25.0    # 方向分散コーンの半角（端の col0/15 を除外する安全側）
    throw_distance_mean_mm: float = 180.0  # 飛距離平均（1セル分）
    throw_distance_sigma_mm: float = 45.0  # 飛距離ばらつき（仮置き）
    # 場外判定に使う最大飛距離の目安（平均+3sigma）。
    throw_range_mm: float = 315.0
    # 着弾中心が境界を越えるために必要な相手奥行きの下限。
    # 隣セル（奥行き180mm）で足りるため、旧360mm前提は廃止。
    min_opponent_depth_mm: float = 90.0
    cone_edge_min_depth_mm: float = 45.0  # コーン端レイの奥行き下限
    hold_timeout_s: float = 60.0         # 保持時間の上限（設計7.4）
    drop_confirm_count: int = 2          # 落下判定に要る連続低下回数
    ball_raw_threshold: int = 100        # ball_raw の保持判定しきい値
    min_pose_confidence: float = 0.5     # 自己位置確度の下限


@dataclass
class ThrowDecision:
    ok: bool
    direction: Optional[Direction]  # 最も近い境界方向（無ければ None）
    reasons: List[str] = field(default_factory=list)  # 不可理由（ok なら空）
    opponent_depth_mm: float = 0.0  # 現在方位レイの相手奥行き


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


class Thrower:
    """境界判定・相手奥行き・投擲可否・投擲セル選定。"""

    def __init__(
        self,
        params: Optional[ThrowParams] = None,
        cell_size_mm: float = 180.0,
    ):
        self.params = params or ThrowParams()
        self.cell_size_mm = float(cell_size_mm)

    # ---- 境界と奥行き ----

    def boundary_directions(self, field_map, cell: Cell) -> List[Direction]:
        """確定壁の向こうが相手セルである方位のリスト。"""
        x, y = cell
        result = []
        if not field_map.in_bounds(x, y):
            return result
        for direction in Direction:
            dx, dy = direction.vector
            nx, ny = x + dx, y + dy
            if not field_map.in_bounds(nx, ny):
                continue
            if field_map.wall(x, y, direction) != WallState.WALL:
                continue
            if field_map.cell_kind(nx, ny) != CellKind.OPPONENT:
                continue
            result.append(direction)
        return result

    def opponent_depth_mm(
        self,
        field_map,
        cell: Cell,
        direction: Direction,
        heading_deg: Optional[float] = None,
    ) -> float:
        """セル中心からレイを飛ばし、相手セル内を進める距離 [mm]。

        heading_deg 省略時は direction の方位。境界を越えて相手セルに
        入ってから、盤外へ抜ける／自陣・未確定セルへ戻るまでの
        連続した相手セル区間の長さを返す。境界を越えなければ0。
        壁そのものはボールの飛行を遮らないものとして無視する
        （境界壁を越えることが前提のため）。
        """
        if heading_deg is None:
            heading_deg = _DIRECTION_HEADING_DEG[direction]
        return self._ray_opponent_depth(field_map, cell, heading_deg)

    def _ray_opponent_depth(
        self, field_map, cell: Cell, heading_deg: float
    ) -> float:
        cs = self.cell_size_mm
        x = (cell[0] + 0.5) * cs
        y = (cell[1] + 0.5) * cs
        rad = math.radians(heading_deg)
        ux, uy = math.cos(rad), math.sin(rad)

        cx, cy = cell
        entered_opponent = False
        depth = 0.0
        # グリッドをセル単位で辿る（DDA）。盤は有限なので必ず終わる。
        for _ in range(4 * field_map.size + 4):
            if not field_map.in_bounds(cx, cy):
                break
            kind = field_map.cell_kind(cx, cy)
            if entered_opponent and kind != CellKind.OPPONENT:
                break  # 自陣・未確定へ戻ったら打ち切り
            # 次の格子線までの距離
            if ux > 1e-12:
                t_x = ((cx + 1) * cs - x) / ux
            elif ux < -1e-12:
                t_x = (cx * cs - x) / ux
            else:
                t_x = float("inf")
            if uy > 1e-12:
                t_y = ((cy + 1) * cs - y) / uy
            elif uy < -1e-12:
                t_y = (cy * cs - y) / uy
            else:
                t_y = float("inf")
            step = min(t_x, t_y)
            if entered_opponent or kind == CellKind.OPPONENT:
                # 相手セルに入った区間だけを数える。開始セルが相手の
                # 場合は「境界を越えた」とはみなさず数えない。
                if entered_opponent:
                    depth += step
            x += ux * step
            y += uy * step
            # 次セルへ（角をちょうど通る場合は両軸進める）
            if abs(t_x - t_y) <= 1e-9:
                cx += 1 if ux > 0 else -1
                cy += 1 if uy > 0 else -1
            elif t_x < t_y:
                cx += 1 if ux > 0 else -1
            else:
                cy += 1 if uy > 0 else -1
            if (
                not entered_opponent
                and field_map.in_bounds(cx, cy)
                and field_map.cell_kind(cx, cy) == CellKind.OPPONENT
                and kind != CellKind.OPPONENT
            ):
                entered_opponent = True
        return depth

    def _ray_exit_distance_mm(
        self, field_map, cell: Cell, heading_deg: float
    ) -> float:
        """セル中心から盤外へ抜けるまでの距離 [mm]。"""
        cs = self.cell_size_mm
        size_mm = field_map.size * cs
        x = (cell[0] + 0.5) * cs
        y = (cell[1] + 0.5) * cs
        rad = math.radians(heading_deg)
        ux, uy = math.cos(rad), math.sin(rad)
        candidates = []
        if ux > 1e-12:
            candidates.append((size_mm - x) / ux)
        elif ux < -1e-12:
            candidates.append((0.0 - x) / ux)
        if uy > 1e-12:
            candidates.append((size_mm - y) / uy)
        elif uy < -1e-12:
            candidates.append((0.0 - y) / uy)
        return min(candidates) if candidates else float("inf")

    # ---- 投擲可否（設計7.2） ----

    def evaluate(
        self,
        field_map,
        cell: Cell,
        heading_deg: float,
        *,
        held_confirmed: bool,
        pose_confidence: float = 1.0,
    ) -> ThrowDecision:
        """設計7.2の全条件を満たすときだけ ok=True。

        条件: 自陣地セルであること、境界壁（確定壁の向こうが相手セル）
        に隣接すること、境界方向へ正対±heading_tol_deg、自己位置確度、
        保持確認、方向コーン±cone_half_angle_deg のレイ（中心含む）が
        throw_range_mm 内で盤外へ抜けず、相手奥行きが
        min_opponent_depth_mm 以上であること。
        """
        p = self.params
        reasons: List[str] = []
        x, y = cell

        if not field_map.in_bounds(x, y):
            return ThrowDecision(
                ok=False, direction=None,
                reasons=["盤外のセルです"], opponent_depth_mm=0.0,
            )

        if field_map.cell_kind(x, y) != CellKind.OWN:
            reasons.append("自陣地セルではありません")

        directions = self.boundary_directions(field_map, cell)
        direction: Optional[Direction] = None
        depth = 0.0
        if not directions:
            reasons.append("確定した境界壁に隣接していません")
        else:
            direction = min(
                directions,
                key=lambda d: abs(
                    _wrap_deg(heading_deg - _DIRECTION_HEADING_DEG[d])
                ),
            )
            error = abs(
                _wrap_deg(heading_deg - _DIRECTION_HEADING_DEG[direction])
            )
            if error > p.heading_tol_deg:
                reasons.append(
                    f"境界方向に正対していません（方位誤差{error:.0f}度）"
                )

            depth = self._ray_opponent_depth(field_map, cell, heading_deg)
            if depth < p.min_opponent_depth_mm:
                reasons.append(
                    f"相手陣地の奥行きが不足しています（{depth:.0f}mm）"
                )
            cone_headings = (
                heading_deg - p.cone_half_angle_deg,
                heading_deg,
                heading_deg + p.cone_half_angle_deg,
            )
            if any(
                self._ray_exit_distance_mm(field_map, cell, h)
                <= p.throw_range_mm
                for h in cone_headings
            ):
                reasons.append("投擲方向コーンが飛距離内で盤外へ抜けます")
            elif any(
                self._ray_opponent_depth(field_map, cell, h)
                < p.cone_edge_min_depth_mm
                for h in (cone_headings[0], cone_headings[2])
            ):
                # 中心は深くてもコーン端が相手陣地を外れる配置は不可。
                reasons.append("投擲方向コーン端の相手奥行きが不足しています")

        if pose_confidence < p.min_pose_confidence:
            reasons.append(
                f"自己位置の確度が不足しています（{pose_confidence:.2f}）"
            )
        if not held_confirmed:
            reasons.append("ボールの保持が確認できていません")

        return ThrowDecision(
            ok=not reasons,
            direction=direction,
            reasons=reasons,
            opponent_depth_mm=depth,
        )

    # ---- 投擲セル選定 ----

    def select_throw_cell(
        self,
        field_map,
        current_cell: Cell,
        *,
        excluded: Iterable = (),
    ) -> Optional[Tuple[Cell, Direction, float]]:
        """境界セル候補から最良の (セル, 方位, スコア) を選ぶ。

        スコア（コスト）= 移動距離（distance_map、unknown_as_open=False
        の安全側経路）[mm換算]。飛距離1セルでは相手奥行きの深さに
        意味がない（隣セルにしか届かない）ため、最も近い境界セルを
        選ぶ。到達不能・候補なしは None。
        excluded は除外するセルの集合（(セル, 方位) 形式も可）。
        """
        excluded_cells = set()
        for item in excluded:
            if (
                isinstance(item, tuple)
                and len(item) == 2
                and isinstance(item[0], tuple)
            ):
                excluded_cells.add((int(item[0][0]), int(item[0][1])))
            else:
                excluded_cells.add((int(item[0]), int(item[1])))

        candidates = [
            c for c in field_map.boundary_cells() if c not in excluded_cells
        ]
        if not candidates:
            return None

        dist = field_map.distance_map([current_cell], unknown_as_open=False)

        best = None  # (score, dist_cells, -depth, cell, direction, depth)
        for cell in candidates:
            dist_cells = dist[cell[1]][cell[0]]
            if dist_cells >= INF:
                continue
            for direction in self.boundary_directions(field_map, cell):
                # evaluate で弾かれる位置（奥行き・コーン不足）は選ばない。
                # 選定と判定が食い違うと保持したまま滞留するため。
                decision = self.evaluate(
                    field_map, cell, _DIRECTION_HEADING_DEG[direction],
                    held_confirmed=True,
                )
                if not decision.ok:
                    continue
                depth = self.opponent_depth_mm(field_map, cell, direction)
                score = dist_cells * self.cell_size_mm
                entry = (score, dist_cells, -depth, cell, direction, depth)
                if best is None or entry < best:
                    best = entry
        if best is None:
            return None
        return (best[3], best[4], best[0])


class HoldManager:
    """ボール保持状態の管理（設計案 第7.4節）。

    ball_raw の ADC 散発エラー（単発0）で落下と誤判定しないよう、
    連続 drop_confirm_count 回の低下で初めて落下とする。
    """

    def __init__(self, params: Optional[ThrowParams] = None):
        self.params = params or ThrowParams()
        self.held: bool = False
        self.hold_started_at: Optional[float] = None
        self._low_count = 0
        self._confirmed = False

    def on_pickup_success(self, now: float) -> None:
        """回収成功。保持確認は update_ball_raw の高値で別途行う。"""
        self.held = True
        self.hold_started_at = now
        self._low_count = 0
        self._confirmed = False

    def on_throw(self, now: float) -> None:
        self._clear()

    def on_drop(self, now: float) -> None:
        self._clear()

    def _clear(self) -> None:
        self.held = False
        self.hold_started_at = None
        self._low_count = 0
        self._confirmed = False

    def update_ball_raw(self, raw: float, now: float) -> Optional[str]:
        """ball_raw 1サンプルを取り込む。落下判定時に "dropped"。

        raw > しきい値で連続低下カウントをリセットし保持確認を記録。
        raw <= しきい値が drop_confirm_count 回連続したら落下とする。
        保持していない間のサンプルは無視する。
        """
        if not self.held:
            return None
        if raw > self.params.ball_raw_threshold:
            self._low_count = 0
            self._confirmed = True
            return None
        self._low_count += 1
        self._confirmed = False
        if self._low_count >= max(1, self.params.drop_confirm_count):
            self._clear()
            return "dropped"
        return None

    @property
    def held_confirmed(self) -> bool:
        """保持中かつ直近サンプルで raw > しきい値を確認済みか。"""
        return self.held and self._confirmed

    def hold_age(self, now: float) -> float:
        if not self.held or self.hold_started_at is None:
            return 0.0
        return max(0.0, now - self.hold_started_at)

    def hold_timed_out(self, now: float) -> bool:
        return self.held and self.hold_age(now) >= self.params.hold_timeout_s
