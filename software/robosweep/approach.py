"""ボールへの閉ループ接近制御（設計案 第5.3節）。

遠方の距離推定が粗いことを前提に、撮影→小移動を繰り返す視覚サーボ
接近の1ステップを計画する純粋関数的なモジュール。実機の移動指令
（jog_turn / jog_forward 等）への変換は上位（mission）の責務。

希望姿勢は「ボールから scoop_offset_mm 手前に機体中心、機体はボールを
向く」。ボールが確定壁に近い場合は接近方向を壁に平行にする
（正面から寄せると壁に当たる／ボールを押し込むため。設計5.3-4）。

座標系: col=x（東が+）、row=y（北が+）、1セル180mm、連続座標 mm の
原点はセル (0,0) の南西隅。角度は度、0=東、反時計回り正。
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

sys.path.insert(0, str(Path(__file__).parent.parent / "micromouse"))
sys.path.insert(0, str(Path(__file__).parent))

from maze import Direction, WallState  # noqa: E402

from field_map import CellKind  # noqa: E402

# field_map が micromouse を先頭へ入れるため、自ディレクトリを戻す
# （micromouse/config.py が robosweep/config.py を隠さないように）。
sys.path.insert(0, str(Path(__file__).parent))

CELL_SIZE_MM = 180.0


@dataclass
class ApproachParams:
    scoop_offset_mm: float = 140.0     # 整列時の機体中心-ボール中心距離
    lateral_tol_mm: float = 20.0       # 横ずれ許容（設計5.3-3 初期値）
    longitudinal_tol_mm: float = 30.0  # 前後ずれ許容（同上）
    heading_tol_deg: float = 10.0
    max_step_mm: float = 180.0         # 1ステップの最大移動量
    min_step_mm: float = 30.0          # 近距離で許容する最小ステップ目安
    turn_threshold_deg: float = 15.0   # これを超えたらまず旋回する
    wall_near_mm: float = 70.0         # 壁際とみなすボール-壁距離


@dataclass
class ApproachStep:
    kind: str  # "turn" / "move" / "aligned"
    target_heading_deg: float   # turn/move の目標方位 [0,360)
    move_mm: float              # move の前進量（turn/aligned では0）
    lateral_mm: float           # 希望方位フレームでボールが左へずれた量
    longitudinal_mm: float      # ボールまでの前方距離 - scoop_offset
    distance_mm: float          # 機体中心-ボール中心の推定距離
    heading_error_deg: float    # desired_heading - 現在方位（符号付き）
    desired_x_mm: float
    desired_y_mm: float
    desired_heading_deg: float


def _wrap_deg(angle: float) -> float:
    """角度を (-180, 180] へ正規化する。"""
    return (angle + 180.0) % 360.0 - 180.0


def _norm_deg(angle: float) -> float:
    return angle % 360.0


def catch_probability(
    lateral_mm: float,
    longitudinal_mm: float,
    heading_error_deg: float = 0.0,
    *,
    near_wall: bool = False,
    lateral_sigma_mm: float = 35.0,
    longitudinal_sigma_mm: float = 45.0,
    heading_sigma_deg: float = 20.0,
    base: float = 0.95,
) -> float:
    """位置ずれに対するキャッチ成功確率（2次元ガウス型）。

    係数はベンチ実測（設計案 第8.2節）で差し替える前提の初期値。
    near_wall のときは壁際の難しさとして確率を割り引く。
    """
    def term(value: float, sigma: float) -> float:
        if sigma <= 0:
            return 0.0 if value == 0 else float("inf")
        return (value / sigma) ** 2

    exponent = -0.5 * (
        term(lateral_mm, lateral_sigma_mm)
        + term(longitudinal_mm, longitudinal_sigma_mm)
        + term(heading_error_deg, heading_sigma_deg)
    )
    prob = base * math.exp(exponent) if exponent > -745 else 0.0
    if near_wall:
        prob *= 0.75
    return max(0.0, min(1.0, prob))


class ApproachController:
    """接近1ステップ（turn / move / aligned）を計画する。"""

    def __init__(self, params: Optional[ApproachParams] = None):
        self.params = params or ApproachParams()

    def plan(
        self,
        robot_x_mm: float,
        robot_y_mm: float,
        robot_heading_deg: float,
        ball_x_mm: float,
        ball_y_mm: float,
        field_map=None,
    ) -> ApproachStep:
        """現在の推定姿勢とボール位置から次の1ステップを返す。

        field_map が与えられた場合のみ壁際判定（平行接近）を行う。
        """
        p = self.params
        dx = ball_x_mm - robot_x_mm
        dy = ball_y_mm - robot_y_mm
        distance = math.hypot(dx, dy)

        desired_heading = self._desired_heading(
            robot_x_mm, robot_y_mm, robot_heading_deg,
            ball_x_mm, ball_y_mm, field_map,
        )
        rad = math.radians(desired_heading)
        ux, uy = math.cos(rad), math.sin(rad)      # 希望方位の前方
        lx, ly = -uy, ux                            # 左方向
        desired_x = ball_x_mm - p.scoop_offset_mm * ux
        desired_y = ball_y_mm - p.scoop_offset_mm * uy

        lateral = dx * lx + dy * ly
        longitudinal = dx * ux + dy * uy - p.scoop_offset_mm
        heading_error = _wrap_deg(desired_heading - robot_heading_deg)

        def step(kind: str, target_heading: float, move_mm: float) -> ApproachStep:
            return ApproachStep(
                kind=kind,
                target_heading_deg=_norm_deg(target_heading),
                move_mm=move_mm,
                lateral_mm=lateral,
                longitudinal_mm=longitudinal,
                distance_mm=distance,
                heading_error_deg=heading_error,
                desired_x_mm=desired_x,
                desired_y_mm=desired_y,
                desired_heading_deg=_norm_deg(desired_heading),
            )

        pos_aligned = (
            abs(lateral) <= p.lateral_tol_mm
            and abs(longitudinal) <= p.longitudinal_tol_mm
        )
        if pos_aligned and abs(heading_error) <= p.heading_tol_deg:
            return step("aligned", desired_heading, 0.0)

        to_desired_x = desired_x - robot_x_mm
        to_desired_y = desired_y - robot_y_mm
        dist_desired = math.hypot(to_desired_x, to_desired_y)

        # 最終整列近傍では希望位置方向（近すぎて不安定）ではなく
        # 希望方位へ旋回する。
        final_near = dist_desired <= max(p.lateral_tol_mm, p.longitudinal_tol_mm)
        if pos_aligned or (final_near and abs(heading_error) > p.heading_tol_deg):
            return step("turn", desired_heading, 0.0)

        bearing_desired = math.degrees(math.atan2(to_desired_y, to_desired_x))
        if abs(_wrap_deg(bearing_desired - robot_heading_deg)) > p.turn_threshold_deg:
            return step("turn", bearing_desired, 0.0)

        # 行き過ぎ防止: 希望位置までの距離以下、max_step 以下、
        # 推定距離の半分以下を目安にし、近距離では min_step 程度まで許容。
        cap = min(
            p.max_step_mm,
            dist_desired,
            max(p.min_step_mm, distance / 2.0),
        )
        return step("move", bearing_desired, max(0.0, cap))

    # ---- 希望方位の決定 ----

    def _desired_heading(
        self,
        robot_x_mm: float,
        robot_y_mm: float,
        robot_heading_deg: float,
        ball_x_mm: float,
        ball_y_mm: float,
        field_map,
    ) -> float:
        """通常は機体→ボール方向。壁際では壁に平行な方向。"""
        normal = math.degrees(
            math.atan2(ball_y_mm - robot_y_mm, ball_x_mm - robot_x_mm)
        )
        if field_map is None:
            return normal

        wall_dir = self._nearest_wall_direction(field_map, ball_x_mm, ball_y_mm)
        if wall_dir is None:
            return normal

        # 壁に平行な2方向（壁が北/南なら東/西、東/西なら北/南）。
        if wall_dir in (Direction.NORTH, Direction.SOUTH):
            candidates = (0.0, 180.0)
        else:
            candidates = (90.0, 270.0)

        valid = []
        for heading in candidates:
            rad = math.radians(heading)
            desired_x = ball_x_mm - self.params.scoop_offset_mm * math.cos(rad)
            desired_y = ball_y_mm - self.params.scoop_offset_mm * math.sin(rad)
            if self._desired_pos_ok(field_map, desired_x, desired_y):
                # 機体から見て自然な方: 希望位置が近く、旋回も小さい方。
                dist = math.hypot(desired_x - robot_x_mm, desired_y - robot_y_mm)
                turn = abs(_wrap_deg(heading - robot_heading_deg))
                valid.append((dist + turn, heading))
        if not valid:
            # 平行接近の希望位置が盤外/相手セルなら通常方向へ戻す。
            return normal
        valid.sort()
        return valid[0][1]

    def _nearest_wall_direction(
        self, field_map, ball_x_mm: float, ball_y_mm: float
    ) -> Optional[Direction]:
        """ボールが wall_near_mm 以内まで近い確定壁の方位（無ければ None）。"""
        bx = int(math.floor(ball_x_mm / CELL_SIZE_MM))
        by = int(math.floor(ball_y_mm / CELL_SIZE_MM))
        if not field_map.in_bounds(bx, by):
            return None
        # セル各辺までの距離（辺の線分への距離はセル内なのでこれでよい）。
        edge_dist = {
            Direction.NORTH: (by + 1) * CELL_SIZE_MM - ball_y_mm,
            Direction.SOUTH: ball_y_mm - by * CELL_SIZE_MM,
            Direction.EAST: (bx + 1) * CELL_SIZE_MM - ball_x_mm,
            Direction.WEST: ball_x_mm - bx * CELL_SIZE_MM,
        }
        best: Optional[Tuple[float, Direction]] = None
        for direction, dist in edge_dist.items():
            if dist > self.params.wall_near_mm:
                continue
            if field_map.wall(bx, by, direction) != WallState.WALL:
                continue
            if best is None or dist < best[0]:
                best = (dist, direction)
        return best[1] if best else None

    @staticmethod
    def _desired_pos_ok(field_map, x_mm: float, y_mm: float) -> bool:
        """希望位置が盤内かつ相手セルでないこと。"""
        size_mm = field_map.size * CELL_SIZE_MM
        if not (0.0 <= x_mm < size_mm and 0.0 <= y_mm < size_mm):
            return False
        cx = int(math.floor(x_mm / CELL_SIZE_MM))
        cy = int(math.floor(y_mm / CELL_SIZE_MM))
        return field_map.cell_kind(cx, cy) != CellKind.OPPONENT
