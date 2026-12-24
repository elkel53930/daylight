"""目標セルへの経路計画と、簡易シミュレーション上の移動。

経路計画は既存 micromouse/path_planner.py の plan_cell_path /
path_to_motions をそのまま流用する。理由: FieldMap が内包する Maze と
同じ辺単位3状態モデルを前提に、距離マップ＋旋回圧縮まで実装・テスト
済みであり、自前 BFS を書く利点が無いため。依存は maze.py と
path_planner.py の2モジュールのみ（どちらもハード非依存）。

実機のセル走行（判断点幾何、壁センサ補正）は既存 cell_runner.py の
担当で、本モジュールは「目標セルへの経路と命令列」を作るところまで。
M1 では簡易シミュレーション（セル単位の離散移動）で目標到達を検証する。
本格シミュレータは M2 で sim/ 配下に作る。
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).parent.parent / "micromouse"))

from maze import Direction, Pose  # noqa: E402
from path_planner import Motion, path_to_motions, plan_cell_path  # noqa: E402

from field_map import Cell, FieldMap  # noqa: E402


@dataclass
class Route:
    """目標セルへの経路と走行命令列。"""

    path: List[Cell]                 # 現在セルから目標セルまでのセル列
    motions: List[Motion]            # 旋回圧縮済み命令列
    final_heading: Direction

    @property
    def goal(self) -> Cell:
        return self.path[-1]

    @property
    def distance_cells(self) -> int:
        return len(self.path) - 1


class Navigator:
    """現在姿勢（離散セル＋方位）を保持し、目標セルへの経路を計画する。"""

    def __init__(self, field_map: FieldMap, pose: Optional[Pose] = None):
        self.field_map = field_map
        if pose is None:
            sx, sy = field_map.start_cell
            pose = Pose(x=sx, y=sy, heading=Direction.SOUTH)
        self.pose = pose

    @property
    def cell(self) -> Cell:
        return (self.pose.x, self.pose.y)

    def plan_to(
        self, goal: Cell, *, unknown_as_open: bool = False
    ) -> Optional[Route]:
        """目標セルへの経路を計画する。到達不能なら None（止まらず次候補へ）。

        既定は unknown_as_open=False（未知辺は壁とみなす安全側）。
        Eiffel 途絶時のフォールバック探索でのみ True を使う。
        """
        path = plan_cell_path(
            self.field_map.maze,
            self.cell,
            [goal],
            unknown_as_open=unknown_as_open,
        )
        if path is None:
            return None
        motions, final_heading = path_to_motions(path, self.pose.heading)
        return Route(path=list(path), motions=motions, final_heading=final_heading)

    def plan_to_any(
        self, goals: Sequence[Cell], *, unknown_as_open: bool = False
    ) -> Optional[Route]:
        """複数目標のうち到達可能な最も近いものへの経路を計画する。"""
        if not goals:
            return None
        path = plan_cell_path(
            self.field_map.maze,
            self.cell,
            list(goals),
            unknown_as_open=unknown_as_open,
        )
        if path is None:
            return None
        motions, final_heading = path_to_motions(path, self.pose.heading)
        return Route(path=list(path), motions=motions, final_heading=final_heading)


@dataclass
class SimResult:
    """簡易シミュレーションの移動結果。"""

    visited_path: List[Cell] = field(default_factory=list)
    final_pose: Optional[Pose] = None
    elapsed_s: float = 0.0


def simulate_route(
    navigator: Navigator,
    route: Route,
    *,
    now: float = 0.0,
    step_s: float = 1.0,
    mark_confirmed_empty: bool = True,
) -> SimResult:
    """経路をセル単位で辿る簡易シミュレーション（M1 検証用）。

    navigator の姿勢を更新し、通過セルを「ボール無し確認済み」として
    FieldMap に記録する。壁を越える経路が渡された場合は ValueError
    （計画側の不整合をテストで検出するため）。
    """
    field_map = navigator.field_map
    visited: List[Cell] = []
    t = now
    for (x, y), (nx, ny) in zip(route.path, route.path[1:]):
        step = (nx - x, ny - y)
        direction = next((d for d in Direction if d.vector == step), None)
        if direction is None:
            raise ValueError(f"path is not cell-adjacent: {(x, y)} -> {(nx, ny)}")
        if not field_map.can_pass(x, y, direction, unknown_as_open=False):
            raise ValueError(f"path crosses a wall: {(x, y)} {direction.name}")
        navigator.pose = Pose(x=nx, y=ny, heading=direction)
        t += step_s
        visited.append((nx, ny))
        if mark_confirmed_empty:
            field_map.mark_confirmed_empty((nx, ny), t)
    if not route.path[1:]:
        navigator.pose = Pose(
            x=route.goal[0], y=route.goal[1], heading=route.final_heading
        )
    else:
        navigator.pose.heading = route.final_heading
    return SimResult(
        visited_path=visited, final_pose=navigator.pose, elapsed_s=t - now
    )
