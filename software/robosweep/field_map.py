"""陣地・境界・訪問時刻を持つフィールド地図（ハードウェア非依存）。

土台は既存 micromouse/maze.py の Maze（辺単位3状態、隣接整合、距離マップ）。
その上にロボスイープ固有の情報を追加する（設計案 第4節）:

- Eiffel 地図の取り込み・検証: walls_valid が偽の辺は取り込まない。
  同じ辺への観測が複数回一致して初めて確定させる。確定済み辺は
  Eiffel の単発（および継続する）観測では覆さず、矛盾は「要検証」として
  記録する。機体の壁観測は常に優先し、即座に確定させる。
- セル種別: スタートセルから確定済み開放辺で到達可能なセルが自陣地 (OWN)。
  Eiffel 等で観測済みだが到達できないセルは相手陣地 (OPPONENT)、
  未観測セルは未確定 (UNKNOWN)。到達可能性は確定済み辺のみで判定し、
  未確定辺は壁として扱う（誤検出で境界が破れて見える事故の防止）。
- 境界の事前知識: 陣地は左右半分（各8x16）で境界は直線
  （2026-12-24 本人訂正）。自陣が西半分なら境界は col7/8 間で、
  col>=8 は観測前から相手陣地として扱う（Eiffel は自陣しか覆わない
  ため、これが無いと境界判定ができない）。境界位置が事前に既知で
  あることは要確認事項で、boundary_col=None で無効化できる。
- 訪問・確認時刻: セルごとに「最後にボールが無いことを確認した時刻」を
  保持し、巡回優先度に使う。

座標系: col=x（東が+、0〜15）、row=y（北が+、0〜15）。micromouse の
Maze と同じ向き。
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Set, Tuple

# 既存 micromouse の部品を流用する（フラット import の既存流儀に合わせ、
# 兄弟ディレクトリを sys.path に足す。micromouse_app.py 等と同じ方式）。
sys.path.insert(0, str(Path(__file__).parent.parent / "micromouse"))

from maze import Direction, INF, Maze, WallState  # noqa: E402

Cell = Tuple[int, int]

# 辺の正規化キー。水平辺は ("h", col, gy)（gy は格子線の y 座標 0..size、
# セル (col, gy-1) の北辺 = セル (col, gy) の南辺）、
# 垂直辺は ("v", gx, row)（gx は格子線の x 座標 0..size）。
EdgeKey = Tuple[str, int, int]

_DIR_BY_NAME = {
    "N": Direction.NORTH,
    "E": Direction.EAST,
    "S": Direction.SOUTH,
    "W": Direction.WEST,
}


class CellKind(Enum):
    """セル種別。"""

    UNKNOWN = "UNKNOWN"      # 未確定（未観測、または到達可能性が未判定）
    OWN = "OWN"              # 自陣地と確定
    OPPONENT = "OPPONENT"    # 相手陣地と確定


def edge_key(x: int, y: int, d: Direction) -> EdgeKey:
    """セル (x, y) の方位 d の辺を、隣接セルと共通のキーへ正規化する。"""
    if d == Direction.NORTH:
        return ("h", x, y + 1)
    if d == Direction.SOUTH:
        return ("h", x, y)
    if d == Direction.EAST:
        return ("v", x + 1, y)
    return ("v", x, y)  # WEST


@dataclass
class _EdgeVotes:
    """未確定辺への観測投票と、確定辺への矛盾記録。"""

    wall_votes: int = 0
    open_votes: int = 0
    conflict_votes: int = 0        # 確定済み辺と矛盾した Eiffel 観測の回数
    last_source: Optional[str] = None
    last_time: Optional[float] = None


@dataclass
class IngestResult:
    """Eiffel 地図取り込み1回分の結果（ログ・テスト用）。"""

    newly_confirmed: List[Tuple[EdgeKey, bool]] = field(default_factory=list)
    conflicts: List[EdgeKey] = field(default_factory=list)
    skipped_invalid: int = 0       # walls_valid=False で取り込まなかった辺数


class FieldMap:
    """Maze を内包し、陣地判定と Eiffel 取り込み規則を追加した地図。"""

    def __init__(
        self,
        size: int = 16,
        start_cell: Cell = (0, 8),
        confirm_count: int = 3,
        boundary_col: Optional[int] = 8,
    ):
        if confirm_count < 1:
            raise ValueError("confirm_count must be positive")
        self.size = size
        self.start_cell = start_cell
        self.confirm_count = confirm_count
        # col >= boundary_col は相手陣地（直線境界の事前知識）。
        self.boundary_col = boundary_col
        self.maze = Maze(size)
        self._votes: Dict[EdgeKey, _EdgeVotes] = {}
        self._observed_cells: Set[Cell] = set()
        self._last_confirmed_empty: Dict[Cell, float] = {}
        self._needs_verification: Set[EdgeKey] = set()
        self._own_cells_cache: Optional[Set[Cell]] = None
        # スタートセルは自陣地であることが自明なので観測済み扱いにする。
        self._observed_cells.add(start_cell)

    # ---- 基本操作（Maze への委譲） ----

    def in_bounds(self, x: int, y: int) -> bool:
        return self.maze.in_bounds(x, y)

    def wall(self, x: int, y: int, d: Direction) -> WallState:
        return self.maze.wall(x, y, d)

    def can_pass(self, x: int, y: int, d: Direction, *, unknown_as_open: bool) -> bool:
        return self.maze.can_pass(x, y, d, unknown_as_open=unknown_as_open)

    def distance_map(
        self, targets: Iterable[Cell], *, unknown_as_open: bool
    ) -> List[List[int]]:
        return self.maze.distance_map(list(targets), unknown_as_open=unknown_as_open)

    def is_confirmed(self, x: int, y: int, d: Direction) -> bool:
        """辺が確定済み（WALL / OPEN）かどうか。"""
        return self.maze.wall(x, y, d) != WallState.UNKNOWN

    def candidate_wall(self, x: int, y: int, d: Direction) -> Optional[bool]:
        """未確定辺の候補（投票の多数派）。投票が無ければ None。

        経路計画の安全側では使わず、ボール直行の仮採用などに限定する。
        """
        votes = self._votes.get(edge_key(x, y, d))
        if votes is None or (votes.wall_votes == 0 and votes.open_votes == 0):
            return None
        if votes.wall_votes == votes.open_votes:
            return None
        return votes.wall_votes > votes.open_votes

    def needs_verification(self) -> Set[EdgeKey]:
        """Eiffel 観測と確定辺が矛盾し、機体観測での検証が要る辺の集合。"""
        return set(self._needs_verification)

    # ---- 観測の取り込み ----

    def observe_wall_robot(self, x: int, y: int, d: Direction, exists: bool) -> None:
        """機体の壁観測。Eiffel より優先し、即座に確定させる。"""
        self.maze.observe_wall(x, y, d, exists)
        self._own_cells_cache = None
        key = edge_key(x, y, d)
        self._votes.pop(key, None)
        self._needs_verification.discard(key)
        self._observed_cells.add((x, y))
        dx, dy = d.vector
        if self.in_bounds(x + dx, y + dy):
            self._observed_cells.add((x + dx, y + dy))

    def ingest_eiffel_cells(
        self, cells: Iterable[dict], *, source: str, now: float
    ) -> IngestResult:
        """Eiffel の cells（全体座標へ変換済み）を1フレーム分取り込む。

        cells の形式は Eiffel /status.json と同じ:
            [{"col": int, "row": int,
              "walls": {"N": bool, "E": bool, "S": bool, "W": bool},
              "walls_valid": {"N": bool, ...}}, ...]

        同一フレーム内で隣接セルが同じ辺を両側から報告するため、辺ごとに
        1票へ集約してから数える（両側が食い違う辺はそのフレームでは
        投票しない）。確定済み辺と矛盾する観測は辺を覆さず、要検証として
        記録する。
        """
        result = IngestResult()
        # 辺キー -> このフレームの観測値（食い違いは None で無効化）
        frame: Dict[EdgeKey, Optional[bool]] = {}
        for cell in cells:
            x, y = int(cell["col"]), int(cell["row"])
            if not self.in_bounds(x, y):
                continue
            self._observed_cells.add((x, y))
            walls = cell.get("walls") or {}
            valid = cell.get("walls_valid") or {}
            for name, d in _DIR_BY_NAME.items():
                if not valid.get(name, False):
                    result.skipped_invalid += 1
                    continue
                exists = bool(walls.get(name, False))
                key = edge_key(x, y, d)
                if key in frame and frame[key] is not None and frame[key] != exists:
                    frame[key] = None  # 同一フレーム内の矛盾は投票しない
                elif key not in frame:
                    frame[key] = exists

        for key, exists in frame.items():
            if exists is None:
                continue
            self._ingest_edge(key, exists, source=source, now=now, result=result)
        if result.newly_confirmed:
            self._own_cells_cache = None
        return result

    def _ingest_edge(
        self,
        key: EdgeKey,
        exists: bool,
        *,
        source: str,
        now: float,
        result: IngestResult,
    ) -> None:
        x, y, d = self._edge_cell_dir(key)
        current = self.maze.wall(x, y, d)
        votes = self._votes.setdefault(key, _EdgeVotes())
        votes.last_source = source
        votes.last_time = now

        if current != WallState.UNKNOWN:
            # 確定済み辺は Eiffel 観測では覆さない。矛盾だけ記録する。
            if (current == WallState.WALL) != exists:
                votes.conflict_votes += 1
                self._needs_verification.add(key)
                result.conflicts.append(key)
            return

        if exists:
            votes.wall_votes += 1
            votes.open_votes = 0
        else:
            votes.open_votes += 1
            votes.wall_votes = 0

        # 外周辺は Maze 初期化で WALL 確定済みのため、ここへ来るのは内部辺のみ。
        if votes.wall_votes >= self.confirm_count:
            self.maze.set_wall(x, y, d, WallState.WALL)
            result.newly_confirmed.append((key, True))
        elif votes.open_votes >= self.confirm_count:
            self.maze.set_wall(x, y, d, WallState.OPEN)
            result.newly_confirmed.append((key, False))

    def _edge_cell_dir(self, key: EdgeKey) -> Tuple[int, int, Direction]:
        """辺キーから代表セルと方位へ戻す（Maze.set_wall 用）。"""
        kind, a, b = key
        if kind == "h":
            # ("h", col, gy): セル (col, gy) の南辺。gy==size の外周边は
            # セル (col, size-1) の北辺として表す。
            if b >= self.size:
                return (a, self.size - 1, Direction.NORTH)
            return (a, b, Direction.SOUTH)
        # ("v", gx, row): セル (gx, row) の西辺。gx==size は東辺として表す。
        if a >= self.size:
            return (self.size - 1, b, Direction.EAST)
        return (a, b, Direction.WEST)

    # ---- 陣地判定 ----

    def own_cells(self) -> Set[Cell]:
        """スタートセルから確定済み開放辺で到達可能なセル集合（自陣地）。

        辺が確定するたびに変わるが、呼び出し頻度が高い（cell_kind 経由で
        毎 tick 多数回）ためキャッシュする。確定辺が増えたときだけ捨てる。
        返り値はコピーなので呼び出し側が変更してもキャッシュは壊れない。
        """
        if self._own_cells_cache is None:
            dist = self.maze.distance_map(
                [self.start_cell], unknown_as_open=False
            )
            self._own_cells_cache = {
                (x, y)
                for y in range(self.size)
                for x in range(self.size)
                if dist[y][x] < INF
            }
        return set(self._own_cells_cache)

    def cell_kind(self, x: int, y: int, *, own: Optional[Set[Cell]] = None) -> CellKind:
        if self.boundary_col is not None and x >= self.boundary_col:
            return CellKind.OPPONENT
        if own is None:
            own = self.own_cells()
        if (x, y) in own:
            return CellKind.OWN
        if (x, y) in self._observed_cells:
            return CellKind.OPPONENT
        return CellKind.UNKNOWN

    def boundary_cells(self) -> Set[Cell]:
        """境界壁（自陣地と相手陣地の間の確定壁）に隣接する自陣地セル集合。

        投擲位置候補になる。
        """
        own = self.own_cells()
        result: Set[Cell] = set()
        for x, y in own:
            for d in Direction:
                dx, dy = d.vector
                nx, ny = x + dx, y + dy
                if not self.in_bounds(nx, ny):
                    continue
                if self.maze.wall(x, y, d) != WallState.WALL:
                    continue
                if self.cell_kind(nx, ny, own=own) == CellKind.OPPONENT:
                    result.add((x, y))
                    break
        return result

    # ---- 訪問・確認時刻 ----

    def mark_confirmed_empty(self, cell: Cell, now: float) -> None:
        """「そのセルにボールが無いことを確認した」時刻を記録する。"""
        self._last_confirmed_empty[cell] = now
        self._observed_cells.add(cell)
        self.maze.mark_visited(cell[0], cell[1])

    def last_confirmed_empty(self, cell: Cell) -> Optional[float]:
        return self._last_confirmed_empty.get(cell)

    def unconfirmed_age(self, cell: Cell, now: float) -> float:
        """最後の確認からの経過秒。未確認なら無限大。"""
        t = self._last_confirmed_empty.get(cell)
        if t is None:
            return float("inf")
        return max(0.0, now - t)
