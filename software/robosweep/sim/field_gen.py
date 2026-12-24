"""ランダムフィールド生成（真の壁配置・陣地形状）。

設計案 第6.1節。フィールドは16x16セル（1セル180mm）、中心点対称な
2陣地（各128セル）に壁で物理的に分断される。スタートセル (0,8) は
自陣地の四隅の一つ（西辺中央）で、Eiffel 2台は南半分
（(0,0) 側 col0-7/row0-7、(16,0) 側 全体 col8-15/row0-7）を監視する。
自陣地が南半分に収まらない部分（北への張り出し）は未確認領域になる。

座標系（M1 と統一）:
- セル座標: col=x（東が+、0..15）、row=y（北が+、0..15）。
- 連続座標 [mm]: 原点はセル (0,0) の南西隅、x 東+、y 北+。
  セル (col,row) は [col*180,(col+1)*180) x [row*180,(row+1)*180)。
- 辺キー: field_map.EdgeKey と同じ正規化を使う。
  水平辺 ("h", col, gy)（gy は格子線 y=0..16）、
  垂直辺 ("v", gx, row)（gx は格子線 x=0..16）。

陣地形状の生成方式:
列ごとに「自陣地の高さ h(x)」を持つ高さ関数で表す。セル (x,y) が
自陣地なのは y < h(x) のとき。中心点対称の条件は h(15-x) = 16 - h(x)
で、これにより自陣地はちょうど128セルになる。h(0)=9 と固定することで
スタート (0,8) が自陣地に入り、(0,9) は相手陣地になるため (0,8) が
自陣地の北西の隅になる。h は西半分（x=0..7）をランダムウォークで
決め、東半分は対称性から決める。境界のうねり（北への張り出し量）は
パラメータで調整できる。

これは「自陣地はおおむね南半分で、北へ張り出す部分がありうる」という
Eiffel 配置前提の形状族であり、任意形状の生成ではない。南辺に境界が
接するような形状（自陣地が南辺の一部を欠く）は生成しない。

壁の生成方式:
- 外周と陣地境界（自陣地セルと相手陣地セルの間の辺）は全て壁。
  境界をまたぐ開放辺は無い（物理的分断）。
- 自陣地内部の壁は迷路状に生成する。自陣地セルの隣接グラフの
  ランダム全域木を開放辺とし（全セル到達可能を保証）、木以外の辺は
  ループ開口率 loop_open_ratio で開放、それ以外を壁にする。
- 相手陣地内部の壁は自陣地の中心点対称像とする（実フィールドの
  対称性を壁配置にも仮定する）。
- 部分壁: 内部壁の一部を「辺の区間 [t0,t1]（0<=t0<t1<=1）だけの壁」
  にする。格子点に壁が接しないケースの再現で、セル間移動は塞がれた
  扱いのままだが、壁線分としては短く保持する。観測モデル
  （eiffel_sim / observation）では部分壁の誤判定率を上げる。
  境界壁・外周壁は部分壁にしない（分断と場外防止を弱めないため）。
"""

from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Dict, FrozenSet, Iterable, List, Optional, Set, Tuple

Cell = Tuple[int, int]
# field_map.EdgeKey と同一形式（import 循環を避けるためここでも定義する）。
EdgeKey = Tuple[str, int, int]

FIELD_SIZE = 16
CELL_MM = 180.0
START_CELL: Cell = (0, 8)
MAX_WALL_TOTAL_M = 60.0  # 規定: 壁全長60m以下

_DIR_VECTORS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
_DIR_NAMES = {"NORTH": "N", "EAST": "E", "SOUTH": "S", "WEST": "W"}


def dir_name(direction) -> str:
    """方位指定を "N"/"E"/"S"/"W" へ正規化する。

    文字列 "N" 等のほか、micromouse.maze.Direction（name が
    "NORTH" 等）も受け付ける。sim 内では文字列を基本とする。
    """
    if isinstance(direction, str):
        d = direction.upper()
        if d in _DIR_VECTORS:
            return d
        if d in _DIR_NAMES:
            return _DIR_NAMES[d]
        raise ValueError(f"unknown direction: {direction!r}")
    name = getattr(direction, "name", None)
    if name in _DIR_NAMES:
        return _DIR_NAMES[name]
    raise ValueError(f"unknown direction: {direction!r}")


def edge_key(x: int, y: int, direction) -> EdgeKey:
    """セル (x,y) の方位 direction の辺を正規化キーへ変換する。"""
    d = dir_name(direction)
    if d == "N":
        return ("h", x, y + 1)
    if d == "S":
        return ("h", x, y)
    if d == "E":
        return ("v", x + 1, y)
    return ("v", x, y)  # W


def mirror_cell(cell: Cell, size: int = FIELD_SIZE) -> Cell:
    """中心点対称セル (15-x, 15-y)。"""
    return (size - 1 - cell[0], size - 1 - cell[1])


def mirror_edge(key: EdgeKey, size: int = FIELD_SIZE) -> EdgeKey:
    """辺の中心点対称像。区間 [t0,t1] は [1-t1, 1-t0] へ反転する。"""
    kind, a, b = key
    if kind == "h":
        return ("h", size - 1 - a, size - b)
    return ("v", size - a, size - 1 - b)


@dataclass(frozen=True)
class WallSegment:
    """辺上の壁区間。t は辺方向の正規化座標（0..1）。

    水平辺 ("h",col,gy) では t は西→東、垂直辺 ("v",gx,row) では
    t は南→北。t0=0 かつ t1=1 が通常の全壁、それ以外が部分壁。
    """

    t0: float = 0.0
    t1: float = 1.0

    def __post_init__(self):
        if not (0.0 <= self.t0 < self.t1 <= 1.0):
            raise ValueError(f"invalid wall segment: [{self.t0}, {self.t1}]")

    @property
    def length_ratio(self) -> float:
        return self.t1 - self.t0

    @property
    def is_partial(self) -> bool:
        return self.t0 > 0.0 or self.t1 < 1.0

    def mirrored(self) -> "WallSegment":
        return WallSegment(1.0 - self.t1, 1.0 - self.t0)


FULL_WALL = WallSegment(0.0, 1.0)


@dataclass
class FieldGenParams:
    """フィールド生成パラメータ。係数は感度評価で差し替える前提。"""

    loop_open_ratio: float = 0.15     # 全域木以外の内部辺を開ける割合
    partial_ratio: float = 0.15       # 内部壁のうち部分壁にする割合
    boundary_step: int = 1            # 境界高さ h のランダムウォーク歩幅上限
    boundary_min_h: int = 3           # h の下限（南への食い込み上限）
    boundary_max_h: int = 13          # h の上限（北への張り出し上限）
    partial_min_len: float = 0.4      # 部分壁区間の長さ下限（辺長比）
    partial_max_len: float = 0.8      # 部分壁区間の長さ上限（辺長比）


def _convex_corners(cells: Set[Cell], size: int) -> Tuple[Cell, ...]:
    """陣地の凸の隅セル（直交する2方向が陣地外）を列挙する。

    スタート候補セルとしての「四隅」の算出に使う。境界がうねる形状では
    隅は4つより多くなりうるため、該当セルを全て保持する。
    """
    corners = []
    for x, y in sorted(cells):
        outside = {
            d: (x + dx, y + dy) not in cells
            for d, (dx, dy) in _DIR_VECTORS.items()
        }
        if (outside["N"] or outside["S"]) and (outside["E"] or outside["W"]):
            # 対向2方向だけが外（直線状の縁）ではなく、直交2方向が外。
            if (outside["N"] and outside["E"]) or (outside["N"] and outside["W"]) \
                    or (outside["S"] and outside["E"]) or (outside["S"] and outside["W"]):
                corners.append((x, y))
    return tuple(corners)


@dataclass
class Field:
    """真のフィールド（陣地・壁配置）。シミュレータの ground truth。

    own_cells と walls（辺キー -> WallSegment、壁が無い辺はキー無し）
    から構成する。opponent_cells / 隅セルは未指定なら導出する。
    テスト用の手作りフィールドもこのコンストラクタで作れる
    （その場合 validate() は通らなくてよい）。
    """

    own_cells: FrozenSet[Cell]
    walls: Dict[EdgeKey, WallSegment]
    size: int = FIELD_SIZE
    cell_mm: float = CELL_MM
    start_cell: Cell = START_CELL
    seed: Optional[int] = None
    opponent_cells: FrozenSet[Cell] = field(default=None)  # type: ignore[assignment]
    own_corners: Tuple[Cell, ...] = field(default=None)  # type: ignore[assignment]
    opponent_corners: Tuple[Cell, ...] = field(default=None)  # type: ignore[assignment]

    def __post_init__(self):
        self.own_cells = frozenset(self.own_cells)
        if self.opponent_cells is None:
            self.opponent_cells = frozenset(
                (x, y)
                for y in range(self.size)
                for x in range(self.size)
                if (x, y) not in self.own_cells
            )
        else:
            self.opponent_cells = frozenset(self.opponent_cells)
        if self.own_corners is None:
            self.own_corners = _convex_corners(set(self.own_cells), self.size)
        if self.opponent_corners is None:
            self.opponent_corners = _convex_corners(
                set(self.opponent_cells), self.size
            )

    # ---- 基本参照 ----

    def in_bounds(self, x: int, y: int) -> bool:
        return 0 <= x < self.size and 0 <= y < self.size

    def is_own(self, cell: Cell) -> bool:
        return cell in self.own_cells

    def wall_segment(self, x: int, y: int, direction) -> Optional[WallSegment]:
        """セル (x,y) の方位方向の壁区間。壁が無ければ None。"""
        return self.walls.get(edge_key(x, y, direction))

    def wall_exists(self, x: int, y: int, direction) -> bool:
        """真の壁有無。部分壁も「塞がれている」扱いで True。"""
        return edge_key(x, y, direction) in self.walls

    def is_partial_wall(self, x: int, y: int, direction) -> bool:
        seg = self.wall_segment(x, y, direction)
        return seg is not None and seg.is_partial

    def can_pass(self, x: int, y: int, direction) -> bool:
        """壁が無く、隣接セルが盤内なら通行可（陣地の区別はしない）。"""
        d = dir_name(direction)
        dx, dy = _DIR_VECTORS[d]
        return self.in_bounds(x + dx, y + dy) and not self.wall_exists(x, y, d)

    def open_neighbors(self, cell: Cell) -> List[Cell]:
        x, y = cell
        result = []
        for d, (dx, dy) in _DIR_VECTORS.items():
            if self.can_pass(x, y, d):
                result.append((x + dx, y + dy))
        return result

    def reachable_from(self, start: Cell) -> Set[Cell]:
        """壁を越えずに到達可能なセル集合（BFS）。"""
        seen = {start}
        stack = [start]
        while stack:
            cell = stack.pop()
            for nb in self.open_neighbors(cell):
                if nb not in seen:
                    seen.add(nb)
                    stack.append(nb)
        return seen

    # ---- 境界・壁集計 ----

    def boundary_edges(self) -> Set[EdgeKey]:
        """自陣地セルと相手陣地セルの間の辺キー集合。"""
        result: Set[EdgeKey] = set()
        for x, y in self.own_cells:
            for d, (dx, dy) in _DIR_VECTORS.items():
                if (x + dx, y + dy) in self.opponent_cells:
                    result.add(edge_key(x, y, d))
        return result

    def boundary_cells(self) -> Set[Cell]:
        """相手陣地に隣接する自陣地セル（投擲位置・着弾偏りの基準）。"""
        result: Set[Cell] = set()
        for x, y in self.own_cells:
            for dx, dy in _DIR_VECTORS.values():
                if (x + dx, y + dy) in self.opponent_cells:
                    result.add((x, y))
                    break
        return result

    def partial_wall_edges(self) -> Set[EdgeKey]:
        return {k for k, seg in self.walls.items() if seg.is_partial}

    def wall_total_length_m(self) -> float:
        """壁全長 [m]。部分壁は区間長で数える。"""
        total_mm = sum(
            seg.length_ratio * self.cell_mm for seg in self.walls.values()
        )
        return total_mm / 1000.0

    # ---- 連続座標 ----

    @property
    def width_mm(self) -> float:
        return self.size * self.cell_mm

    def cell_of_mm(self, x_mm: float, y_mm: float) -> Cell:
        """連続座標の所属セル。盤外では範囲外のセル座標をそのまま返す。"""
        return (int(x_mm // self.cell_mm), int(y_mm // self.cell_mm))

    def cell_center_mm(self, cell: Cell) -> Tuple[float, float]:
        return (
            (cell[0] + 0.5) * self.cell_mm,
            (cell[1] + 0.5) * self.cell_mm,
        )

    def edge_segment_mm(
        self, key: EdgeKey
    ) -> Tuple[float, float, float, float]:
        """辺キーの壁区間を連続座標の線分 (x1,y1,x2,y2) [mm] で返す。

        壁が無い辺では辺全体の線分を返す（呼び出し側で walls を確認）。
        """
        kind, a, b = key
        seg = self.walls.get(key, FULL_WALL)
        c = self.cell_mm
        if kind == "h":
            y = b * c
            return ((a + seg.t0) * c, y, (a + seg.t1) * c, y)
        x = a * c
        return (x, (b + seg.t0) * c, x, (b + seg.t1) * c)

    def wall_segments_mm(
        self,
    ) -> List[Tuple[EdgeKey, float, float, float, float]]:
        """全壁線分 (辺キー, x1, y1, x2, y2) [mm]。ボール衝突判定用。"""
        return [(key, *self.edge_segment_mm(key)) for key in sorted(self.walls)]

    def validate(self) -> List[str]:
        """規定条件の検証。問題の説明リストを返す（空なら合格）。"""
        return validate(self)


def validate(field_obj: Field) -> List[str]:
    """生成フィールドが規定条件を満たすか検証する。

    条件: 自陣地128セル・中心点対称・スタート (0,8) が自陣地の隅・
    境界分断（陣地をまたぐ開放辺なし）・自陣地内全セル到達可能・
    壁全長60m以下・外周壁あり・壁配置の中心点対称。
    """
    errors: List[str] = []
    size = field_obj.size
    own = set(field_obj.own_cells)
    opp = set(field_obj.opponent_cells)

    if len(own) != size * size // 2:
        errors.append(f"own_cells must be {size * size // 2}, got {len(own)}")
    if own & opp:
        errors.append("own and opponent cells overlap")
    if len(own | opp) != size * size:
        errors.append("own + opponent must cover the whole field")
    for cell in own:
        if mirror_cell(cell, size) not in opp:
            errors.append(f"territory not point-symmetric at {cell}")
            break
    if field_obj.start_cell not in own:
        errors.append(f"start cell {field_obj.start_cell} not in own territory")
    if field_obj.start_cell not in field_obj.own_corners:
        errors.append(f"start cell {field_obj.start_cell} is not an own corner")

    # 境界分断: 陣地をまたぐ辺は全て壁。
    for key in field_obj.boundary_edges():
        if key not in field_obj.walls:
            errors.append(f"boundary edge open: {key}")
            break
    # 外周壁。
    for i in range(size):
        for key in (("h", i, 0), ("h", i, size), ("v", 0, i), ("v", size, i)):
            if key not in field_obj.walls:
                errors.append(f"perimeter wall missing: {key}")
                break

    # 到達可能性: スタートから自陣地全セルへ行けること。
    reachable = field_obj.reachable_from(field_obj.start_cell)
    if not own <= reachable:
        errors.append(
            f"own cells unreachable from start: {sorted(own - reachable)[:5]}"
        )
    if reachable & opp:
        errors.append("opponent cells reachable from start (boundary broken)")

    total = field_obj.wall_total_length_m()
    if total > MAX_WALL_TOTAL_M:
        errors.append(f"wall total length {total:.2f}m exceeds {MAX_WALL_TOTAL_M}m")

    # 壁配置の中心点対称（部分壁区間は反転して一致すること）。
    for key, seg in field_obj.walls.items():
        mkey = mirror_edge(key, size)
        mseg = field_obj.walls.get(mkey)
        if mseg is None:
            errors.append(f"wall not point-symmetric: {key} has no mirror")
            break
        want = seg.mirrored()
        if abs(mseg.t0 - want.t0) > 1e-9 or abs(mseg.t1 - want.t1) > 1e-9:
            errors.append(f"wall segment not point-symmetric: {key}")
            break
    return errors


def _generate_heights(rng: random.Random, params: FieldGenParams) -> List[int]:
    """列ごとの自陣地高さ h(x)。h(0)=9、h(15-x)=16-h(x)。"""
    half = FIELD_SIZE // 2
    heights = [0] * FIELD_SIZE
    heights[0] = START_CELL[1] + 1  # (0,8) が自陣地の隅になる高さ9
    for x in range(1, half):
        step = rng.randint(-params.boundary_step, params.boundary_step)
        # 中心付近で高さ8へ寄せる弱い復元力（極端な張り出しの抑制）。
        if heights[x - 1] > 9 and rng.random() < 0.5:
            step -= 1
        elif heights[x - 1] < 7 and rng.random() < 0.5:
            step += 1
        heights[x] = max(
            params.boundary_min_h,
            min(params.boundary_max_h, heights[x - 1] + step),
        )
    for x in range(half):
        heights[FIELD_SIZE - 1 - x] = FIELD_SIZE - heights[x]
    return heights


def generate_field(
    seed: int, params: Optional[FieldGenParams] = None
) -> Field:
    """シード固定で再現可能なランダムフィールドを生成する。"""
    params = params or FieldGenParams()
    rng = random.Random(seed)
    size = FIELD_SIZE

    heights = _generate_heights(rng, params)
    own: Set[Cell] = {
        (x, y) for x in range(size) for y in range(heights[x])
    }

    walls: Dict[EdgeKey, WallSegment] = {}

    # 外周壁。
    for i in range(size):
        walls[("h", i, 0)] = FULL_WALL
        walls[("h", i, size)] = FULL_WALL
        walls[("v", 0, i)] = FULL_WALL
        walls[("v", size, i)] = FULL_WALL

    # 境界壁（陣地をまたぐ辺）。
    for x, y in own:
        for d, (dx, dy) in _DIR_VECTORS.items():
            nb = (x + dx, y + dy)
            if 0 <= nb[0] < size and 0 <= nb[1] < size and nb not in own:
                walls[edge_key(x, y, d)] = FULL_WALL

    # 自陣地内部の隣接辺を列挙し、ランダム全域木（Kruskal）で開放辺を選ぶ。
    internal_edges: List[Tuple[Cell, Cell, EdgeKey]] = []
    for x, y in sorted(own):
        for d in ("E", "N"):  # 各隣接を1回だけ数える
            dx, dy = _DIR_VECTORS[d]
            nb = (x + dx, y + dy)
            if nb in own:
                internal_edges.append(((x, y), nb, edge_key(x, y, d)))
    rng.shuffle(internal_edges)

    parent: Dict[Cell, Cell] = {cell: cell for cell in own}

    def find(cell: Cell) -> Cell:
        while parent[cell] != cell:
            parent[cell] = parent[parent[cell]]
            cell = parent[cell]
        return cell

    tree_edges: Set[EdgeKey] = set()
    for a, b, key in internal_edges:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
            tree_edges.add(key)

    for _a, _b, key in internal_edges:
        if key in tree_edges:
            continue  # 全域木の辺は開放（到達可能性の保証）
        if rng.random() < params.loop_open_ratio:
            continue  # ループ開口
        if rng.random() < params.partial_ratio:
            length = rng.uniform(params.partial_min_len, params.partial_max_len)
            t0 = rng.uniform(0.0, 1.0 - length)
            seg = WallSegment(t0, t0 + length)
        else:
            seg = FULL_WALL
        walls[key] = seg
        # 相手陣地側は中心点対称像（区間は反転）。
        walls[mirror_edge(key, size)] = seg.mirrored()

    return Field(own_cells=frozenset(own), walls=walls, seed=seed)
