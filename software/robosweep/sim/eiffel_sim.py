"""Eiffel 俯瞰カメラ観測モデル（実機 /status.json の再現）。

設計案 第6.4節。真の壁配置・ボール連続座標から、実機と同じ形式の
status.json を各 Eiffel の「ローカル座標」で生成する。座標変換
（北西側の鏡像 row'=15-row、壁南北入替）は eiffel_client 側が
行うため、ここでは逆変換してローカル座標で出す:

自陣地は西半分 col0-7 / row0-15（8x16、境界は col7/8 間の直線）。
Eiffel 2台で自陣地を覆う:
- eiffel_sw（南西隅 (0,0)、北東向き）: 担当は全体 col0-7 / row0-7。
  ローカル座標 = 全体座標そのまま。
- eiffel_nw（北西隅 (0,16)、南東向き）: 担当は全体 col0-7 / row8-15。
  ローカル col = 全体 col、ローカル row = 15 - 全体 row。
  ローカル壁 N = 全体壁 S、ローカル壁 S = 全体壁 N（E/W はそのまま）。
  これは eiffel_client.transform_cell / transform_ball の逆変換であり、
  クライアントを通すと全体座標へ戻る（テストで固定する）。
  本人の「(16,0) 側」表記との対応は実機確認が必要。

再現する誤差要素（係数は EiffelNoiseParams で差し替え、全てゼロなら
完全観測になる）:
- 壁の誤検出・見落とし: 辺ごとに確率で反転。部分壁の辺は誤判定率が
  上がる。時間相関: 前回誤った辺は誤り続けやすい（同じ辺の誤り状態を
  確率 temporal_correlation で保持し、それ以外は再抽選する）。
  同一フレーム内で隣接セルが共有する辺は同じ観測値になる。
- ボールセル: セル境界にまたがるボールは隣接セルへ誤帰属しうる。
  機体がボールセル内・近傍にいると遮蔽で見落としやすい。
  低確率の誤検出（黄色い非ボール物体相当）も入る。
  yellow_frac はセル内黄色面積比の擬似値。
- 5FPSサンプリング: sample_period_s（既定0.2秒）未満の再取得では
  同じ last_update の観測を返す。通信遅延 delay_s は「古いスナップ
  ショットを返す」形で再現する。
- 途絶注入: 台ごとに途絶時間区間を指定でき、途絶中の fetcher は
  ConnectionError を送出する（実機の通信失敗の再現）。鮮度判定
  （正常/劣化/途絶）は eiffel_client 側の責務。

時刻は注入された clock（Callable[[], float]、秒）で得る。
sim_base の仮想時計と共有することで、競技ループ全体が決定的になる。
"""

from __future__ import annotations

import copy
import math
import random
import sys
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parent.parent))

from field_gen import Cell, EdgeKey, Field, edge_key  # noqa: E402

Clock = Callable[[], float]
BallProvider = Callable[[], Sequence[Tuple[int, float, float]]]
RobotCellProvider = Callable[[], Optional[Cell]]

# 台の定義: (名前, 鏡像軸, 担当する全体 col 範囲, 担当する全体 row 範囲)。
UNITS = (
    ("eiffel_sw", "", range(0, 8), range(0, 8)),
    ("eiffel_nw", "row", range(0, 8), range(8, 16)),
)
COVERAGE_COLS = range(0, 8)
_EPOCH = datetime(2026, 1, 1, tzinfo=timezone.utc)


@dataclass
class EiffelNoiseParams:
    """Eiffel 観測ノイズ係数。全てゼロなら完全観測（遅延・途絶除く）。"""

    wall_false_positive_prob: float = 0.01   # 壁なし辺を壁ありと誤検出
    wall_false_negative_prob: float = 0.01   # 壁あり辺を見落とし
    partial_wall_error_prob: float = 0.2     # 部分壁の辺の誤判定率（上乗せでなく置換）
    temporal_correlation: float = 0.8        # 辺の誤り状態を次フレームへ保持する確率
    walls_invalid_prob: float = 0.0          # walls_valid=False になる辺の割合
    ball_miss_prob: float = 0.02             # ボール見落とし（基本）
    ball_occlusion_miss_prob: float = 0.5    # 機体近傍での遮蔽見落とし
    occlusion_radius_cells: int = 1          # 遮蔽とみなす機体とのチェビシェフ距離
    ball_misattribute_prob: float = 0.3      # 境界またぎ時の隣接セル誤帰属
    ball_false_positive_prob: float = 0.01   # フレームごとに誤検出ボールが出る確率
    yellow_frac_sigma: float = 0.01          # yellow_frac のノイズ標準偏差
    sample_period_s: float = 0.2             # スキャン周期（5FPS）
    delay_s: float = 0.0                     # 通信遅延（古い観測を返す）
    threshold: float = 10.0                  # status.json の threshold（実機値の仮置き）

    @classmethod
    def zero(cls) -> "EiffelNoiseParams":
        """完全観測パラメータ（テスト用）。サンプリング周期は維持する。"""
        return cls(
            wall_false_positive_prob=0.0,
            wall_false_negative_prob=0.0,
            partial_wall_error_prob=0.0,
            temporal_correlation=0.0,
            walls_invalid_prob=0.0,
            ball_miss_prob=0.0,
            ball_occlusion_miss_prob=0.0,
            ball_misattribute_prob=0.0,
            ball_false_positive_prob=0.0,
            yellow_frac_sigma=0.0,
            delay_s=0.0,
        )


@dataclass
class _UnitState:
    name: str
    mirror_axis: str
    cols: range
    rows: range
    # 辺ごとの誤り状態（時間相関用）: EdgeKey -> 前フレームで反転したか
    edge_flip_state: Dict[EdgeKey, bool] = field(default_factory=dict)
    # スナップショット履歴: [(sample_t, status_dict), ...]（遅延再現用）
    snapshots: List[Tuple[float, dict]] = field(default_factory=list)
    next_sample_t: float = 0.0
    outages: List[Tuple[float, float]] = field(default_factory=list)


class EiffelSim:
    """Eiffel 2台分の観測生成と、eiffel_client 用 fetcher の提供。"""

    def __init__(
        self,
        field_obj: Field,
        ball_provider: BallProvider,
        params: Optional[EiffelNoiseParams] = None,
        *,
        clock: Clock,
        robot_cell_provider: Optional[RobotCellProvider] = None,
        seed: Optional[int] = None,
        rng: Optional[random.Random] = None,
        url_to_unit: Optional[Dict[str, str]] = None,
    ):
        self.field = field_obj
        self._ball_provider = ball_provider
        self.params = params or EiffelNoiseParams()
        self._clock = clock
        self._robot_cell_provider = robot_cell_provider or (lambda: None)
        self.rng = rng or random.Random(seed)
        self._url_to_unit = dict(url_to_unit or {})
        self._units: Dict[str, _UnitState] = {
            name: _UnitState(name=name, mirror_axis=axis, cols=cols, rows=rows)
            for name, axis, cols, rows in UNITS
        }

    # ---- 途絶注入 ----

    def set_outage(self, unit_name: str, start_s: float, end_s: float) -> None:
        """台ごとの途絶区間 [start_s, end_s) を追加する。"""
        if end_s <= start_s:
            raise ValueError("outage end must be after start")
        self._units[unit_name].outages.append((start_s, end_s))

    def set_outage_all(self, start_s: float, end_s: float) -> None:
        """両側途絶区間を追加する。"""
        for name in self._units:
            self.set_outage(name, start_s, end_s)

    def is_outage(self, unit_name: str, now: Optional[float] = None) -> bool:
        if now is None:
            now = self._clock()
        return any(s <= now < e for s, e in self._units[unit_name].outages)

    # ---- fetcher（eiffel_client 接続用） ----

    def fetcher(self, url: str, timeout_s: float) -> dict:
        """EiffelClient の fetcher として使える取得関数。

        URL から台を判別する（url_to_unit 指定が優先、無ければ
        ホスト名の "se"/"sw" で判別）。途絶中は ConnectionError。
        """
        unit_name = self._url_to_unit.get(url) or self._unit_from_url(url)
        return self.fetch(unit_name)

    def fetcher_for(self, unit_name: str) -> Callable[[str, float], dict]:
        """台固定の fetcher を返す（URL 判別が不要な場合用）。"""
        if unit_name not in self._units:
            raise ValueError(f"unknown eiffel unit: {unit_name}")
        return lambda url, timeout_s: self.fetch(unit_name)

    def _unit_from_url(self, url: str) -> str:
        lowered = url.lower()
        if "eiffel_nw" in lowered or "eiffel-nw" in lowered:
            return "eiffel_nw"
        if "eiffel_sw" in lowered or "eiffel-sw" in lowered:
            return "eiffel_sw"
        raise ValueError(f"cannot determine eiffel unit from url: {url}")

    def fetch(self, unit_name: str, now: Optional[float] = None) -> dict:
        """1台分の status.json（ローカル座標）を返す。途絶中は例外。"""
        if now is None:
            now = self._clock()
        unit = self._units[unit_name]
        # スキャン自体は途絶中も続いている想定で、スナップショットは
        # 取得試行のたびに期限到来分を生成しておく（復帰直後に最新が返る）。
        self._capture_due_snapshots(unit, now)
        if self.is_outage(unit_name, now):
            raise ConnectionError(f"eiffel outage (simulated): {unit_name}")
        # deepcopy は重い（モンテカルロの支配項）ため、トップレベルと
        # リストだけ複製する。cells/balls の dict は読み取り専用として
        # 扱うこと（eiffel_client は変換時に複製する）。
        status = self._select_snapshot(unit, now)
        return {
            **status,
            "balls": list(status.get("balls") or []),
            "cells": list(status.get("cells") or []),
        }

    # ---- サンプリング・遅延 ----

    def _capture_due_snapshots(self, unit: _UnitState, now: float) -> None:
        period = self.params.sample_period_s
        while unit.next_sample_t <= now + 1e-9:
            sample_t = unit.next_sample_t
            status = self._generate_status(unit, sample_t)
            unit.snapshots.append((sample_t, status))
            unit.next_sample_t = sample_t + period
        # 遅延再現に必要な分だけ残す（古いものは捨てる）。
        keep_from = now - self.params.delay_s - period
        while len(unit.snapshots) > 1 and unit.snapshots[1][0] <= keep_from:
            unit.snapshots.pop(0)

    def _select_snapshot(self, unit: _UnitState, now: float) -> dict:
        """遅延 delay_s ぶん古いスナップショットを選ぶ。

        delay_s=0 なら最新。該当が無ければ最古を返す（開始直後）。
        0.2秒未満の再取得では同じスナップショット（同じ last_update）
        が返るため、eiffel_client は新規観測として数えない。
        """
        target_t = now - self.params.delay_s
        chosen = unit.snapshots[0][1]
        for sample_t, status in unit.snapshots:
            if sample_t <= target_t + 1e-9:
                chosen = status
            else:
                break
        return chosen

    # ---- status.json 生成 ----

    def _generate_status(self, unit: _UnitState, sample_t: float) -> dict:
        cells = self._generate_cells(unit)
        balls = self._generate_balls(unit)
        return {
            "ready": True,
            "last_update": (_EPOCH + timedelta(seconds=sample_t)).isoformat(),
            "last_error": None,
            "maze_cols": 8,
            "maze_rows": 8,
            "threshold": self.params.threshold,
            "balls": balls,
            "cells": cells,
        }

    def _observed_wall(self, unit: _UnitState, key: EdgeKey) -> bool:
        """辺1本の観測値（誤検出・見落とし・時間相関込み）。

        同一フレーム内の呼び出しでは辺ごとに1回だけ抽選されるよう、
        呼び出し側でフレーム内キャッシュを持つこと。
        """
        p = self.params
        seg = self.field.walls.get(key)
        truth = seg is not None
        if seg is not None and seg.is_partial:
            flip_prob = p.partial_wall_error_prob
        elif truth:
            flip_prob = p.wall_false_negative_prob
        else:
            flip_prob = p.wall_false_positive_prob

        if flip_prob <= 0.0:
            unit.edge_flip_state[key] = False
            return truth
        if flip_prob >= 1.0:
            unit.edge_flip_state[key] = True
            return not truth
        prev_flip = unit.edge_flip_state.get(key)
        if prev_flip is not None and self.rng.random() < p.temporal_correlation:
            flip = prev_flip
        else:
            flip = self.rng.random() < flip_prob
        unit.edge_flip_state[key] = flip
        return truth != flip

    def _generate_cells(self, unit: _UnitState) -> List[dict]:
        # フレーム内の辺観測キャッシュ（共有辺は両セルで同じ値にする）。
        frame_cache: Dict[EdgeKey, bool] = {}

        def observed(key: EdgeKey) -> bool:
            if key not in frame_cache:
                frame_cache[key] = self._observed_wall(unit, key)
            return frame_cache[key]

        cells = []
        for row in unit.rows:
            for col in unit.cols:
                # 全体座標での壁観測。
                global_walls = {
                    d: observed(edge_key(col, row, d)) for d in "NESW"
                }
                global_valid = {
                    d: self.rng.random() >= self.params.walls_invalid_prob
                    for d in "NESW"
                }
                if unit.mirror_axis == "row":
                    local_row = (self.field.size - 1) - row
                    walls = {
                        "N": global_walls["S"],
                        "S": global_walls["N"],
                        "E": global_walls["E"],
                        "W": global_walls["W"],
                    }
                    valid = {
                        "N": global_valid["S"],
                        "S": global_valid["N"],
                        "E": global_valid["E"],
                        "W": global_valid["W"],
                    }
                else:
                    local_row = row
                    walls, valid = global_walls, global_valid
                cells.append(
                    {
                        "col": col,
                        "row": local_row,
                        "walls": walls,
                        "walls_valid": valid,
                    }
                )
        cells.sort(key=lambda c: (c["row"], c["col"]))
        return cells

    def _yellow_frac(self, x_mm: float, y_mm: float, cell: Cell) -> float:
        """セル内黄色面積比の擬似値。

        ボール断面積 / セル面積を基準に、セル境界へはみ出す分だけ
        減らす近似。ノイズ sigma=0 なら決定的。
        """
        cell_mm = self.field.cell_mm
        r = 35.0
        base = math.pi * r * r / (cell_mm * cell_mm)
        # セル中心からのずれが大きいほど、そのセル内の面積比は下がる。
        cx, cy = self.field.cell_center_mm(cell)
        dx = abs(x_mm - cx) / (cell_mm / 2.0)
        dy = abs(y_mm - cy) / (cell_mm / 2.0)
        overlap = max(0.0, 1.0 - 0.5 * max(dx, dy))
        frac = base * overlap
        if self.params.yellow_frac_sigma > 0:
            frac += self.rng.gauss(0.0, self.params.yellow_frac_sigma)
        return max(0.0, min(1.0, frac))

    def _generate_balls(self, unit: _UnitState) -> List[dict]:
        p = self.params
        robot_cell = self._robot_cell_provider()
        reported: Dict[Cell, float] = {}  # 全体セル -> yellow_frac（最大を残す）

        for _ball_id, x_mm, y_mm in self._ball_provider():
            cell = self.field.cell_of_mm(x_mm, y_mm)
            if cell[0] not in unit.cols or cell[1] not in unit.rows:
                continue  # 担当領域外は見えない
            # 遮蔽・見落とし。
            miss_prob = p.ball_miss_prob
            if robot_cell is not None:
                chebyshev = max(
                    abs(robot_cell[0] - cell[0]), abs(robot_cell[1] - cell[1])
                )
                if chebyshev <= p.occlusion_radius_cells:
                    miss_prob = max(miss_prob, p.ball_occlusion_miss_prob)
            if self.rng.random() < miss_prob:
                continue
            # 境界またぎの誤帰属: 中心が境界から半径以内なら隣接セルへ。
            report_cell = cell
            cell_mm = self.field.cell_mm
            local_x = x_mm - cell[0] * cell_mm
            local_y = y_mm - cell[1] * cell_mm
            straddle = []
            if local_x < 35.0:
                straddle.append((cell[0] - 1, cell[1]))
            if local_x > cell_mm - 35.0:
                straddle.append((cell[0] + 1, cell[1]))
            if local_y < 35.0:
                straddle.append((cell[0], cell[1] - 1))
            if local_y > cell_mm - 35.0:
                straddle.append((cell[0], cell[1] + 1))
            if straddle and self.rng.random() < p.ball_misattribute_prob:
                candidate = self.rng.choice(straddle)
                # 誤帰属先が担当領域外なら、その台では見失う扱い。
                if candidate[0] in unit.cols and candidate[1] in unit.rows:
                    report_cell = candidate
                else:
                    continue
            frac = self._yellow_frac(x_mm, y_mm, report_cell)
            if frac > reported.get(report_cell, -1.0):
                reported[report_cell] = frac

        # 誤検出（黄色い非ボール物体相当）。
        if self.rng.random() < p.ball_false_positive_prob:
            col = self.rng.choice(list(unit.cols))
            row = self.rng.choice(list(unit.rows))
            if (col, row) not in reported:
                reported[(col, row)] = self.rng.uniform(0.01, 0.05)

        balls = []
        for (col, row), frac in sorted(reported.items()):
            local_row = (
                (self.field.size - 1) - row
                if unit.mirror_axis == "row" else row
            )
            balls.append(
                {"col": col, "row": local_row, "yellow_frac": frac}
            )
        balls.sort(key=lambda b: (b["row"], b["col"]))
        return balls
