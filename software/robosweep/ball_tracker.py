"""ボール観測の追跡（Eiffel セル情報と機体カメラ観測の融合）。

設計案 第5.2節。Eiffel は「どのセルにいるか」まで、機体カメラは
セル内の連続座標を与える。本モジュールは両者を連続座標のトラックへ
融合し、確度・状態・最終観測時刻を保持する。

座標系: col=x（東が+）、row=y（北が+）、1セル180mm、連続座標 mm の
原点はセル (0,0) の南西隅。角度は度、0=東、反時計回り正。
カメラ観測の bearing_deg は機体前方0度、左（反時計回り）が正
（sim/observation.py の CameraBallObservation と同じ約束）。

状態 (state) は文字列で、"pending"（未処理）のものだけが
candidates() に現れる。接近中などへ遷移させるのは上位（mission）の
責務で、set_state() で切り替える。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

Cell = Tuple[int, int]


@dataclass
class BallTrack:
    """追跡中のボール1個分。"""

    track_id: int
    x_mm: float
    y_mm: float
    cell: Cell
    confidence: float
    source: str  # "eiffel" / "camera" / "both"
    first_seen: float
    last_seen: float
    last_eiffel_seen: Optional[float] = None
    last_camera_seen: Optional[float] = None
    state: str = "pending"
    yellow_frac: float = 0.0


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


class BallTracker:
    """Eiffel / カメラ観測を対応付けてボール候補を追跡する。"""

    def __init__(
        self,
        cell_size_mm: float = 180.0,
        gate_mm: float = 270.0,
        eiffel_timeout_s: float = 2.0,
        stale_timeout_s: float = 20.0,
        age_bonus_mm_per_s: float = 5.0,
        age_bonus_cap_mm: float = 300.0,
    ):
        self.cell_size_mm = float(cell_size_mm)
        self.gate_mm = float(gate_mm)
        self.age_bonus_mm_per_s = float(age_bonus_mm_per_s)
        self.age_bonus_cap_mm = float(age_bonus_cap_mm)
        self.eiffel_timeout_s = float(eiffel_timeout_s)
        self.stale_timeout_s = float(stale_timeout_s)
        self._tracks: Dict[int, BallTrack] = {}
        self._next_id = 1
        self._suppressed_until: Dict[Cell, float] = {}

    # ---- 内部ユーティリティ ----

    def _cell_of(self, x_mm: float, y_mm: float) -> Cell:
        return (
            int(math.floor(x_mm / self.cell_size_mm)),
            int(math.floor(y_mm / self.cell_size_mm)),
        )

    def _cell_center(self, cell: Cell) -> Tuple[float, float]:
        return (
            (cell[0] + 0.5) * self.cell_size_mm,
            (cell[1] + 0.5) * self.cell_size_mm,
        )

    def _new_track(
        self,
        x_mm: float,
        y_mm: float,
        *,
        confidence: float,
        source: str,
        now: float,
        yellow_frac: float = 0.0,
    ) -> BallTrack:
        track = BallTrack(
            track_id=self._next_id,
            x_mm=float(x_mm),
            y_mm=float(y_mm),
            cell=self._cell_of(x_mm, y_mm),
            confidence=_clamp(confidence, 0.0, 1.0),
            source=source,
            first_seen=now,
            last_seen=now,
            last_eiffel_seen=now if source in ("eiffel", "both") else None,
            last_camera_seen=now if source in ("camera", "both") else None,
            yellow_frac=yellow_frac,
        )
        self._next_id += 1
        self._tracks[track.track_id] = track
        return track

    @staticmethod
    def _refresh_source(track: BallTrack) -> None:
        if track.last_eiffel_seen is not None and track.last_camera_seen is not None:
            track.source = "both"
        elif track.last_camera_seen is not None:
            track.source = "camera"
        else:
            track.source = "eiffel"

    # ---- Eiffel 観測 ----

    def update_eiffel(
        self,
        ball_cells: Iterable,
        now: float,
        *,
        covered_cells: Optional[Iterable[Cell]] = None,
    ) -> List[BallTrack]:
        """Eiffel のボールセル観測を取り込む。

        ball_cells の要素は BallCell 互換（.cell / .yellow_frac 属性）か
        (col, row) タプル。既存トラックとはセル一致を優先し、次に
        近傍（隣接セル、またはセル中心まで gate_mm 以内）で対応付ける。
        1回の更新で同じトラックへ複数観測を割り当てない。

        covered_cells（鮮度OKな Eiffel 担当セル集合）が与えられた場合、
        その範囲内で今回報告されず、last_eiffel_seen から
        eiffel_timeout_s を超えた Eiffel 由来トラックを除去する
        （ボールが消えた＝回収された／誤検出だった、とみなす）。
        ただしカメラで最近（eiffel_timeout_s 以内）見たトラックは、
        機体やアームによる遮蔽の可能性があるため除去しない。

        抑制中のセルでは新規トラックを作らない（諦めたボールの
        再追跡防止）。既存トラックの更新は行う。
        戻り値は今回作成・更新したトラックのリスト。
        """
        observations: List[Tuple[Cell, float]] = []
        for item in ball_cells:
            if hasattr(item, "cell"):
                cell = (int(item.cell[0]), int(item.cell[1]))
                yellow_frac = float(getattr(item, "yellow_frac", 0.0) or 0.0)
            else:
                cell = (int(item[0]), int(item[1]))
                yellow_frac = 0.0
            observations.append((cell, yellow_frac))

        # 対応付け候補をコスト順に貪欲割り当てする（セル一致が最優先）。
        pairs = []
        for obs_idx, (cell, _yf) in enumerate(observations):
            cx, cy = self._cell_center(cell)
            for track in self._tracks.values():
                dist = math.hypot(track.x_mm - cx, track.y_mm - cy)
                same_cell = track.cell == cell
                adjacent = (
                    abs(track.cell[0] - cell[0]) <= 1
                    and abs(track.cell[1] - cell[1]) <= 1
                )
                if same_cell or adjacent or dist <= self.gate_mm:
                    cost = 0.0 if same_cell else dist
                    pairs.append((cost, obs_idx, track.track_id))
        pairs.sort()
        assigned_obs: Dict[int, int] = {}
        used_tracks = set()
        for _cost, obs_idx, track_id in pairs:
            if obs_idx in assigned_obs or track_id in used_tracks:
                continue
            assigned_obs[obs_idx] = track_id
            used_tracks.add(track_id)

        affected: List[BallTrack] = []
        reported_track_ids = set()
        for obs_idx, (cell, yellow_frac) in enumerate(observations):
            eiffel_conf = 0.4 + 0.4 * _clamp(yellow_frac, 0.0, 1.0)
            track_id = assigned_obs.get(obs_idx)
            if track_id is None:
                if self.is_suppressed(cell, now):
                    continue
                cx, cy = self._cell_center(cell)
                track = self._new_track(
                    cx,
                    cy,
                    confidence=eiffel_conf,
                    source="eiffel",
                    now=now,
                    yellow_frac=yellow_frac,
                )
            else:
                track = self._tracks[track_id]
                if track.last_camera_seen is None:
                    # セル単位情報しか無い間はセル中心へ寄せる
                    # （ボールが隣セルへ転がった場合にも追随する）。
                    cx, cy = self._cell_center(cell)
                    track.x_mm = cx
                    track.y_mm = cy
                    track.cell = cell
                # カメラで精密位置が得られている場合は位置を劣化させない。
                track.confidence = max(track.confidence, eiffel_conf)
                track.yellow_frac = yellow_frac
                track.last_seen = now
                track.last_eiffel_seen = now
                self._refresh_source(track)
            reported_track_ids.add(track.track_id)
            affected.append(track)

        if covered_cells is not None:
            covered = {(int(c[0]), int(c[1])) for c in covered_cells}
            for track in list(self._tracks.values()):
                if track.track_id in reported_track_ids:
                    continue
                if track.cell not in covered:
                    continue
                if track.last_eiffel_seen is None:
                    continue  # カメラのみのトラックは Eiffel 消滅で消さない
                if now - track.last_eiffel_seen <= self.eiffel_timeout_s:
                    continue
                if (
                    track.last_camera_seen is not None
                    and now - track.last_camera_seen <= self.eiffel_timeout_s
                ):
                    continue  # 最近カメラで見たものは遮蔽を疑って残す
                del self._tracks[track.track_id]

        return affected

    # ---- カメラ観測 ----

    def update_camera(
        self,
        observations: Iterable,
        robot_x_mm: float,
        robot_y_mm: float,
        robot_heading_deg: float,
        now: float,
    ) -> List[BallTrack]:
        """機体カメラの方位・距離観測を取り込む。

        observations の要素は bearing_deg / distance_mm 属性を持つ
        オブジェクト。confidence 属性があれば使い、無ければ距離から
        推定する（遠方ほど距離推定が粗い。設計案 第5.1節）。
        gate_mm 以内で最も近いトラックへ重み付き更新し（カメラ観測を
        強く反映）、無ければ新規作成する。抑制中セルでは新規作成しない。
        戻り値は今回作成・更新したトラックのリスト。
        """
        converted: List[Tuple[float, float, float]] = []  # x, y, confidence
        for obs in observations:
            bearing = float(obs.bearing_deg)
            distance = float(obs.distance_mm)
            angle = math.radians(robot_heading_deg + bearing)
            x_mm = robot_x_mm + distance * math.cos(angle)
            y_mm = robot_y_mm + distance * math.sin(angle)
            # 盤外へ変換される観測（距離ノイズ等）は位置確定に使わない。
            field_mm = 16 * self.cell_size_mm
            if not (0.0 <= x_mm < field_mm and 0.0 <= y_mm < field_mm):
                continue
            conf_attr = getattr(obs, "confidence", None)
            if conf_attr is not None:
                obs_conf = _clamp(float(conf_attr), 0.0, 1.0)
            else:
                obs_conf = _clamp(0.95 * math.exp(-distance / 1500.0), 0.2, 0.95)
            converted.append((x_mm, y_mm, obs_conf))

        pairs = []
        for obs_idx, (x_mm, y_mm, _conf) in enumerate(converted):
            for track in self._tracks.values():
                dist = math.hypot(track.x_mm - x_mm, track.y_mm - y_mm)
                if dist <= self.gate_mm:
                    pairs.append((dist, obs_idx, track.track_id))
        pairs.sort()
        assigned_obs: Dict[int, int] = {}
        used_tracks = set()
        for _dist, obs_idx, track_id in pairs:
            if obs_idx in assigned_obs or track_id in used_tracks:
                continue
            assigned_obs[obs_idx] = track_id
            used_tracks.add(track_id)

        affected: List[BallTrack] = []
        for obs_idx, (x_mm, y_mm, obs_conf) in enumerate(converted):
            track_id = assigned_obs.get(obs_idx)
            if track_id is None:
                if self.is_suppressed(self._cell_of(x_mm, y_mm), now):
                    continue
                track = self._new_track(
                    x_mm, y_mm, confidence=obs_conf, source="camera", now=now
                )
            else:
                track = self._tracks[track_id]
                # カメラ観測を強く反映する（確度が高いほど重み大）。
                weight = _clamp(0.35 + 0.55 * obs_conf, 0.35, 0.9)
                track.x_mm += weight * (x_mm - track.x_mm)
                track.y_mm += weight * (y_mm - track.y_mm)
                track.cell = self._cell_of(track.x_mm, track.y_mm)
                # 独立観測の融合として確度を上げる（上限0.99）。
                track.confidence = min(
                    0.99, 1.0 - (1.0 - track.confidence) * (1.0 - 0.8 * obs_conf)
                )
                track.last_seen = now
                track.last_camera_seen = now
                self._refresh_source(track)
            affected.append(track)
        return affected

    # ---- 参照・状態管理 ----

    def tracks(self) -> List[BallTrack]:
        """全トラック（track_id 順）。"""
        return [self._tracks[k] for k in sorted(self._tracks)]

    def candidates(
        self,
        now: float,
        *,
        robot_x_mm: Optional[float] = None,
        robot_y_mm: Optional[float] = None,
    ) -> List[BallTrack]:
        """処理候補（pending かつ抑制中でないもの）を優先順に返す。

        ロボット座標があれば「距離 - 滞留時間ボーナス」順
        （長く残っているボールを優先する。ボーナスは滞留60秒で
        300mm換算が上限）。無ければ確度の高い順。
        """
        result = [
            t
            for t in self.tracks()
            if t.state == "pending" and not self.is_suppressed(t.cell, now)
        ]
        if robot_x_mm is not None and robot_y_mm is not None:
            def score(t: BallTrack) -> Tuple[float, float, int]:
                dist = math.hypot(t.x_mm - robot_x_mm, t.y_mm - robot_y_mm)
                age = max(0.0, now - t.first_seen)
                bonus = min(
                    age * self.age_bonus_mm_per_s, self.age_bonus_cap_mm
                )
                return (dist - bonus, -t.confidence, t.track_id)

            result.sort(key=score)
        else:
            result.sort(key=lambda t: (-t.confidence, t.first_seen, t.track_id))
        return result

    def get(self, track_id: int) -> Optional[BallTrack]:
        return self._tracks.get(track_id)

    def remove(self, track_id: int) -> bool:
        return self._tracks.pop(track_id, None) is not None

    def set_state(self, track_id: int, state: str) -> bool:
        track = self._tracks.get(track_id)
        if track is None:
            return False
        track.state = state
        return True

    def suppress_cell(self, cell: Cell, until: float) -> None:
        """セルを until まで抑制する（諦めたボールの再追跡防止）。"""
        self._suppressed_until[(int(cell[0]), int(cell[1]))] = float(until)

    def is_suppressed(self, cell: Cell, now: float) -> bool:
        key = (int(cell[0]), int(cell[1]))
        until = self._suppressed_until.get(key)
        if until is None:
            return False
        if now >= until:
            del self._suppressed_until[key]
            return False
        return True

    def prune(self, now: float) -> List[BallTrack]:
        """stale_timeout_s を超えて未観測の pending トラックを除去する。

        接近中など pending 以外の状態は、処理中のため除去しない。
        戻り値は除去したトラックのリスト。
        """
        removed = [
            t
            for t in list(self._tracks.values())
            if t.state == "pending" and now - t.last_seen > self.stale_timeout_s
        ]
        for track in removed:
            del self._tracks[track.track_id]
        return removed
