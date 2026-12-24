"""機体センサ観測モデル（壁センサ・カメラ・ジャイロ）。

設計案 第6.4節。Eiffel が主情報源で、機体センサは自己位置・安全確認・
接近時の精密位置決め・Eiffel 途絶時のフォールバック巡回に使う。
ここではその観測特性を確率モデルで再現する。係数は dataclass で
差し替え可能で、全てゼロなら完全観測になる（テスト用）。

方位の約束（このモジュール内）:
- 角度は度、0度=東、反時計回りが正（北=90度、西=180度、南=270度）。
- カメラ方位（bearing）は機体前方を0度とし、左（反時計回り）が正。
- 壁センサの heading は "N"/"E"/"S"/"W"（maze.Direction も可）。
"""

from __future__ import annotations

import math
import random
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parent.parent))

from field_gen import Cell, Field, dir_name  # noqa: E402

_LEFT = {"N": "W", "W": "S", "S": "E", "E": "N"}
_RIGHT = {"N": "E", "E": "S", "S": "W", "W": "N"}
_HEADING_DEG = {"E": 0.0, "N": 90.0, "W": 180.0, "S": 270.0}


def heading_deg(direction) -> float:
    """方位 "N"/"E"/"S"/"W" を角度 [度]（0=東、反時計回り正）へ。"""
    return _HEADING_DEG[dir_name(direction)]


def _wrap_deg(angle: float) -> float:
    """角度を (-180, 180] へ正規化する。"""
    return (angle + 180.0) % 360.0 - 180.0


# ---- 壁センサ ----


@dataclass
class WallSensorParams:
    flip_prob: float = 0.01            # 壁有無の誤判定率（基本）
    partial_wall_flip_prob: float = 0.2  # 部分壁での誤判定率（格子点に接しない壁）

    @classmethod
    def zero(cls) -> "WallSensorParams":
        return cls(flip_prob=0.0, partial_wall_flip_prob=0.0)


@dataclass(frozen=True)
class WallObservation:
    """判断点での左・前・右の壁有無観測。"""

    left: bool
    front: bool
    right: bool


class WallSensorModel:
    """前・左横・右横の3個の壁センサ（実機構成）の観測モデル。"""

    def __init__(
        self,
        field_obj: Field,
        params: Optional[WallSensorParams] = None,
        *,
        seed: Optional[int] = None,
        rng: Optional[random.Random] = None,
    ):
        self.field = field_obj
        self.params = params or WallSensorParams()
        self.rng = rng or random.Random(seed)

    def _observe_one(self, cell: Cell, direction: str) -> bool:
        seg = self.field.wall_segment(cell[0], cell[1], direction)
        truth = seg is not None
        if seg is not None and seg.is_partial:
            flip_prob = self.params.partial_wall_flip_prob
        else:
            flip_prob = self.params.flip_prob
        if self.rng.random() < flip_prob:
            return not truth
        return truth

    def observe(self, cell: Cell, heading) -> WallObservation:
        """セル中心・方位 heading から左/前/右の壁有無を観測する。"""
        h = dir_name(heading)
        return WallObservation(
            left=self._observe_one(cell, _LEFT[h]),
            front=self._observe_one(cell, h),
            right=self._observe_one(cell, _RIGHT[h]),
        )


# ---- カメラ ----


@dataclass
class CameraParams:
    """カメラ観測係数（設計案 第5.1節の精度見立てに基づく初期値）。

    距離ノイズは見かけ直径方式の性質で距離の2乗に比例する。
    sigma_d = distance_sigma_coeff * d^2 とし、既定係数は
    d=0.36mで約4mm、0.9mで約25mm、1.8mで約100mmになる値。
    """

    fov_deg: float = 102.0                 # 水平画角（Camera Module 3 Wide）
    max_range_mm: float = 2000.0           # 検出最大距離
    min_range_mm: float = 100.0            # 近距離死角（俯角による）
    bearing_sigma_deg: float = 0.2         # 方位ノイズ標準偏差
    distance_sigma_coeff: float = 3.1e-5   # sigma_d = coeff * d^2 [mm]
    miss_prob: float = 0.02                # 視野内ボールの見落とし確率

    @classmethod
    def zero(cls) -> "CameraParams":
        """ノイズなし（視野・距離範囲の制限は維持）。"""
        return cls(
            bearing_sigma_deg=0.0, distance_sigma_coeff=0.0, miss_prob=0.0
        )

    def distance_sigma_mm(self, distance_mm: float) -> float:
        return self.distance_sigma_coeff * distance_mm * distance_mm


@dataclass(frozen=True)
class CameraBallObservation:
    """カメラで観測したボール1個分の方位・距離。

    true_* は評価・テスト用の真値であり、制御側は使わないこと。
    """

    ball_id: int
    bearing_deg: float        # 機体前方0度、左が正
    distance_mm: float
    true_bearing_deg: float
    true_distance_mm: float


class CameraModel:
    """ボール検出の方位・距離観測モデル。壁遮蔽は M2 では扱わない。"""

    def __init__(
        self,
        params: Optional[CameraParams] = None,
        *,
        seed: Optional[int] = None,
        rng: Optional[random.Random] = None,
    ):
        self.params = params or CameraParams()
        self.rng = rng or random.Random(seed)

    def observe(
        self,
        robot_x_mm: float,
        robot_y_mm: float,
        robot_heading_deg: float,
        balls: Sequence[Tuple[int, float, float]],
    ) -> List[CameraBallObservation]:
        """視野内のボールについて方位・距離観測を返す（近い順）。

        balls は (ball_id, x_mm, y_mm) の列（BallWorld.ball_positions_mm）。
        """
        p = self.params
        result: List[CameraBallObservation] = []
        for ball_id, x_mm, y_mm in balls:
            dx, dy = x_mm - robot_x_mm, y_mm - robot_y_mm
            distance = math.hypot(dx, dy)
            if distance < p.min_range_mm or distance > p.max_range_mm:
                continue
            absolute_deg = math.degrees(math.atan2(dy, dx))
            bearing = _wrap_deg(absolute_deg - robot_heading_deg)
            if abs(bearing) > p.fov_deg / 2.0:
                continue
            if self.rng.random() < p.miss_prob:
                continue
            obs_bearing = bearing + self.rng.gauss(0.0, p.bearing_sigma_deg)
            obs_distance = distance + self.rng.gauss(
                0.0, p.distance_sigma_mm(distance)
            )
            result.append(
                CameraBallObservation(
                    ball_id=ball_id,
                    bearing_deg=obs_bearing,
                    distance_mm=max(0.0, obs_distance),
                    true_bearing_deg=bearing,
                    true_distance_mm=distance,
                )
            )
        result.sort(key=lambda o: o.distance_mm)
        return result


# ---- ジャイロ ----


@dataclass
class GyroParams:
    """ジャイロドリフト係数。

    bias（オフセット誤差）が角度ドリフトの原因で、時間とともに
    bias_growth で増える。GCAL（静止時のみ有効）は bias を
    gcal_residual へ戻すが、積分角度自体は保持される（本人情報:
    モーターを止めれば競技中でも GCAL し直せる）。
    """

    initial_bias_deg_s: float = 0.05    # 初期オフセット誤差 [度/秒]
    bias_growth_deg_s2: float = 0.001   # bias の時間増加率 [度/秒^2]
    gcal_residual_deg_s: float = 0.0    # GCAL 後に残る bias
    noise_sigma_deg: float = 0.0        # 積分ノイズ（ランダムウォーク）

    @classmethod
    def zero(cls) -> "GyroParams":
        return cls(
            initial_bias_deg_s=0.0,
            bias_growth_deg_s2=0.0,
            gcal_residual_deg_s=0.0,
            noise_sigma_deg=0.0,
        )


class GyroModel:
    """ジャイロ積分角度とドリフト・GCAL のモデル。

    真の角度と推定角度を並行に積分し、error_deg で誤差を引ける。
    update には真の角速度を与える（機体運動モデル側の責務）。
    """

    def __init__(
        self,
        params: Optional[GyroParams] = None,
        *,
        initial_angle_deg: float = 90.0,
        seed: Optional[int] = None,
        rng: Optional[random.Random] = None,
    ):
        self.params = params or GyroParams()
        self.rng = rng or random.Random(seed)
        self._true_angle_deg = initial_angle_deg
        self._estimated_angle_deg = initial_angle_deg
        self._bias_deg_s = self.params.initial_bias_deg_s
        self.time_s = 0.0

    @property
    def angle_deg(self) -> float:
        """推定角度 [度]（0=東、反時計回り正、正規化しない積分値）。"""
        return self._estimated_angle_deg

    @property
    def true_angle_deg(self) -> float:
        return self._true_angle_deg

    @property
    def error_deg(self) -> float:
        """推定 - 真値の角度誤差 [度]。"""
        return self._estimated_angle_deg - self._true_angle_deg

    @property
    def bias_deg_s(self) -> float:
        return self._bias_deg_s

    def update(
        self,
        dt: float,
        *,
        angular_rate_deg_s: float = 0.0,
        stationary: bool = False,
    ) -> None:
        """dt 秒積分する。stationary は GCAL 可否の判定に使う情報。

        推定角度には真の角速度に加えて bias が積分される。
        bias 自体も時間で増えるため、GCAL なしでは誤差が加速する。
        """
        if dt < 0:
            raise ValueError("dt must be non-negative")
        self._true_angle_deg += angular_rate_deg_s * dt
        noise = 0.0
        if self.params.noise_sigma_deg > 0 and dt > 0:
            noise = self.rng.gauss(
                0.0, self.params.noise_sigma_deg * math.sqrt(dt)
            )
        self._estimated_angle_deg += (
            angular_rate_deg_s + self._bias_deg_s
        ) * dt + noise
        self._bias_deg_s += self.params.bias_growth_deg_s2 * dt
        self.time_s += dt

    def rotate(self, delta_deg: float) -> None:
        """真方位の即時変化（セル移動の旋回等）を真値・推定値へ反映する。

        セル中心間移動では方位が方位角へスナップするが、実機では
        旋回としてジャイロにも現れる。これを反映しないと推定方位
        誤差に旋回分が混入し、旋回指令が収束しなくなる。
        """
        self._true_angle_deg += delta_deg
        self._estimated_angle_deg += delta_deg

    def gcal(self, *, stationary: bool) -> bool:
        """ジャイロキャリブレーション。静止時のみ有効。

        成功したら bias を残差へ戻して True。積分角度は保持する
        （蓄積した角度誤差は消えない）。走行中は False で何もしない。
        """
        if not stationary:
            return False
        self._bias_deg_s = self.params.gcal_residual_deg_s
        return True
