"""ロボスイープ競技アプリ設定。

競技規則に関わる値（フィールドサイズ・スタートセル）や Eiffel 接続先、
鮮度閾値などをハードコードせず、ここに集約する。YAML が無ければ既定値で
動く（micromouse/config.py と同じ流儀。YAML 読込時のみ yaml を import する
ため、コアのロジックとテストは標準ライブラリだけで動く）。
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import List, Optional, Tuple

DEFAULT_CONFIG_PATH = Path(__file__).parent / "config" / "robosweep.yaml"


@dataclass
class EiffelEndpoint:
    """Eiffel 1台分の接続先と座標系。

    mirrored=True は (16,0) 側（北西向き）で、ローカル座標を全体座標へ
    鏡像変換する（col' = 15 - col、壁の東西入替）。変換の正しさは実機で
    検証するまで確定扱いしない（設計案 第2.4節）。
    """

    name: str
    host: str
    port: int = 5000
    mirrored: bool = False

    @property
    def status_url(self) -> str:
        return f"http://{self.host}:{self.port}/status.json"


def _default_endpoints() -> List[EiffelEndpoint]:
    # IP アドレス割当方式（固定IP / mDNS / DHCP）は未決のため、
    # ホスト名はプレースホルダ。実機では config/robosweep.yaml で上書きする。
    return [
        EiffelEndpoint(name="eiffel_sw", host="eiffel-sw.local", mirrored=False),
        EiffelEndpoint(name="eiffel_se", host="eiffel-se.local", mirrored=True),
    ]


@dataclass
class RobosweepConfig:
    # --- フィールド（競技規則） ---
    field_size: int = 16
    cell_size_mm: float = 180.0
    start_cell: Tuple[int, int] = (0, 8)  # 西辺中央（自陣地四隅の始点の一つ）

    # --- Eiffel 通信（設計案 第2.4節） ---
    eiffel_endpoints: List[EiffelEndpoint] = field(default_factory=_default_endpoints)
    eiffel_poll_interval_s: float = 0.2    # スキャン5FPSに合わせる
    eiffel_http_timeout_s: float = 0.3
    eiffel_fresh_ok_s: float = 1.0         # これ以内なら正常
    eiffel_fresh_degraded_s: float = 3.0   # これを超えたら途絶

    # --- 地図確定（設計案 第4.1節） ---
    # Eiffel 観測がこの回数一致して初めて辺を確定させる（5FPSで1秒弱）。
    map_confirm_count: int = 3

    # --- 巡回ポリシー（設計案 第3.2節） ---
    # スコア = 未確認時間[s] * 着弾優先度重み - 移動コスト重み * 距離[セル]
    patrol_travel_cost_weight: float = 10.0
    patrol_boundary_weight: float = 2.0    # 境界セル（着弾しやすい）の重み
    patrol_unknown_adjacent_weight: float = 1.5

    # --- 競技時間 ---
    match_duration_s: float = 300.0
    ball_budget_s: float = 45.0            # ボール1個の処理時間予算

    @classmethod
    def load(cls, path: Optional[Path] = None) -> "RobosweepConfig":
        """YAML から読み込む。ファイルが無ければ既定値。

        未知のキーは無視せずエラーにする（タイポの検出のため）。
        eiffel_endpoints は dict のリストで与え、EiffelEndpoint へ変換する。
        start_cell は [x, y] リストで与え、tuple へ変換する。
        """
        config = cls()
        target = path or DEFAULT_CONFIG_PATH
        if not Path(target).exists():
            if path is not None:
                raise FileNotFoundError(f"config not found: {path}")
            return config

        import yaml

        with open(target, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        if not isinstance(data, dict):
            raise ValueError(f"config root must be a mapping: {target}")

        valid = {f.name for f in fields(cls)}
        for key, value in data.items():
            if key not in valid:
                raise ValueError(f"unknown config key: {key} (in {target})")
            if key == "eiffel_endpoints":
                value = [EiffelEndpoint(**ep) for ep in value]
            elif key == "start_cell":
                value = tuple(value)
            setattr(config, key, value)
        return config
