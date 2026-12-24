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

    座標系（2026-12-24 本人訂正で確定した前提）:
    自陣地は西半分 col0-7 / row0-15（8x16長方形）、境界は col7/8 間の
    直線で全面壁、投擲は東向きに壁越しで隣セル（col8）へ入れる。
    Eiffel 2台は自陣地の南西隅 (0,0) と北西隅 (0,16) に置き、各8x8で
    自陣地を覆う。mirror_axis="row" は北西側で、ローカル座標を
    row' = 15 - row と鏡像変換し壁の南北を入れ替える。
    本人の「(16,0) 側」という表記との対応（軸の取り方）は実機確認が
    必要で、変換の正しさは確定扱いしない（設計案 第2.4節）。
    """

    name: str
    host: str
    port: int = 5000
    mirror_axis: str = ""  # "" / "col" / "row"

    @property
    def mirrored(self) -> bool:
        return bool(self.mirror_axis)

    @property
    def status_url(self) -> str:
        return f"http://{self.host}:{self.port}/status.json"


def _default_endpoints() -> List[EiffelEndpoint]:
    # IP アドレス割当方式（固定IP / mDNS / DHCP）は未決のため、
    # ホスト名はプレースホルダ。実機では config/robosweep.yaml で上書きする。
    return [
        EiffelEndpoint(name="eiffel_sw", host="eiffel-sw.local", mirror_axis=""),
        EiffelEndpoint(name="eiffel_nw", host="eiffel-nw.local", mirror_axis="row"),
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

    # --- 状態機械（mission.py、設計案 第3節） ---
    mission_auto_start: bool = False       # シミュレーションでは True にする
    start_heading_deg: float = 90.0        # ゲート方向（未確認。0=東、反時計回り正）
    gcal_interval_s: float = 30.0          # 停止機会での GCAL 間隔
    patrol_wait_age_s: float = 0.0         # 未確認時間がこれ未満なら巡回せず待機
    ball_suppress_s: float = 20.0          # 諦めたボールセルの再追跡抑制時間
    approach_max_steps: int = 8           # 閉ループ接近の最大ステップ数
    approach_search_turns: int = 2         # 見失い時の再撮影旋回上限
    approach_lateral_tol_mm: float = 35.0  # 整列の横ずれ許容（M4調整）
    approach_longitudinal_tol_mm: float = 45.0  # 整列の前後ずれ許容
    ball_age_bonus_mm_per_s: float = 5.0   # 候補優先度の滞留ボーナス
    ball_age_bonus_cap_mm: float = 300.0
    pickup_max_retries: int = 2            # 回収失敗のリトライ上限
    recover_max_failures: int = 3          # 連続復帰失敗で SAFE_STOP
    no_new_approach_remaining_s: float = 30.0  # 残りこれ未満は新規接近しない
    throw_now_remaining_s: float = 10.0    # 残りこれ未満は条件成立で即投擲
    battery_min_v: float = 6.5             # 電圧下限（既存 state_machine の値）
    map_ingest_interval_s: float = 1.0     # Eiffel 地図取り込み間隔（負荷対策）

    # --- 実機アプリ（robosweep_app.py / tools/） ---
    port: str = "/dev/ttyUSB0"
    baud: int = 3000000
    command_timeout_s: float = 10.0        # 走行コマンドの DONE 待ち
    drive_speed_mmps: float = 300.0        # micromouse の探索速度と同じ
    drive_accel_mmps2: float = 1000.0
    # 指令距離の倍率。1セル走らせた実測が 180mm に足りなければ 180/実測 にする
    # （ファームの WHEEL_DIAMETER と実機のずれを当日その場で吸収するため）。
    drive_distance_scale: float = 1.0
    # セル中心・正対で読む値のしきい値。micromouse.yaml（セル境界で読む値）
    # とは別物なので流用しないこと。前壁は、すぐ前の壁で 800〜890、
    # 1セル先の壁でも約 188 出る実測があり、その間に置く。
    wall_left_threshold: int = 100
    wall_right_threshold: int = 100
    wall_front_threshold: int = 500
    sensor_max_consecutive_failures: int = 5
    map_wait_s: float = 8.0                # 開始後、最初の地図確定を待つ上限
    log_dir: str = str(Path(__file__).parent / "logs")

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
