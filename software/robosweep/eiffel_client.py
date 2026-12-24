"""Eiffel 俯瞰カメラ2台へのポーリング、座標統合、鮮度管理。

既存 Eiffel（別リポジトリ elkel53930/eiffel）は Flask Webサーバで、
GET /status.json が次を返す（スキャンは5FPS）:

    {"ready": bool, "last_update": str, "last_error": str|None,
     "maze_cols": 8, "maze_rows": 8, "threshold": float,
     "balls": [{"col": int, "row": int, "yellow_frac": float}, ...],
     "cells": [{"col": int, "row": int,
                "walls": {"N": bool, "E": bool, "S": bool, "W": bool},
                "walls_valid": {"N": bool, ...}}, ...]}

本モジュールはこれをポーリングし、全体座標（col=x 東+、row=y 北+、
0〜15）へ変換して統合する（設計案 第2.4節）:

- Eiffel 1（左下 (0,0)、北東向き、eiffel_sw）: ローカル座標がそのまま
  全体座標（担当 col0-7 / row0-7）。
- Eiffel 2（右下 (15,0)、北西向き、eiffel_se）: mirror_axis="col" の
  鏡像変換 col' = 15 - col、row' = row。壁の東西も入れ替える
  （ローカル E ↔ 全体 W、ローカル W ↔ 全体 E）。
  担当は col8-15 / row0-7 で、2台で自陣地（南半分16x8）を覆う。
  この向きは実機で tools/eiffel_check.py により確かめる。
- mirror_axis="row"（row' = 15 - row、南北入替）は今の配置では使わない。

鮮度は「新規観測（last_update が前回と異なる応答）の受信時刻」で管理し、
正常（1秒以内）／劣化（1〜3秒）／途絶（3秒超）の3段階で判定する。
HTTP 取得部は差し替え可能にして、フェイク応答でテストできるようにする。
標準ライブラリのみ（urllib）で動く。
"""

from __future__ import annotations

import json
import threading
import time
import urllib.request
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, Dict, List, Optional, Tuple

from config import EiffelEndpoint, RobosweepConfig

# HTTP 取得関数の型: (url, timeout_s) -> 応答 dict。失敗時は例外を送出する。
Fetcher = Callable[[str, float], dict]
Clock = Callable[[], float]


def urllib_fetcher(url: str, timeout_s: float) -> dict:
    """標準ライブラリ urllib による既定の HTTP 取得。"""
    with urllib.request.urlopen(url, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode("utf-8"))


class Freshness(Enum):
    """Eiffel 観測の鮮度（設計案 第2.4節）。"""

    OK = "OK"            # 最終新規観測から fresh_ok_s 以内
    DEGRADED = "DEGRADED"  # fresh_ok_s 超〜fresh_degraded_s 以内
    LOST = "LOST"        # fresh_degraded_s 超、または一度も観測できていない


@dataclass(frozen=True)
class BallCell:
    """Eiffel が検出したボールのあるセル（全体座標、セル単位）。"""

    col: int
    row: int
    yellow_frac: float
    source: str  # 検出した Eiffel の名前

    @property
    def cell(self) -> Tuple[int, int]:
        return (self.col, self.row)


@dataclass
class EiffelObservation:
    """Eiffel 1台分の新規観測1回分（全体座標へ変換済み）。"""

    source: str
    received_at: float           # 受信時刻（注入された時計の値）
    last_update: Optional[str]   # Eiffel 側の更新時刻文字列
    balls: List[BallCell] = field(default_factory=list)
    cells: List[dict] = field(default_factory=list)  # field_map 取り込み形式


def _axis(mirrored) -> str:
    """mirrored 引数（bool 旧形式 / 軸文字列）を軸名へ正規化する。"""
    if mirrored is True:
        return "col"
    if mirrored:
        return str(mirrored)
    return ""


def transform_ball(ball: dict, *, mirrored, field_size: int, source: str) -> BallCell:
    """ボールセルを全体座標へ変換する。mirrored は軸名（"" / "col" / "row"）。"""
    col, row = int(ball["col"]), int(ball["row"])
    axis = _axis(mirrored)
    if axis == "col":
        col = (field_size - 1) - col
    elif axis == "row":
        row = (field_size - 1) - row
    return BallCell(
        col=col, row=row, yellow_frac=float(ball.get("yellow_frac", 0.0)), source=source
    )


def transform_cell(cell: dict, *, mirrored, field_size: int) -> dict:
    """壁セルを全体座標へ変換する。鏡像側は壁の向きも入れ替える。"""
    col, row = int(cell["col"]), int(cell["row"])
    walls = dict(cell.get("walls") or {})
    valid = dict(cell.get("walls_valid") or {})
    axis = _axis(mirrored)
    if axis == "col":
        col = (field_size - 1) - col
        swap = {"N": "N", "S": "S", "E": "W", "W": "E"}
    elif axis == "row":
        row = (field_size - 1) - row
        swap = {"N": "S", "S": "N", "E": "E", "W": "W"}
    else:
        swap = None
    if swap:
        walls = {d: walls.get(swap[d], False) for d in "NESW"}
        valid = {d: valid.get(swap[d], False) for d in "NESW"}
    return {"col": col, "row": row, "walls": walls, "walls_valid": valid}


class EiffelUnit:
    """Eiffel 1台分のポーリング状態と鮮度管理。"""

    def __init__(
        self,
        endpoint: EiffelEndpoint,
        *,
        field_size: int = 16,
        fresh_ok_s: float = 1.0,
        fresh_degraded_s: float = 3.0,
        http_timeout_s: float = 0.3,
        fetcher: Fetcher = urllib_fetcher,
        clock: Clock = time.monotonic,
    ):
        self.endpoint = endpoint
        self.field_size = field_size
        self.fresh_ok_s = fresh_ok_s
        self.fresh_degraded_s = fresh_degraded_s
        self.http_timeout_s = http_timeout_s
        self._fetcher = fetcher
        self._clock = clock
        self._lock = threading.Lock()
        self._latest: Optional[EiffelObservation] = None
        self._last_new_at: Optional[float] = None
        self._last_update_seen: Optional[str] = None
        self.last_error: Optional[str] = None

    @property
    def name(self) -> str:
        return self.endpoint.name

    def poll_once(self, now: Optional[float] = None) -> bool:
        """1回ポーリングする。新規観測が得られたら True。

        通信失敗・ready=False・last_update が前回と同じ応答は新規観測として
        数えない（Eiffel 側スキャン停止の検出のため）。例外は外へ出さず
        last_error に記録する。
        """
        if now is None:
            now = self._clock()
        try:
            data = self._fetcher(self.endpoint.status_url, self.http_timeout_s)
        except Exception as e:  # 通信異常は鮮度低下として扱い、止めない
            with self._lock:
                self.last_error = str(e)
            return False

        if not data.get("ready"):
            with self._lock:
                self.last_error = data.get("last_error") or "not ready"
            return False

        last_update = data.get("last_update")
        with self._lock:
            if last_update is not None and last_update == self._last_update_seen:
                return False
            self._last_update_seen = last_update
            self._last_new_at = now
            self.last_error = data.get("last_error")
            self._latest = EiffelObservation(
                source=self.name,
                received_at=now,
                last_update=last_update,
                balls=[
                    transform_ball(
                        b,
                        mirrored=self.endpoint.mirror_axis,
                        field_size=self.field_size,
                        source=self.name,
                    )
                    for b in data.get("balls") or []
                ],
                cells=[
                    transform_cell(
                        c, mirrored=self.endpoint.mirror_axis, field_size=self.field_size
                    )
                    for c in data.get("cells") or []
                ],
            )
            return True

    def latest(self) -> Optional[EiffelObservation]:
        with self._lock:
            return self._latest

    def age_s(self, now: Optional[float] = None) -> Optional[float]:
        """最終新規観測からの経過秒。一度も観測できていなければ None。"""
        if now is None:
            now = self._clock()
        with self._lock:
            last = self._last_new_at
        if last is None:
            return None
        return max(0.0, now - last)

    def freshness(self, now: Optional[float] = None) -> Freshness:
        age = self.age_s(now)
        if age is None or age > self.fresh_degraded_s:
            return Freshness.LOST
        if age > self.fresh_ok_s:
            return Freshness.DEGRADED
        return Freshness.OK


class EiffelClient:
    """Eiffel 2台を統合するクライアント。

    poll_once_all() を周期的に呼ぶか、start() で台ごとの専用スレッドに
    ポーリングさせる（応答が遅れた台が他方を待たせないため）。
    """

    def __init__(
        self,
        config: Optional[RobosweepConfig] = None,
        *,
        fetcher: Fetcher = urllib_fetcher,
        clock: Clock = time.monotonic,
    ):
        self.config = config or RobosweepConfig()
        self._clock = clock
        self.units: List[EiffelUnit] = [
            EiffelUnit(
                ep,
                field_size=self.config.field_size,
                fresh_ok_s=self.config.eiffel_fresh_ok_s,
                fresh_degraded_s=self.config.eiffel_fresh_degraded_s,
                http_timeout_s=self.config.eiffel_http_timeout_s,
                fetcher=fetcher,
                clock=clock,
            )
            for ep in self.config.eiffel_endpoints
        ]
        self._stop_event = threading.Event()
        self._threads: List[threading.Thread] = []

    def poll_once_all(self, now: Optional[float] = None) -> Dict[str, bool]:
        """全台を1回ずつポーリングし、台ごとの新規観測有無を返す。"""
        if now is None:
            now = self._clock()
        return {unit.name: unit.poll_once(now) for unit in self.units}

    def freshness_by_unit(self, now: Optional[float] = None) -> Dict[str, Freshness]:
        if now is None:
            now = self._clock()
        return {unit.name: unit.freshness(now) for unit in self.units}

    def all_lost(self, now: Optional[float] = None) -> bool:
        """全台途絶（フォールバック巡回へ縮退すべき状態）かどうか。"""
        return all(f == Freshness.LOST for f in self.freshness_by_unit(now).values())

    def latest_balls(self, now: Optional[float] = None) -> List[BallCell]:
        """全台の最新ボールセルを統合する。

        途絶（LOST）した台の観測は含めない。同じセルを複数台が見た場合は
        yellow_frac の大きい方を残す。
        """
        if now is None:
            now = self._clock()
        merged: Dict[Tuple[int, int], BallCell] = {}
        for unit in self.units:
            if unit.freshness(now) == Freshness.LOST:
                continue
            obs = unit.latest()
            if obs is None:
                continue
            for ball in obs.balls:
                prev = merged.get(ball.cell)
                if prev is None or ball.yellow_frac > prev.yellow_frac:
                    merged[ball.cell] = ball
        return sorted(merged.values(), key=lambda b: (b.row, b.col))

    def latest_cells_by_unit(
        self, now: Optional[float] = None
    ) -> Dict[str, List[dict]]:
        """台ごとの最新 cells（全体座標）。途絶した台は空リスト。

        field_map.ingest_eiffel_cells() へ台ごとに渡すための形。
        """
        if now is None:
            now = self._clock()
        result: Dict[str, List[dict]] = {}
        for unit in self.units:
            obs = unit.latest()
            if obs is None or unit.freshness(now) == Freshness.LOST:
                result[unit.name] = []
            else:
                result[unit.name] = list(obs.cells)
        return result

    # ---- スレッドポーリング ----

    def start(self) -> None:
        """台ごとの専用スレッドでポーリングを開始する。"""
        if self._threads:
            return
        self._stop_event.clear()
        for unit in self.units:
            t = threading.Thread(
                target=self._poll_loop, args=(unit,), daemon=True,
                name=f"eiffel-poll-{unit.name}",
            )
            t.start()
            self._threads.append(t)

    def stop(self) -> None:
        self._stop_event.set()
        for t in self._threads:
            t.join(timeout=2.0)
        self._threads = []

    def _poll_loop(self, unit: EiffelUnit) -> None:
        interval = self.config.eiffel_poll_interval_s
        while not self._stop_event.is_set():
            t0 = self._clock()
            unit.poll_once()
            elapsed = self._clock() - t0
            self._stop_event.wait(max(0.0, interval - elapsed))
