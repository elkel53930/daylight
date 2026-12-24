#!/usr/bin/env python3
"""Eiffel 2台の /status.json を取得し、座標変換と遅延を確認・記録する。

    python3 eiffel_check.py                      # 10秒間取得して要約
    python3 eiffel_check.py --duration 60
    # 座標変換の確認: 全体座標 (2,3) と (12,5) にだけボールを置いて
    python3 eiffel_check.py --expect-ball 2,3 --expect-ball 12,5

保存物: logs/eiffel_<日時>.jsonl（全応答の生データ）と .json（要約）。

競技開始前にフィールドの地図を取得してはならない（規定4-3）。このツールは
練習・テスト走行の場でだけ使うこと。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _common import (  # noqa: E402
    RobosweepConfig, add_common_args, output_path, percentile, write_json,
)
from eiffel_client import (  # noqa: E402
    EiffelClient, Fetcher, transform_ball, urllib_fetcher,
)

Cell = Tuple[int, int]
UNIT_SIZE = 8  # Eiffel 1台の担当は 8x8

# ローカル (col,row) を 8x8 の中で写す8通り。変換が合わないとき、
# どの向きなら合うかを示すために使う。
ORIENTATIONS: Dict[str, Callable[[int, int], Cell]] = {
    "そのまま": lambda c, r: (c, r),
    "東西反転": lambda c, r: (7 - c, r),
    "南北反転": lambda c, r: (c, 7 - r),
    "180度回転": lambda c, r: (7 - c, 7 - r),
    "col/row入替": lambda c, r: (r, c),
    "入替+東西反転": lambda c, r: (7 - r, c),
    "入替+南北反転": lambda c, r: (r, 7 - c),
    "入替+180度回転": lambda c, r: (7 - r, 7 - c),
}


class RecordingFetcher:
    """応答時間と生データを記録しながら取得する fetcher。"""

    def __init__(self, names_by_url: Dict[str, str], record: Callable[[dict], None],
                 inner: Fetcher = urllib_fetcher,
                 clock: Callable[[], float] = time.perf_counter,
                 now: Callable[[], datetime] = datetime.now):
        self._names = names_by_url
        self._record = record
        self._inner = inner
        self._clock = clock
        self._now = now
        self.stats: Dict[str, dict] = {
            name: {"ok": 0, "errors": [], "rtt_s": [], "age_s": [],
                   "updates": [], "last": None}
            for name in names_by_url.values()
        }

    def __call__(self, url: str, timeout_s: float) -> dict:
        name = self._names[url]
        st = self.stats[name]
        t0 = self._clock()
        try:
            data = self._inner(url, timeout_s)
        except Exception as e:
            st["errors"].append(str(e))
            self._record({"unit": name, "at": self._now().isoformat(),
                          "error": str(e)})
            raise
        t1 = self._clock()
        now = self._now()
        st["ok"] += 1
        st["rtt_s"].append(t1 - t0)
        st["last"] = data
        update = data.get("last_update")
        if update is not None and (not st["updates"] or st["updates"][-1][1] != update):
            st["updates"].append((t1, update))
            age = observation_age_s(update, now)
            if age is not None:
                st["age_s"].append(age)
        self._record({"unit": name, "at": now.isoformat(),
                      "rtt_s": round(t1 - t0, 4), "status": data})
        return data


def observation_age_s(last_update: str, now: datetime) -> Optional[float]:
    """last_update から受信までの秒数。両機の時計が合っている前提の参考値。"""
    try:
        stamp = datetime.fromisoformat(last_update)
    except (TypeError, ValueError):
        return None
    if stamp.tzinfo is not None:
        now = now.astimezone(stamp.tzinfo)
    return (now - stamp).total_seconds()


def quadrant_origin(mirror_axis: str, field_size: int) -> Cell:
    """その台が担当する 8x8 の、全体座標での南西端セル。"""
    cells = [
        transform_ball({"col": c, "row": r}, mirrored=mirror_axis,
                       field_size=field_size, source="").cell
        for c in (0, UNIT_SIZE - 1) for r in (0, UNIT_SIZE - 1)
    ]
    return min(c for c, _ in cells), min(r for _, r in cells)


def matching_orientations(local_balls: Sequence[dict], expected: Set[Cell],
                          origin: Cell) -> List[str]:
    """観測ボールが期待位置とちょうど一致する向きの名前を列挙する。"""
    ox, oy = origin
    result = []
    for name, f in ORIENTATIONS.items():
        got = set()
        for b in local_balls:
            c, r = f(int(b["col"]), int(b["row"]))
            got.add((ox + c, oy + r))
        if got == expected:
            result.append(name)
    return result


def check_transform(client: EiffelClient, last_raw: Dict[str, Optional[dict]],
                    expected: Set[Cell]) -> Dict[str, dict]:
    """台ごとに、期待位置のボールが正しい全体座標へ変換されたか調べる。"""
    result = {}
    for unit in client.units:
        origin = quadrant_origin(unit.endpoint.mirror_axis, unit.field_size)
        want = {
            (x, y) for x, y in expected
            if origin[0] <= x < origin[0] + UNIT_SIZE
            and origin[1] <= y < origin[1] + UNIT_SIZE
        }
        obs = unit.latest()
        got = {b.cell for b in obs.balls} if obs else set()
        raw = last_raw.get(unit.name) or {}
        result[unit.name] = {
            "expected": sorted(want),
            "observed": sorted(got),
            # 期待ボールが無い台は、変換が正しいとも誤りとも言えない。
            "result": ("未確認" if not want else "一致" if want == got else "不一致"),
            "matching_orientations": (
                matching_orientations(raw.get("balls") or [], want, origin)
                if want else []
            ),
        }
    return result


def warnings_for(name: str, st: dict, fresh_ok_s: float) -> List[str]:
    """応答内容から、走らせる前に気付くべきことを挙げる。"""
    if st["last"] is None:
        return [f"{name}: 一度も応答が無い（{(st['errors'] or ['?'])[-1]}）"]
    result = []
    last = st["last"]
    if not last.get("ready"):
        result.append(f"{name}: ready=false（{last.get('last_error')}）")
    size = (last.get("maze_cols"), last.get("maze_rows"))
    if size != (UNIT_SIZE, UNIT_SIZE):
        result.append(f"{name}: 迷路サイズが {size}。1台 8x8 の前提と違う")
    combined = last.get("combined")
    if isinstance(combined, dict):
        result.append(
            f"{name}: 2台集約版（role={last.get('role')}、combined="
            f"{combined.get('maze_cols')}x{combined.get('maze_rows')}）。"
            "本アプリは combined を使わず各台の値を統合する")
    period = percentile(update_intervals(st), 0.5)
    if period is not None and period > fresh_ok_s:
        result.append(f"{name}: 更新間隔 {period:.2f}秒が鮮度の正常判定 "
                      f"{fresh_ok_s}秒より長い（DEGRADED と出続ける）")
    return result


def update_intervals(st: dict) -> List[float]:
    times = [t for t, _ in st["updates"]]
    return [b - a for a, b in zip(times, times[1:])]


def summarize(client: EiffelClient, fetcher: RecordingFetcher,
              expected: Set[Cell]) -> dict:
    units = {}
    warnings: List[str] = []
    for unit in client.units:
        st = fetcher.stats[unit.name]
        obs = unit.latest()
        valid = [v for c in (obs.cells if obs else [])
                 for v in c["walls_valid"].values()]
        units[unit.name] = {
            "url": unit.endpoint.status_url,
            "mirror_axis": unit.endpoint.mirror_axis,
            "ok": st["ok"],
            "errors": len(st["errors"]),
            "rtt_ms_median": _ms(percentile(st["rtt_s"], 0.5)),
            "rtt_ms_p95": _ms(percentile(st["rtt_s"], 0.95)),
            "rtt_ms_max": _ms(max(st["rtt_s"], default=None)),
            "update_interval_s_median": percentile(update_intervals(st), 0.5),
            # 時計ずれを含む。負なら Eiffel 側の時計が進んでいる。
            "observation_age_s_median": percentile(st["age_s"], 0.5),
            "balls_global": sorted(b.cell for b in obs.balls) if obs else [],
            "cells": len(obs.cells) if obs else 0,
            "valid_edges": f"{sum(valid)}/{len(valid)}",
        }
        warnings += warnings_for(unit.name, st, unit.fresh_ok_s)
    summary = {"units": units, "warnings": warnings}
    if expected:
        summary["transform"] = check_transform(
            client, {n: s["last"] for n, s in fetcher.stats.items()}, expected)
    return summary


def _ms(value: Optional[float]) -> Optional[float]:
    return None if value is None else round(value * 1000, 1)


def parse_cell(text: str) -> Cell:
    try:
        x, y = (int(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError(f"COL,ROW で指定してください: {text!r}")
    if not (0 <= x < 16 and 0 <= y < 16):
        raise argparse.ArgumentTypeError(f"0〜15 の範囲外です: {text!r}")
    return x, y


def main(argv: Optional[Sequence[str]] = None, *, inner: Fetcher = urllib_fetcher) -> int:
    ap = argparse.ArgumentParser(description="Eiffel 2台の接続・座標・遅延の確認")
    add_common_args(ap)
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--expect-ball", type=parse_cell, action="append", default=[],
                    metavar="COL,ROW", help="ボールを置いた全体座標（複数可）")
    args = ap.parse_args(argv)
    config = RobosweepConfig.load(args.config)
    raw = output_path(args.out_dir, config, "eiffel", ".jsonl")

    with open(raw, "w", encoding="utf-8") as f:
        fetcher = RecordingFetcher(
            {ep.status_url: ep.name for ep in config.eiffel_endpoints},
            lambda rec: f.write(json.dumps(rec, ensure_ascii=False) + "\n"),
            inner=inner,
        )
        client = EiffelClient(config, fetcher=fetcher)
        deadline = time.monotonic() + args.duration
        try:
            while True:
                t0 = time.monotonic()
                client.poll_once_all()
                if time.monotonic() >= deadline:
                    break
                time.sleep(max(0.0, config.eiffel_poll_interval_s
                               - (time.monotonic() - t0)))
        except KeyboardInterrupt:
            print()
        summary = summarize(client, fetcher, set(args.expect_ball))

    path = raw.with_suffix(".json")
    write_json(path, summary)
    for name, u in summary["units"].items():
        print(f"[{name}] {u['url']}")
        for key in ("ok", "errors", "rtt_ms_median", "rtt_ms_p95", "rtt_ms_max",
                    "update_interval_s_median", "observation_age_s_median",
                    "valid_edges", "balls_global"):
            print(f"  {key}: {u[key]}")
    for name, r in summary.get("transform", {}).items():
        print(f"座標変換 {name}: {r['result']} 期待={r['expected']} 観測={r['observed']}")
        if r["result"] == "不一致":
            print(f"  期待に合う向き: {r['matching_orientations'] or 'なし'}")
    for w in summary["warnings"]:
        print(f"警告: {w}")
    print(f"保存: {raw}\n      {path}")

    all_ok = all(u["ok"] and u["cells"] for u in summary["units"].values())
    mismatch = any(r["result"] == "不一致"
                   for r in summary.get("transform", {}).values())
    return 0 if all_ok and not mismatch else 1


if __name__ == "__main__":
    raise SystemExit(main())
