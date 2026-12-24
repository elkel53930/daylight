#!/usr/bin/env python3
"""通し運転のログ（時刻・状態・ボール数）を JSONL で保存する。

robosweep_app.py は SessionLogger を直接使うので、アプリの運転では
このスクリプトを別に起動する必要はない。単体で使うのは次の2つ:

    python3 session_log.py summary logs/session_<日時>.jsonl  # 集計
    python3 session_log.py record    # 手動操作など、アプリ以外の運転を記録

record は Eiffel だけを読む（mob のシリアルは走行側が使うため触らない）。
実行中に文字を打って Enter すると、それ以降の状態名として記録される。
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _common import RobosweepConfig, add_common_args, output_path  # noqa: E402
from eiffel_client import EiffelClient, Freshness  # noqa: E402


class SessionLogger:
    """1行1レコード。電源断でも直前まで残るよう毎行 flush する。"""

    def __init__(self, path: Path, *, clock: Callable[[], float] = time.monotonic):
        self.path = Path(path)
        self._clock = clock
        self._t0 = clock()
        self._f = open(self.path, "a", encoding="utf-8")

    def log(self, state: str, balls: Optional[int], event: str = "tick", **extra) -> None:
        """balls は Eiffel が見ている自陣ボール数。観測できないときは None。"""
        record = {
            "time": datetime.now().isoformat(timespec="milliseconds"),
            "t": round(self._clock() - self._t0, 3),
            "state": state, "balls": balls, "event": event, **extra,
        }
        self._f.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
        self._f.flush()

    def close(self) -> None:
        self._f.close()


def ball_count(client: EiffelClient) -> Optional[int]:
    """観測中のボール数。一台でも途絶していれば全体の数は不明なので None。"""
    if Freshness.LOST in client.freshness_by_unit().values():
        return None
    return len(client.latest_balls())


def load(path: Path) -> List[dict]:
    """ログを読む。電源断で最終行が途切れている場合はそこで打ち切る。"""
    records = []
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    for i, line in enumerate(lines):
        try:
            records.append(json.loads(line))
        except ValueError:
            if i != len(lines) - 1:
                raise ValueError(f"{path}:{i + 1}: 壊れた行")
    return records


def summarize(records: Sequence[dict]) -> dict:
    """状態ごとの滞在時間、ボール数の時間平均、イベント回数。"""
    state_s: Dict[str, float] = {}
    events: Dict[str, int] = {}
    ball_area = ball_time = 0.0
    for r, nxt in zip(records, list(records[1:]) + [None]):
        if r["event"] != "tick":
            events[r["event"]] = events.get(r["event"], 0) + 1
        if nxt is None:
            continue
        dt = nxt["t"] - r["t"]
        state_s[r["state"]] = state_s.get(r["state"], 0.0) + dt
        if r["balls"] is not None:
            ball_area += r["balls"] * dt
            ball_time += dt
    duration = records[-1]["t"] - records[0]["t"] if records else 0.0
    return {
        "duration_s": round(duration, 3),
        "state_s": {k: round(v, 3) for k, v in state_s.items()},
        "balls_mean": round(ball_area / ball_time, 3) if ball_time else None,
        "balls_unknown_s": round(duration - ball_time, 3),
        "events": events,
    }


def record(args) -> int:
    config = RobosweepConfig.load(args.config)
    path = output_path(args.out_dir, config, "session", ".jsonl")
    client = EiffelClient(config)
    logger = SessionLogger(path)
    state = ["MANUAL"]

    def read_labels() -> None:
        for line in sys.stdin:
            if line.strip():
                state[0] = line.strip()

    threading.Thread(target=read_labels, daemon=True).start()
    client.start()
    print(f"記録中: {path}\n状態名を打って Enter で切替、Ctrl+C で終了")
    try:
        while True:
            logger.log(state[0], ball_count(client),
                       cells=[b.cell for b in client.latest_balls()])
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print()
    finally:
        client.stop()
        logger.close()
    print(json.dumps(summarize(load(path)), ensure_ascii=False, indent=2))
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="通し運転ログ")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p_rec = sub.add_parser("record", help="Eiffel を見ながら記録する")
    add_common_args(p_rec)
    p_rec.add_argument("--interval", type=float, default=0.5)
    p_sum = sub.add_parser("summary", help="保存済みログを集計する")
    p_sum.add_argument("path", type=Path)
    args = ap.parse_args(argv)
    if args.cmd == "summary":
        print(json.dumps(summarize(load(args.path)), ensure_ascii=False, indent=2))
        return 0
    return record(args)


if __name__ == "__main__":
    raise SystemExit(main())
