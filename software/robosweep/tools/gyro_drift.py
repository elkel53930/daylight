#!/usr/bin/env python3
"""静止中の odo_ang の傾きからジャイロドリフト [dps] を測る（モータは回さない）。

    python3 gyro_drift.py                  # 60秒 → GCAL → 60秒
    python3 gyro_drift.py --duration 180   # 分解能を上げる

mob の SEN は odo_ang を小数2桁（0.01rad = 0.57度刻み）で送るため、
1回の値ではなく直線当てはめの傾きで見る。見分けられる最小の傾きは
おおよそ 0.57度 / 計測秒数（60秒で約 0.01dps）。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _common import (  # noqa: E402
    RobosweepConfig, add_common_args, open_base, output_path, write_json,
)

ODO_ANG_STEP_RAD = 0.01  # mob.ino の SEN は "%.2f"

Sample = Tuple[float, float]  # (経過秒, odo_ang [rad])


@dataclass(frozen=True)
class DriftEstimate:
    slope_dps: float
    resolution_dps: float      # 量子化で決まる見分けの下限
    residual_rms_deg: float    # 大きければ計測中に機体が動いた疑い
    duration_s: float
    samples: int

    @property
    def significant(self) -> bool:
        return abs(self.slope_dps) > self.resolution_dps


def estimate_drift(samples: Sequence[Sample]) -> DriftEstimate:
    """最小二乗直線の傾きを求める。"""
    if len(samples) < 3:
        raise ValueError(f"サンプルが足りません: {len(samples)}")
    n = len(samples)
    mt = sum(t for t, _ in samples) / n
    ma = sum(a for _, a in samples) / n
    stt = sum((t - mt) ** 2 for t, _ in samples)
    if stt <= 0:
        raise ValueError("サンプルの時刻がすべて同じです")
    slope = sum((t - mt) * (a - ma) for t, a in samples) / stt
    sse = sum((a - ma - slope * (t - mt)) ** 2 for t, a in samples)
    duration = samples[-1][0] - samples[0][0]
    return DriftEstimate(
        slope_dps=math.degrees(slope),
        resolution_dps=math.degrees(ODO_ANG_STEP_RAD) / duration,
        residual_rms_deg=math.degrees(math.sqrt(sse / n)),
        duration_s=duration,
        samples=n,
    )


def compare(before: DriftEstimate, after: DriftEstimate) -> str:
    """GCAL 前後の比較結果を一文で返す。"""
    if not after.significant:
        if before.significant:
            return "GCAL でドリフトが分解能以下になった（補正が積分に効いている）"
        return "GCAL 前後とも分解能以下（この計測では補正の効果は判別できない）"
    if not before.significant:
        return "GCAL 後にドリフトが現れた（GCAL 中に機体が動いた疑い。やり直す）"
    if abs(after.slope_dps) >= 0.5 * abs(before.slope_dps):
        return ("GCAL してもドリフトが半分以下にならない"
                "（角度積分の補正が入っていない旧ファームの疑い）")
    return "GCAL でドリフトは減ったが残っている"


def collect(
    base,
    duration_s: float,
    interval_s: float,
    *,
    on_sample: Optional[Callable[[float, object], None]] = None,
    clock: Callable[[], float] = time.monotonic,
    sleep: Callable[[float], None] = time.sleep,
) -> List[Sample]:
    """duration_s の間 SEN を読み続ける。応答が無かった回は飛ばす。"""
    start = clock()
    samples: List[Sample] = []
    while clock() - start < duration_s:
        frame = base.read_sensors()
        t = clock() - start
        if frame is not None:
            samples.append((t, frame.odo_ang_rad))
            if on_sample is not None:
                on_sample(t, frame)
        sleep(interval_s)
    return samples


def _show(label: str, e: DriftEstimate) -> None:
    print(f"{label}: {e.slope_dps:+.4f} dps（分解能 {e.resolution_dps:.4f}、"
          f"残差 {e.residual_rms_deg:.2f}度、{e.samples}点/{e.duration_s:.0f}秒）")


def measure(base, args, record_file) -> dict:
    def run(phase: str) -> DriftEstimate:
        def on_sample(t, frame):
            record_file.write(json.dumps(
                {"phase": phase, "t": round(t, 4), **asdict(frame)}) + "\n")

        print(f"{phase}: {args.duration:.0f}秒計測します。機体に触れないでください")
        return estimate_drift(
            collect(base, args.duration, args.interval, on_sample=on_sample))

    before = run("before_gcal")
    _show("GCAL 前", before)
    base.gyro_calibrate()
    after = run("after_gcal")
    _show("GCAL 後", after)
    verdict = compare(before, after)
    print(f"判定: {verdict}")
    return {"before": asdict(before), "after": asdict(after), "verdict": verdict}


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="ジャイロドリフト計測（静止）")
    add_common_args(ap, mob=True)
    ap.add_argument("--duration", type=float, default=60.0, help="GCAL 前後それぞれの秒数")
    ap.add_argument("--interval", type=float, default=0.1)
    args = ap.parse_args(argv)
    config = RobosweepConfig.load(args.config)

    raw = output_path(args.out_dir, config, "gyro_drift", ".jsonl")
    base = open_base(args, config)
    try:
        with open(raw, "w", encoding="utf-8") as f:
            result = measure(base, args, f)
    except KeyboardInterrupt:
        print(f"\n中断しました（途中までの生データ: {raw}）")
        return 1
    finally:
        base.close()
    summary = raw.with_suffix(".json")
    write_json(summary, result)
    print(f"保存: {raw}\n      {summary}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
