"""tools/ 共通処理（import パス、引数、mob 接続、ログ保存先）。"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Optional

_ROBOSWEEP = Path(__file__).resolve().parent.parent
# config.py は micromouse 側にも同名があるため、robosweep を先頭に置いて
# 最初に import しておく（以後は sys.modules のものが使われる）。
sys.path.insert(0, str(_ROBOSWEEP.parent / "micromouse"))
sys.path.insert(0, str(_ROBOSWEEP))

from config import RobosweepConfig  # noqa: E402


def add_common_args(ap: argparse.ArgumentParser, *, mob: bool = False) -> None:
    ap.add_argument("--config", type=Path, default=None, help="設定 YAML のパス")
    ap.add_argument("--out-dir", type=Path, default=None,
                    help="保存先（既定は設定の log_dir）")
    if mob:
        ap.add_argument("--port", default=None, help="mob シリアルポート")
        ap.add_argument("--baud", type=int, default=None)


def open_base(args, config: RobosweepConfig):
    """mob へ接続する。pyserial が要るのはここだけ（テストでは呼ばない）。"""
    from mobile_base import MobileBase

    return MobileBase(
        args.port or config.port,
        args.baud or config.baud,
        timeout_s=config.command_timeout_s,
    )


def output_path(out_dir: Optional[Path], config: RobosweepConfig,
                prefix: str, suffix: str) -> Path:
    """<保存先>/<prefix>_<日時><suffix>。ディレクトリは無ければ作る。"""
    directory = Path(out_dir or config.log_dir)
    directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return directory / f"{prefix}_{stamp}{suffix}"


def write_json(path: Path, data: dict) -> None:
    path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def percentile(values, q: float) -> Optional[float]:
    """最近傍順位の百分位。空なら None。"""
    ordered = sorted(values)
    if not ordered:
        return None
    return ordered[min(len(ordered) - 1, max(0, round(q * (len(ordered) - 1))))]
