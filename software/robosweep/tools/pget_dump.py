#!/usr/bin/env python3
"""mob の全パラメータ（PGET）を JSON へ保存する（モータは回さない）。

    python3 pget_dump.py                 # logs/pget_<日時>.json
    python3 pget_dump.py --label before  # logs/pget_before_<日時>.json

ファーム書き込みの前後で1回ずつ取り、diff で比べる使い方を想定する。
"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path
from typing import Optional, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _common import (  # noqa: E402
    RobosweepConfig, add_common_args, open_base, output_path, write_json,
)


def dump(base, path: Path) -> int:
    """全件を取得して保存し、件数を返す。途中で切れたら保存しない。"""
    params = base.get_all_params()
    write_json(path, {
        "saved_at": datetime.now().isoformat(timespec="seconds"),
        "count": len(params),
        "params": params,
    })
    return len(params)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="mob パラメータの保存")
    add_common_args(ap, mob=True)
    ap.add_argument("--label", default="", help="ファイル名に入れる目印")
    args = ap.parse_args(argv)
    config = RobosweepConfig.load(args.config)

    prefix = f"pget_{args.label}" if args.label else "pget"
    path = output_path(args.out_dir, config, prefix, ".json")
    base = open_base(args, config)
    try:
        count = dump(base, path)
    finally:
        base.close()
    print(f"{count} 件を保存: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
