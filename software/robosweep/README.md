# robosweep

ロボスイープ競技アプリ。俯瞰カメラ Eiffel 2台（(0,0) 北東向き /
(16,0) 北西向き、各8×8監視）を壁地図＋ボールセル位置の主情報源とし、
機体 Daylight（Liner、スタート (0,8)）がボールを回収して相手陣地へ
送り込む。設計の全体像は開発メモの設計案（第2〜4節）を参照。

現状は M1（骨格）: 設定・地図・巡回選定・経路計画・Eiffel クライアント。
状態機械（mission.py）・接近・投擲・シミュレータ拡張は M2 以降。

## モジュール

| ファイル | 内容 |
|---|---|
| `config.py` | `RobosweepConfig`。Eiffel 接続先・鮮度閾値・スタートセル等を集約。YAML 上書き可（`config/robosweep.yaml`、無ければ既定値） |
| `eiffel_client.py` | Eiffel 2台の `/status.json` ポーリング統合。座標統合（(16,0) 側は鏡像変換 `col' = 15 - col`、壁の東西入替）、鮮度管理（正常1秒以内／劣化1〜3秒／途絶3秒超）。HTTP 取得部は差し替え可能 |
| `field_map.py` | 陣地・境界・訪問時刻を持つ地図。Eiffel 地図の取り込み（`walls_valid`、複数回一致で確定、確定辺は Eiffel 観測で覆さない、機体観測優先）、セル種別（自陣／相手／未確定）の到達可能性判定 |
| `patrol.py` | 巡回・ボール直行の目標選定。ボールセル優先、次に未確認時間×着弾重み−移動コスト |
| `navigator.py` | 目標セルへの経路計画と簡易シミュレーション移動 |

## 既存部品の流用

- `micromouse/maze.py` の `Maze` / `Direction` / `Pose` / `WallState`:
  `field_map.py` が内包して拡張する。辺単位3状態・隣接整合・距離マップが
  そのまま使えるため。
- `micromouse/path_planner.py` の `plan_cell_path` / `path_to_motions`:
  `navigator.py` がそのまま使う。同じ地図モデル前提で実装・テスト済み
  のため、自前 BFS は書かない。

import は既存流儀どおりフラット import で、兄弟ディレクトリ
（`../micromouse`）を `sys.path` に足して参照する。

## テスト

標準ライブラリのみで動く（YAML 読込時のみ `yaml` を遅延 import）。

```bash
cd software
python3 -m unittest discover -s robosweep/tests -v
```

鏡像変換、鮮度判定、地図確定規則、巡回選定、経路計画と、
簡易シミュレーション上での目標セル移動・巡回ループをカバーする。

## 注意

- (16,0) 側 Eiffel の鏡像変換は実機検証まで確定扱いしない。
- Eiffel のホスト名既定値はプレースホルダ。実機では
  `config/robosweep.yaml` で上書きする。
- フィールド形状は競技開始まで非公開のため、Eiffel 地図の取得は
  競技開始後に行う（規定4-3）。
