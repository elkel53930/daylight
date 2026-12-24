# robosweep

ロボスイープ競技アプリ。俯瞰カメラ Eiffel 2台（自陣地の左下・右下、各8×8監視）を
壁地図＋ボールセル位置の主情報源とし、機体 Daylight（Liner、
スタート (0,7) 南向き）がボールを回収して相手陣地へ送り込む。
陣地は南北半分（各16x8長方形）で境界は直線・全面壁、投擲の
飛距離は1セル分（(x,7) から北隣の (x,8) へ）という前提。設計の全体像は開発メモの設計案（第2〜4節）を参照。

現状は M4（パラメータ調整）まで: 設定・地図・巡回選定・
経路計画・Eiffel クライアント（M1）、ランダムフィールド生成・ボール
ダイナミクス・Eiffel 観測モデル・機体センサ観測モデル・最小の
競技ループ（M2）、競技状態機械・ボール追跡・閉ループ接近・投擲判定・
モンテカルロ評価（M3）、直線境界・飛距離1セル前提への修正と
感度評価によるパラメータ調整（M4）に加え、実機テスト用の記録ツールと
実機アプリの骨格（`robosweep_app.py`、回収・投擲はまだ無い）がある。
実機への配置と当日の手順は [DEPLOY.md](DEPLOY.md) を参照。

## 座標系

全モジュール・設定・ログで共通（2026-12-25 本人確認済み）。
**北が上、東が右**。`col` は東へ、`row` は北へ増え、どちらも 0 始まり（0〜15）。

```
                  北 (row+)
  row 15 +--------------------------------+
         |                                |
         |            相手陣地            |
         |      row 8-15 / col 0-15       |
         |                                |
  row  8 |   ^ 投擲: (x,7) から北へ1セル  |
         +================================+  境界（row7/8 間の直線）
  row  7 | S              |               |
         | |南向き        |               |
         | v           自陣地             |
         |      row 0-7 / col 0-15        |
         |  Eiffel 1 担当 | Eiffel 2 担当 |
         |  col 0-7       |  col 8-15     |
  row  0 | E1             |            E2 |
         +--------------------------------+
         col 0          7 8             15    東 (col+) ->

  S  = スタート (0,7)、南向き
  E1 = Eiffel 1 (0,0) 左下   E2 = Eiffel 2 (15,0) 右下
```

| 項目 | 値 | 定義している場所 |
|---|---|---|
| セル座標 | `(col, row)` = `(x, y)`、1セル180mm | `field_map.py` |
| 連続座標 [mm] | 原点は (0,0) の左下の角。x は東、y は北 | `approach.py` ほか |
| 角度 | 0=東、90=北、180=西、270=南（反時計回りが正） | `config.start_heading_deg` |
| スタート | `(0,7)`、270度 | `config.start_cell` |
| 境界 | `row >= 8` は相手陣地 | `FieldMap(boundary_row=8)` |
| Eiffel 1（`eiffel_sw`） | ローカル座標 = 全体座標 | `mirror_axis: ""` |
| Eiffel 2（`eiffel_se`） | `col' = 15 - col`、`row' = row`、壁の E/W を入替 | `mirror_axis: col` |

両端の (0,7) と (15,7) からは投げない。方向のばらつき（±25度）で
東西の場外へ出うるため、`thrower.py` が除外する。

## モジュール

| ファイル | 内容 |
|---|---|
| `config.py` | `RobosweepConfig`。Eiffel 接続先・鮮度閾値・スタートセル等を集約。YAML 上書き可（`config/robosweep.yaml`、無ければ既定値） |
| `eiffel_client.py` | Eiffel 2台の `/status.json` ポーリング統合。座標統合（Eiffel 2 は鏡像変換 `col' = 15 - col`、壁の東西入替）、鮮度管理（正常1秒以内／劣化1〜3秒／途絶3秒超）。HTTP 取得部は差し替え可能 |
| `field_map.py` | 陣地・境界・訪問時刻を持つ地図。Eiffel 地図の取り込み（`walls_valid`、複数回一致で確定、確定辺は Eiffel 観測で覆さない、機体観測優先）、セル種別（自陣／相手／未確定）の到達可能性判定 |
| `patrol.py` | 巡回・ボール直行の目標選定。ボールセル優先、次に未確認時間×着弾重み−移動コスト |
| `navigator.py` | 目標セルへの経路計画と簡易シミュレーション移動 |
| `ball_tracker.py` | ボール観測の統合と追跡。Eiffel セル（事前分布）と機体カメラ観測（方位・距離）を連続座標の候補へ融合し、確度・滞留時間で優先順位付け。諦めたセルの抑制付き |
| `approach.py` | ボールへの閉ループ接近。希望姿勢（すくい範囲）とのずれから turn/move/aligned を決める。壁際ボールは壁に平行に接近。キャッチ成功確率モデルもここ |
| `thrower.py` | 投擲可否判定（境界隣接・確定壁・正対±10度・方向コーンの場外回避・相手奥行き・保持確認）と投擲位置選定、保持状態管理（単発の ball_raw 低下では落下にしない） |
| `mission.py` | 競技状態機械（11状態）。観測 `RobotObservation` を受けて動作 `Action` を返すハード非依存設計で、実機アダプタとシミュレータで共用する。Eiffel 割り込み、途絶時フォールバック、処理予算45秒、残り時間方針、停止機会の定期 GCAL、異常時縮退を含む |

### 実機アプリ `robosweep_app.py`

準備（GCAL）→ 開始 → Eiffel 接続・地図取得 → ボール直行／巡回 → 終了。
1セルごとに停止して前壁を確かめながら進み、ボールの1セル手前で正対して
知らせる。`mission.py` の状態機械はまだ使っていない（カメラとアームを
つなぐ段階で接続する）。判断の理由はファイル冒頭のコメントにある。

```bash
python3 robosweep_app.py                              # 実機
python3 robosweep_app.py --duration 30                # 短い走行
python3 robosweep_app.py --sim 1 --no-ui --autostart  # ハードなし（1 はシード）
```

ホーム画面から起動するには `/etc/robot-ui/applications.yaml` に追記する
（`default_app` のコード変更・再起動は不要）:

```yaml
  - name: RoboSweep
    command:
      - /home/k-iida/dev/daylight/software/venv/bin/python3
      - /home/k-iida/dev/daylight-robosweep/software/robosweep/robosweep_app.py
    priority: 20
```

UI へは priority=20 で接続する。R で準備と開始、L で中断と終了。終了すると
UI を手放し、ホーム画面へ戻る。走行中にボタンを読めなくなったときも止まる。

設定は `config/robosweep.yaml.example` を `config/robosweep.yaml` にコピーして
編集する。

### tools/（実機テストの記録）

どれもモータを回さない。保存先は `logs/`（git 管理外）。

| ファイル | 内容 |
|---|---|
| `tools/gyro_drift.py` | 静止中の `odo_ang` の傾き [dps] を GCAL の前後で比べる |
| `tools/pget_dump.py` | mob の全パラメータを JSON に保存する |
| `tools/eiffel_check.py` | Eiffel 2台の応答・座標変換・遅延を確かめ、生データを残す |
| `tools/session_log.py` | 通し運転のログ（時刻・状態・ボール数）。アプリが内部で使うほか、単体で記録・集計できる |

### sim/（M2 シミュレータ）

座標系は上の「座標系」と同じ。

| ファイル | 内容 |
|---|---|
| `sim/field_gen.py` | ランダムフィールド生成（シード固定で再現可能）。南北半分の2陣地（各16x8・128セル）、境界は直線で全面壁、スタート (0,7) は自陣地の左上隅、迷路状の内部壁（ループ開口率）、部分壁（辺の区間 `[t0,t1]`、格子点に接しない壁）。真の壁配置 API と規定条件の `validate()` |
| `sim/ball_dynamics.py` | ボール（半径35mm、連続座標）の配置・着弾・転がり。摩擦減衰、壁線分との反射（反発係数）、飛行と着弾、場外判定。相手着弾はポアソン間隔で自陣地へ増え、境界近くへの偏りを設定可能。初期ボール2個の配置もここ |
| `sim/eiffel_sim.py` | Eiffel 観測モデル。真値から実機と同じ `status.json` 形式を各台のローカル座標で生成（鏡像変換はクライアント側が行う）。壁誤検出・見落とし（部分壁は誤判定率UP、時間相関あり）、ボール誤帰属・遮蔽見落とし・誤検出、`yellow_frac` 擬似生成、5FPSサンプリング、通信遅延、台ごとの途絶注入（途絶中 fetcher は例外）。ノイズ係数は dataclass で、ゼロにすれば完全観測 |
| `sim/observation.py` | 機体センサ観測モデル。壁センサ（左/前/右、部分壁は誤判定率UP）、カメラ（画角約102度、方位ノイズ σ0.2度級、距離ノイズは距離の2乗比例）、ジャイロ（ドリフト蓄積、静止時 GCAL で bias リセット・積分角度保持） |
| `sim/montecarlo.py` | モンテカルロ実行と評価指標。mission 状態機械を環境（移動・回収確率・投擲分散・着弾・途絶注入・ジャイロドリフト）で駆動し、得点差（5回判定）・自陣ボール時間平均・回収/投擲・場外/越境・発見遅れ・処理時間を集計する。CLI 付き |
| `sim/app_sim.py` | `robosweep_app.py` を仮想時計・仮想機体・仮想 Eiffel で動かす（`--sim` とテスト用）。壁を突き抜けると例外になる |
| `sim/sim_base.py` | 最小の競技ループ。上記と M1（EiffelClient / FieldMap / PatrolPolicy / Navigator）を接続しセル単位で移動。Eiffel 正常時はボール直行、ボールが無ければ死角（担当領域外）の補完巡回、片側途絶は生存側で継続、両側途絶（鮮度LOST）でフォールバック巡回（`unknown_as_open=True`）へ切り替わり、復帰で直行へ戻る。ボールセル到達で回収済みとして除去（接近・投擲の詳細は M3）。実行ログ（時刻・モード・目標・理由・鮮度）を返す |

シミュレーションの実行例（`software/robosweep/` で）:

```python
import sys
sys.path.insert(0, ".")
sys.path.insert(0, "sim")
import sim_base
from eiffel_sim import EiffelNoiseParams
from observation import WallSensorParams

config = sim_base.SimConfig(
    seed=1, duration_s=90.0, landing_rate_per_s=0.05,
    eiffel_params=EiffelNoiseParams.zero(),
    wall_sensor_params=WallSensorParams.zero(),
    outage_all=[(20.0, 40.0)],  # 両側途絶の注入
)
result = sim_base.run_simulation(config)
print(result.collected, result.mode_time_s)
for entry in result.log:
    print(entry.t, entry.mode, entry.event, entry.target, entry.reason)
```

モンテカルロ評価の実行例（`software/robosweep/` で）:

```bash
python3 sim/montecarlo.py --trials 20 --seed 0
python3 sim/montecarlo.py --trials 20 --seed 0 --outage-all 100:130  # 両側途絶30秒
```

## 既存部品の流用

- `micromouse/maze.py` の `Maze` / `Direction` / `Pose` / `WallState`:
  `field_map.py` が内包して拡張する。辺単位3状態・隣接整合・距離マップが
  そのまま使えるため。
- `micromouse/path_planner.py` の `plan_cell_path` / `path_to_motions`:
  `navigator.py` がそのまま使う。同じ地図モデル前提で実装・テスト済み
  のため、自前 BFS は書かない。

import は既存流儀どおりフラット import で、兄弟ディレクトリ
（`../micromouse`）を `sys.path` に足して参照する。`sim/` 内の
モジュールも冒頭で `sys.path` を調整し、親ディレクトリの M1
モジュールと `sim/` 内モジュールをフラット import する
（`config.py` が micromouse 側と同名のため、robosweep 側を
先に置く順序に注意）。

## テスト

標準ライブラリのみで動く（YAML 読込時のみ `yaml` を遅延 import）。

```bash
cd software
python3 -m unittest discover -s robosweep/tests -v
```

鏡像変換、鮮度判定、地図確定規則、巡回選定、経路計画に加え、
M2 ではフィールド生成の規定条件（複数シードで `validate()` 通過、
対称性・分断・到達可能性・壁全長・部分壁）、ボールの着弾・転がり・
壁反射・場外、Eiffel 観測（ノイズゼロで真値一致、誤検出・途絶注入、
5FPS の `last_update` 据え置き）、ジャイロドリフトと GCAL、
カメラ距離ノイズ、競技ループのボール直行→途絶でフォールバック
巡回→復帰で直行、の切り替えをカバーする。M3 ではボール追跡の融合・
消滅除去・抑制、接近の整列判定・壁際平行接近、投擲条件（コーンの
場外回避含む）と保持管理、状態機械の全サイクル・割り込み・予算諦め・
落下検知・復帰、モンテカルロ1試合の完走（場外・越境ゼロ）と
途絶注入・再現性をカバーする。

## 注意

- Eiffel 2 の配置（右下）は確定だが、実機がこの鏡像の向きでローカル
  座標を返すかは未確認（`tools/eiffel_check.py` で確かめる）。
  `sim/eiffel_sim.py` はクライアントの変換の逆変換でローカル座標を
  出すため、変換が実機と食い違う場合は両方を直すこと。
- フィールド生成の陣地形状は南北半分の長方形に固定している。
- Eiffel のホスト名既定値はプレースホルダ。実機では
  `config/robosweep.yaml` で上書きする。
- フィールド形状は競技開始まで非公開のため、Eiffel 地図の取得は
  競技開始後に行う（規定4-3）。
