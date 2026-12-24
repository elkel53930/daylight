# robosweep 実機デプロイ手順（2026-12-26 実機テスト用）

コマンドは断りがない限り CM4 上で実行する。**環境を変える操作**には
⚠️ を付けた。実行は本人が行う。

- [0. 先に決めること](#0-先に決めること)
- [1. 事前準備（前日まで、目安1時間）](#1-事前準備前日まで目安1時間)
- [2. ファーム書き込み](#2-ファーム書き込み)
- [3. 当日の確認順序](#3-当日の確認順序)
- [4. 困ったとき](#4-困ったとき)
- [5. 元に戻す](#5-元に戻す)

## 0. 先に決めること

### どの mob ファームで走るか

`FWD`/`STOP`/`TURN` を使う本アプリが動くファームは次の2つ。どちらも
一長一短で、そのままで万全なものは無い。

| | 本ブランチ `software/mob` | `micromouse-exploration` の `software/mm_mob` |
|---|---|---|
| ジャイロ角度積分の GCAL 補正 | あり | **なし**（静止中も角度が流れる） |
| ホイール径 | **23.4mm**（7月の値） | 21.8mm（11月に実測で修正） |
| 旋回制御 | 7月版 | 11月版（台形プロファイル、ガタつき対策済み） |

本ブランチのファームのまま走ると、21.8mm が正しい場合、1セル 180mm の
指令で実際は約168mm しか進まない。応急策として、距離を実測して
`drive_distance_scale` で補正する（[3-4](#3-4-1セルの距離と旋回)）。
この倍率は `robosweep_app.py` だけに効き、`hw_test.py` には効かない。

`micromouse-exploration` 系列の `software/mob`（`PATH_FOLLOW` 版）には `FWD`/`STOP` が
無く、**本アプリは動かない**。

### Eiffel の配置と版

- 本アプリは2台それぞれのトップレベル `cells`/`balls` を読み、南西
  （行0〜7）と北西（行8〜15）として統合する。
- 2026-08-30 時点の Eiffel は1号機が2台分を `combined`（**横16×縦8**）に
  まとめる版だった。縦に並べる今回の配置では `combined` を使わないが、
  **2号機も自分の 8×8 を `/status.json` で返すこと**が必要。
- 同じ版の `last_update` は1秒刻みだった。その場合、新規観測は1秒に1回と
  数えられ、地図の確定（3回一致）に3秒以上かかる。

## 1. 事前準備（前日まで、目安1時間）

### 1-1. 作業ツリーを分けて置く

実機では `ui_server` などが `~/dev/daylight` の作業ツリーを直接参照している。
そこでブランチを切り替えると、稼働中のアプリも入れ替わる。別のフォルダに
置けば影響しない。

```bash
cd ~/dev/daylight
git status --short --branch        # いまのブランチを控えておく（戻すときに使う）
git fetch origin
git worktree add ~/dev/daylight-robosweep robosweep/m1
cd ~/dev/daylight-robosweep/software
PY=~/dev/daylight/software/venv/bin/python3      # venv は既存のものを使う
```

以降の `$PY` はこの値。端末を開き直したら設定し直す。

### 1-2. 依存の確認（インストールはしない）

```bash
$PY -c "import serial, yaml, msgpack, PIL; print('ok')"
```

足りなければ ⚠️ `~/dev/daylight/software/venv/bin/pip install -r requirements.txt`。

### 1-3. 設定ファイル

```bash
cp robosweep/config/robosweep.yaml.example robosweep/config/robosweep.yaml
nano robosweep/config/robosweep.yaml
```

直すのは Eiffel 2台の `host`、`start_cell`、`start_heading_deg`。
`robosweep.yaml` は git 管理外。

### 1-4. ハードなしの起動確認

```bash
$PY robosweep/robosweep_app.py --sim 1 --no-ui --autostart
```

数秒で終わり、最後に `=== FINISH ===` が出ればよい。

### 1-5. メニューへの登録

⚠️ `/etc/robot-ui/applications.yaml` へ追記する（root 所有）。
メニューを開くたびに読み直されるので、サービスの再起動は不要。

```yaml
  - name: RoboSweep
    command:
      - /home/k-iida/dev/daylight/software/venv/bin/python3
      - /home/k-iida/dev/daylight-robosweep/software/robosweep/robosweep_app.py
    priority: 20
```

登録しない場合も、SSH から `$PY robosweep/robosweep_app.py` で起動できる。
このときも OLED とボタンは使える。

### 1-6. 持ち物

Eiffel 2台と電源、ボール、充電済みバッテリー、テザリング用の端末、
SSH 用 PC、定規かメジャー。

## 2. ファーム書き込み

### 2-1. いまの状態を保存する（モータは回らない）

```bash
$PY robosweep/tools/pget_dump.py --label before
```

件数と項目名で、入っているファームが分かる。

| 件数 | 特徴のある項目 | ファーム |
|---|---|---|
| 39 | 下の2つが無い | 本ブランチの `mob`（ジャイロ修正の有無は 2-3 で確認） |
| 47 | `turn_prof_*` | `mm_mob` |
| 48 | `path_*` | 新しい `mob`（`PATH_FOLLOW` 版。本アプリは動かない） |

`PLISTEND not received` で失敗したら、まずもう一度実行する
（接続直後は ESP32 のリセットで応答を取りこぼすことがある）。

### 2-2. 書き込む ⚠️

車輪を浮かせ、シリアルを使うアプリをすべて終了してから行う。

```bash
cd ~/dev/daylight-robosweep/software/mob
grep -n "gyro_offset_.load" sensors.cpp    # 積分の行にも出ること（ジャイロ修正済み）
make build                                  # コンパイルだけ
make upload PORT=/dev/ttyUSB0               # 書き込み
cd ..
```

`arduino-cli` が見つからなければ `export PATH=~/bin:$PATH`。
リモートビルドを使う場合は、既存の `Makefile.local` を `mob/` へコピーする。

### 2-3. 書き込み後の確認

```bash
$PY robosweep/tools/pget_dump.py --label after
$PY robosweep/tools/gyro_drift.py            # 静置で約2分
```

- `after` が39件であること。
- `PSAVE` 済みの値は書き込みでは消えず、**同じ名前の項目は前の値のまま**残る。
  `robosweep/logs/` の `after` を `mob/params.cpp` の既定値と見比べる。
- `gyro_drift.py` の判定が「旧ファームの疑い」なら、書き込みができていない。

## 3. 当日の確認順序

前の項目が通るまで次へ進まない。3-4 以降は機体が動くので、すぐ持ち上げ
られる位置で行う。合計2時間の配分の目安を付けた。

### 3-1. 接続と電圧（5分、動かない）

```bash
$PY micromouse/hw_test.py sen        # 電圧・センサ値・角度が更新される
$PY robosweep/tools/gyro_drift.py --duration 30
```

電圧が 6.5V を下回るとアプリは走行を止める。

### 3-2. 壁しきい値（10分、動かない）

```bash
$PY micromouse/hw_test.py walls
```

機体を**セルの中心に、壁へまっすぐ**置き、壁あり・なしの値を控える。
その中間を `robosweep.yaml` の `wall_*_threshold` に書く。

- 前センサは、1セル先の壁でも約188が出た実測がある（すぐ前の壁は800〜890）。
  **1セル先に壁がある場所でも測り**、それより大きくする。
- `micromouse.yaml` のしきい値はセル境界で読む値なので、写さない。
- `walls` 画面の `#`/`.` は `micromouse.yaml` での判定。見るのは数値だけ。

### 3-3. Eiffel（25分、動かない）

> 競技本番では、開始前にフィールドの地図を取得してはならない（規定4-3）。
> `eiffel_check.py` は練習の場だけで使う。

```bash
$PY robosweep/tools/eiffel_check.py
```

2台とも `ok` が増え、`警告` の内容に心当たりがあること。次に座標変換を
確かめる。ボールを全体座標（原点は南西、COL=東、ROW=北）の決めた位置に
**左右・上下に非対称に**置く。

```bash
$PY robosweep/tools/eiffel_check.py --expect-ball 2,3 --expect-ball 5,12
```

- 2台とも `一致` ならよい。
- `不一致` なら「期待に合う向き」を見る。複数出たら、ボールの位置を変えて
  もう一度行い、共通する向きに絞る。
- 遅延は `rtt_ms_*`。`rtt_ms_p95` が 300 に近ければ
  `eiffel_http_timeout_s` を延ばす。`observation_age_s` は CM4 と Eiffel の
  時計のずれを含むので参考値。

### 3-4. 1セルの距離と旋回（20分）

まっすぐ3セル以上空いた場所で行う。

```bash
$PY micromouse/hw_test.py fwd --cells 1     # 実際に進んだ距離を定規で測る
$PY micromouse/hw_test.py turn left
$PY micromouse/hw_test.py turn right
```

3回測った平均から `drive_distance_scale = 180 ÷ 実測mm` を
`robosweep.yaml` に書く。例: 168mm なら 1.071。

### 3-5. アプリ: 短い走行（15分）

借りる迷路には陣地境界の壁が無い。アプリは col 8 以上へ入らないが、
**自己位置がずれると守れない**ので、最初は目を離さない。

1. 機体を `start_cell` の中心に、`start_heading_deg` の向きで置く。
2. ボールを置かずに起動する。

   ```bash
   $PY robosweep/robosweep_app.py --duration 30
   ```

3. R で準備（GCAL、触らない）、`READY` で R を押すと音の1秒後に動き出す。
4. 走行中に **L で止まること**を最初の走行で確かめる。

### 3-6. ボール直行と通し運転（35分）

1. ボールを1個置いて `--duration 60`。ボールの1セル手前で止まって正対し、
   音が鳴ればよい（回収はまだしない。20秒後にまた同じボールへ向かう）。
2. 走行中に Eiffel を1台ずつ止め、巡回が続くことを見る。
3. メニューの RoboSweep から起動し、5分間の通し運転を行う。
4. 終了後に L でメニューへ戻れることを確かめる。

ログはアプリが自動で残す。あとから集計する場合:

```bash
$PY robosweep/tools/session_log.py summary robosweep/logs/session_<日時>.jsonl
```

### 3-7. データの持ち帰り（10分）

`robosweep/logs/` と `robosweep/config/robosweep.yaml` を PC へコピーする。
どちらも git 管理外なので、push では残らない。

## 4. 困ったとき

| 症状 | 見るところ |
|---|---|
| すぐ止まらないと危ない | L ボタン。効かなければ機体を持ち上げて電源を切る |
| `SEN no response` | もう一度実行。続くならケーブルと、他にシリアルを使うアプリ |
| 走行コマンドがタイムアウト | ファームが `PATH_FOLLOW` 版でないか（2-1 の表） |
| その場で動かない | ログの `map_timeout` の `errors`、`own_cells`、前壁しきい値 |
| 壁が無いのに `blocked` が続く | 前壁しきい値が低い（3-2） |
| 走るほど中心からずれる | `drive_distance_scale`（3-4）、ドリフト（3-1） |
| ui_server へ接続できない | 自動でコンソール操作になる。中断は Ctrl+C |

## 5. 元に戻す

```bash
cd ~/dev/daylight/software/mob && make upload PORT=/dev/ttyUSB0   # ⚠️ 元のファームへ
```

`mm_mob` だった場合は `software/mm_mob` で行う。フォルダが不要になったら、
ログを持ち帰ったあとで `git worktree remove ~/dev/daylight-robosweep`。
