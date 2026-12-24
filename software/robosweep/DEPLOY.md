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

**本ブランチの `software/mm_mob` を使う。** `micromouse-exploration` の
`mm_mob`（2026-11-15 時点、2204223）に、ジャイロの修正だけを加えた版。

| | 本ブランチ `mm_mob` | `micromouse-exploration` の `mm_mob` | 本ブランチ `mob` |
|---|---|---|---|
| ジャイロ角度積分の GCAL 補正 | あり | **なし**（静止中も角度が流れる） | あり |
| ホイール径 | 21.8mm（11月に実測で修正） | 21.8mm | **23.4mm**（7月の値） |
| 旋回制御 | 11月版（台形プロファイル、ガタつき対策済み） | 同左 | 7月版 |

⚠️ 修正版の `mm_mob` は、ESP32 向けのコンパイルも実機での動作も未確認。
開発 PC では `sensors.cpp` だけを PC 用にコンパイルし、GCAL 後の静止で
角度が流れないことを確かめた。前日までに 2-2 の `make build` を通すこと。

`micromouse-exploration` 系列の `software/mob`（`PATH_FOLLOW` 版）には `FWD`/`STOP` が
無く、**本アプリは動かない**。

### Eiffel の配置と版

- Eiffel 1 は左下 (0,0)、Eiffel 2 は右下 (15,0) に置く
  （図は [README](README.md#座標系)）。本アプリは2台それぞれのトップレベル
  `cells`/`balls` を読み、col 0〜7 と col 8〜15 として統合する。
- 2026-08-30 時点の Eiffel は1号機が2台分を `combined`（**横16×縦8**）に
  まとめる版だった。範囲は自陣地と同じだが、本アプリは `combined` を
  使わない。**2号機も自分の 8×8 を `/status.json` で返すこと**が必要。
- 2号機のローカル座標は、東西の鏡像（`col' = 15 - col`）と仮定している。
  実機で違っていないかを [3-3](#3-3-eiffel25分動かない) で必ず確かめる。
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

直すのは Eiffel 2台の `host`。スタートは (0,7) 南向き（270度）が既定。
前回の例から作った `robosweep.yaml` が残っていれば、作り直す
（`eiffel_nw`、`mirror_axis: row`、`start_cell: [0, 8]` は古い配置の値）。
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
| 39 | 下の2つが無い | 7月系の `mob` |
| 47 | `turn_prof_*` | `mm_mob`（ジャイロ修正の有無は 2-3 で確認） |
| 48 | `path_*` | 新しい `mob`（`PATH_FOLLOW` 版。本アプリは動かない） |

`PLISTEND not received` で失敗したら、まずもう一度実行する
（接続直後は ESP32 のリセットで応答を取りこぼすことがある）。

### 2-2. ビルド確認と書き込み

まずコンパイルだけ行う。機体には何も書かれないので、前日までに済ませる。

```bash
cd ~/dev/daylight-robosweep/software/mm_mob
grep -n "gyro_z_radps - gyro_offset_" sensors.cpp   # 1行出ること（ジャイロ修正済み）
grep -n "WHEEL_DIAMETER.*= 21.8f" sensors.h motion_controller.cpp   # 2行出ること
export PATH=~/bin:$PATH
make build
```

最後に `Local build completed.`（または `Remote build completed.`）が出れば成功。
エラーが出たら書き込まずに、その出力を控える。リモートビルドを使う場合は、
既存の `Makefile.local` を `mm_mob/` へコピーしてからやり直す。

⚠️ 書き込みは、車輪を浮かせ、シリアルを使うアプリをすべて終了してから行う。

```bash
make upload PORT=/dev/ttyUSB0       # ビルドし直してから書き込む
cd ..
```

### 2-3. 書き込み後の確認

```bash
$PY robosweep/tools/pget_dump.py --label after
$PY robosweep/tools/gyro_drift.py            # 静置で約2分
```

- `after` が47件で、`turn_prof_*` があること。
- `PSAVE` 済みの値は書き込みでは消えず、**同じ名前の項目は前の値のまま**残る。
  `robosweep/logs/` の `after` を `mm_mob/params.cpp` の既定値と見比べる。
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
確かめる。ボールを全体座標（左下が 0,0、COL=東、ROW=北）の決めた位置に
置く。位置は、台ごとの 8×8 の中で**左右・上下に非対称な**所にする。

```bash
$PY robosweep/tools/eiffel_check.py --expect-ball 2,3 --expect-ball 12,5
```

(2,3) は Eiffel 1、(12,5) は Eiffel 2 の担当。正しければ Eiffel 2 の
ローカル座標では (3,5) に見えている。

- 2台とも `一致` ならよい。
- `不一致` なら「期待に合う向き」を見る。複数出たら、ボールの位置を変えて
  もう一度行い、共通する向きに絞る。Eiffel 2 で `東西反転` と出なければ、
  今の変換では合わない。設定だけでは直らないこともあるので、結果を控える。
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
`robosweep.yaml` に書く。例: 175mm なら 1.029。`mm_mob` は 21.8mm に
修正済みなので、1.0 に近いはず。大きく外れたら、ファームの取り違えを疑う。
この倍率は `robosweep_app.py` だけに効き、`hw_test.py` には効かない。

### 3-5. アプリ: 短い走行（15分）

借りる迷路には陣地境界の壁が無い。アプリは row 8 以上（北半分）へ入らないが、
**自己位置がずれると守れない**ので、最初は目を離さない。

1. 機体を (0,7) の中心に、**南向き**で置く。(0,7) は境界に接しているので、
   北向きに置き間違えると、最初の移動で相手陣地側へ出る。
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

元のファームは 2-1 の件数で見分ける。`mm_mob`（47件）だったなら、
`micromouse-exploration` に切り替えて `software/mm_mob` で行う。フォルダが不要になったら、
ログを持ち帰ったあとで `git worktree remove ~/dev/daylight-robosweep`。
