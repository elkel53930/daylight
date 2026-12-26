"""recenter.py — カメラで機体の向きを迷路軸へ再ロックする(2026-08-03〜)。

gyroは旋回のたびに少しずつドリフトする。壁に正対してカメラで赤帯上端エッジ
から機体ヨーを推定し、迷路軸(壁に垂直)へ物理的に向きを揃え直すことで、
探索中のヨー累積ドリフトを消す。ユーザー案「前壁をカメラで確認して位置修正、
90°旋回して側壁でも確認」のうち**ヨー(向き)成分**を実装したもの。位置(並進)
の再ローカライズは距離較正(半セル未取得)+精密微小移動プリミティブ(現FWに
無い)が要るため別途。

前提と安全:
- 正対する壁はマス縁の半セル(≈90mm)距離にある(前壁 or 側壁)。カメラの
  ヨー較正は *_HALFCELL を使う。
- 全ての旋回は hold=True(place_controller の並進+角度保持を切らない)で
  drift を最小化する。RANG/SANG は必ず stop 後に出す(TURN保持中に出すと
  turn_goal と角度フレームがずれ暴走する。CLAUDE.md 参照)。align_to_wall は
  内部で set_reference=True 時に stop→SANG,0 を行う。
- 機体の向きによっては中央クロップに隣の壁が混入して detection が壊れる
  (実測: 東壁=清浄、西壁=CW側で汚染)。align_to_wall は is_confident で
  不良フィットを弾き、その場合は補正せず戻る(安全側で「何もしない」)。
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import NamedTuple, Optional

import numpy as np

import camera_model
from camera_align import (
    OnboardCamera,
    PoseEstimate,
    align_to_wall,
    estimate_pose,
    is_confident,
    CALIB_HEIGHT,
    SLOPE_DEG_PER_YAW_DEG_HALFCELL_BOTTOM,
    STRAIGHT_SLOPE_DEG_HALFCELL_BOTTOM,
)
from vision_wall import detect_red_band_top_edge
from wall_bottom import detect_red_band_bottom_edge

# 搭載カメラの距離較正。位置成分は「赤壁の下端エッジ」を使う(2026-08-04、ユーザー方針)。
# 上端エッジは迷路外の背景色に汚染されうるが、下端(赤上面と白壁面=迷路内側の境界)は
# 背景に強い。下端の row_at_center は壁に1mm近づくごと約7.647px 増加(crop0.3)。
# (1,3)平らな北壁で、上端(較正済)を真距離の基準に5点掃引して取得(res<0.8、全点清浄)。
# ⚠️ この線形較正は90mm付近でのみ有効(遠近法で遠距離ほどrowが鈍感)。遠距離からの
# 接近は row 自体(距離に単調)を信号にし、近距離域(row≈ROW_NEAR_STOP)でだけこのmm較正を
# 使う(center_on_front_wall がそれを行う)。上端の旧値は 5.38 / 689.9(参考)。
CAMERA_ROW_PX_PER_MM = 7.647
# 壁が90mm(マス中心)のときの下端エッジ row_at_center(crop0.3)。(1,3)平らな北壁で
# 上端(較正済)を真距離基準に取得(2026-08-04)。位置成分の絶対基準: 現在のrowとの差
# (row-CAMERA_ROW_AT_90MM)/CAMERA_ROW_PX_PER_MM [mm] で90mmからのずれが出る。
CAMERA_ROW_AT_90MM = 841.5

# 位置成分(壁上面位置補正)の信頼度ゲート。
FORWARD_OFFSET_MAX_RES = 2.0   # 赤帯フィット残差[px]の上限(角度成分と同じ清浄判定)
FORWARD_OFFSET_MAX_MM = 45.0   # 単発で許す最大前後オフセット[mm](較正範囲±30mmに
                               # マージン。これを超える推定は較正外/誤検出の疑いが
                               # 強く、confident=False にして移動に使わせない)


@dataclass(frozen=True)
class ForwardOffset:
    """前後位置の推定(壁上面位置補正の位置成分)。

    offset_mm > 0: 機体がマス中心(壁90mm)より前=壁に近い側にいる。中心へ戻すには
    offset_mm だけ後退する。< 0 は前進で中心へ。
    """
    offset_mm: float
    row_at_center: float
    residual_px: float
    confident: bool


def forward_offset_from_row(row_at_center: float) -> float:
    """赤帯 row_at_center[px] から前後オフセット[mm]を返す(治具検証済み定数)。

    row は画面下ほど大=壁が近い。90mm(マス中心)からの前後ずれ[mm]を返す(正=中心より
    前=壁に近い)。距離認識モデル(camera_model、治具較正の非線形)を使う。純関数。
    """
    return camera_model.forward_offset_mm(row_at_center)


def forward_offset_from_image(img: np.ndarray, *, crop_frac: float = 0.3) -> Optional[ForwardOffset]:
    """1枚のRGB画像から前後オフセットを推定する純関数(ハード非依存、テスト可能)。

    中央 crop_frac 幅クロップ→赤帯上端エッジ→水平中心での row_at_center→mm換算。
    赤帯を検出できなければ None。confident は残差とオフセット範囲のゲート。
    crop_frac は治具較正(CAMERA_ROW_AT_90MM)と同じ 0.3 を既定にすること
    (row_at_center は水平中心の行なのでクロップ幅にほぼ不変だが、較正と揃える)。
    """
    h, w, _ = img.shape
    half = max(0.05, min(0.5, crop_frac / 2.0))
    lo = int(round(w * (0.5 - half)))
    hi = int(round(w * (0.5 + half)))
    crop = np.ascontiguousarray(img[:, lo:hi, :])
    e = detect_red_band_bottom_edge(crop)  # 位置成分は下端エッジ(背景汚染に強い)
    if e is None:
        return None
    cw = crop.shape[1]
    # row を較正基準(CALIB_HEIGHT)換算へスケール(撮影が小さくても較正定数そのまま)。
    row_c = (e.slope * (cw / 2) + e.intercept) * (CALIB_HEIGHT / h)
    offset = forward_offset_from_row(row_c)
    # 較正範囲(75〜115mm)外はクランプされるので、生rowで範囲判定する。
    confident = (e.residual_std < FORWARD_OFFSET_MAX_RES
                 and camera_model.is_row_in_range(row_c))
    return ForwardOffset(offset_mm=offset, row_at_center=row_c,
                         residual_px=e.residual_std, confident=confident)


# --- 前壁への接近+中心化(壁上面位置補正の位置成分、2026-08-04実走検証) ---
# row_at_center→距離[mm]の線形較正(CAMERA_ROW_PX_PER_MM)は90mm付近でしか
# 有効でない(遠近法で遠距離ほどrowが距離に鈍感、実測 遠0.97px/mm→近7.8px/mm)。
# よって接近は「row(距離に単調)」を信号に近距離域(row≈690=90mm)へ寄せ、近距離
# だけmm較正で微調整する。衝突ガードもrow(信頼できる)で行う。
# 下端エッジ較正(row@90mm=841.5, 7.647px/mm)での距離しきい値。
ROW_NEAR_STOP = 800.0    # rowがこれ以上で近距離域(≈95mm)に到達→接近停止
ROW_TOO_CLOSE = 880.0    # rowがこれ超で近すぎ(≈<85mm)→後退で戻す
APPROACH_TOTAL_CAP_MM = 240.0  # 接近の総前進上限(暴走バックストップ)
CENTER_TOL_MM = 4.0      # |offset|がこれ以下で中心とみなす
# 到達時に壁へ寄りすぎ(高速移動のオーバーシュート等)て赤エッジが枠外/未検出の
# とき、既知の壁がある前提なら少し後退して視野に入れてから中心化する。
BACKOFF_STEP_MM = 25.0
BACKOFF_CAP_MM = 90.0


def approach_step_mm(row: float) -> float:
    """rowに応じた接近ステップ[mm](純関数)。遠い(row小)ほど大きく、近い
    (row大=急変域)ほど小さく刻んで、近距離での行き過ぎを防ぐ。しきい値は下端
    エッジ較正(row@90mm=841.5, 7.647px/mm)基準: row360≈153mm/575≈125mm/710≈107mm。"""
    if row < 360.0:
        return 30.0
    if row < 575.0:
        return 18.0
    if row < 710.0:
        return 10.0
    return 6.0


def measure_front_row(cam: OnboardCamera, *, crop_frac: float = 0.3,
                      n: int = 5) -> tuple[Optional[float], Optional[float]]:
    """前壁赤帯の row_at_center と残差の中央値(検出フレームのみ)。撮影のみ。"""
    import time as time_module
    t_start = time_module.time()
    rows: list[float] = []
    ress: list[float] = []
    for _ in range(n):
        est = forward_offset_from_image(cam.capture(), crop_frac=crop_frac)
        if est is not None:
            rows.append(est.row_at_center)
            ress.append(est.residual_px)
        time_module.sleep(0.04)
    elapsed = time_module.time() - t_start
    if not rows:
        print(f"measure_front_row perf: {n}frames={elapsed:.3f}s clean=0/{n}")
        return None, None
    row_med = float(np.median(rows))
    res_med = float(np.median(ress))
    print(f"measure_front_row perf: {n}frames={elapsed:.3f}s clean={len(rows)}/{n} row={row_med:.0f}")
    return row_med, res_med


def _jog(link, cmd: str, *, timeout_s: float = 9.0) -> bool:
    """JOG系コマンドを送り DONE を待つ(JOGだけは到達でDONEを返す)。"""
    print(f"jog send: {cmd}")
    t_wait = time.perf_counter()
    link.trace = []
    link.send(cmd)
    done = link.wait_for("DONE", timeout_s=timeout_s) is not None
    speeds = [round(float(p.split(",")[3]) / 2) for p in link.trace]  # 機体前後[mm/s]
    link.trace = None
    print(
        f"jog result: {cmd} -> {'DONE' if done else 'TIMEOUT'} "
        f"wait={time.perf_counter()-t_wait:.3f}s timeout={timeout_s:.1f}s 速度={speeds}"
    )
    return done


class WallMeasure(NamedTuple):
    dist_mm: float       # 壁までの距離[mm](距離認識モデル)
    yaw_deg: float       # 相対ヨー[deg](正=機体が左/CCW)
    offset_mm: float     # マス中心(90mm)からの前後ずれ(正=中心より前=壁に近い)
    row_calib: float     # 較正基準高さへ換算した row(範囲外判定の生値)
    res_px: float        # 下端エッジフィット残差の中央値
    n_clean: int         # 清浄フレーム数
    ok: bool             # 較正範囲内かつ清浄(移動に使ってよいか)


def measure_wall(cam: OnboardCamera, *, crop_frac: float = 0.3, n: int = 4,
                 res_max: float = FORWARD_OFFSET_MAX_RES) -> Optional[WallMeasure]:
    """下端エッジを撮り、距離認識モデルで (距離, ヨー) を同時に求める(撮影のみ)。

    1枚の検出から row と slope を得て camera_model.estimate へ渡す。距離依存の
    gain/straight を使うので 90mm 以外でも正確。res<res_max の清浄フレームだけを
    n枚から中央値化(信頼性のためフレーム数は減らさない)。検出不能なら None。
    ok は「清浄 かつ 較正範囲(75〜115mm)内」= 一発補正に使ってよいか。
    """
    import time as time_module
    dists: list[float] = []
    yaws: list[float] = []
    ress: list[float] = []
    rows: list[float] = []
    t_total = time_module.perf_counter()
    cap_total = 0.0
    detect_total = 0.0
    estimate_total = 0.0
    for i in range(n):
        t_cap = time_module.perf_counter()
        img = cam.capture(fresh=(i == 0))  # 最初の1枚で動作中の露光を捨てる
        dt_cap = time_module.perf_counter() - t_cap
        cap_total += dt_cap

        t_detect = time_module.perf_counter()
        h, w, _ = img.shape
        half = max(0.05, min(0.5, crop_frac / 2.0))
        lo = int(round(w * (0.5 - half))); hi = int(round(w * (0.5 + half)))
        crop = np.ascontiguousarray(img[:, lo:hi, :])
        e = detect_red_band_bottom_edge(crop)
        dt_detect = time_module.perf_counter() - t_detect
        detect_total += dt_detect

        dt_est = 0.0
        if e is not None and e.residual_std < res_max:
            t_est = time_module.perf_counter()
            cw = crop.shape[1]
            row_calib = (e.slope * (cw / 2) + e.intercept) * (CALIB_HEIGHT / h)
            slope_deg = math.degrees(math.atan(e.slope))
            d, y = camera_model.estimate(row_calib, slope_deg)
            dt_est = time_module.perf_counter() - t_est
            estimate_total += dt_est
            dists.append(d); yaws.append(y); ress.append(e.residual_std)
            rows.append(row_calib)
        print(
            f"measure_wall frame[{i+1}/{n}] cap={dt_cap*1000:.1f}ms detect={dt_detect*1000:.1f}ms "
            f"est={dt_est*1000:.1f}ms "
            f"accepted={e is not None and e.residual_std < res_max}"
        )
    elapsed_total = time_module.perf_counter() - t_total
    if not dists:
        print(
            f"measure_wall perf: {n}frames total={elapsed_total:.3f}s "
            f"cap={cap_total:.3f}s detect={detect_total:.3f}s est={estimate_total:.3f}s "
            f"clean=0/{n}"
        )
        return None
    dist = float(np.median(dists)); yaw = float(np.median(yaws))
    res = float(np.median(ress)); row_med = float(np.median(rows))
    # 較正範囲外(近すぎ/遠すぎ)はクランプ後距離では検出できないので生rowで判定。
    ok = camera_model.is_row_in_range(row_med) and len(dists) >= (n + 1) // 2
    print(
        f"measure_wall perf: {n}frames total={elapsed_total:.3f}s cap={cap_total:.3f}s "
        f"detect={detect_total:.3f}s est={estimate_total:.3f}s "
        f"clean={len(dists)}/{n} dist={dist:.0f}mm yaw={yaw:+.1f}deg ok={ok}"
    )
    return WallMeasure(dist_mm=dist, yaw_deg=yaw,
                       offset_mm=camera_model.CELL_CENTER_MM - dist,
                       row_calib=row_med,
                       res_px=res, n_clean=len(dists), ok=ok)


def measure_wall_yaw(cam: OnboardCamera, *, crop_frac: float = 0.3,
                     n: int = 6) -> tuple[Optional[float], Optional[float]]:
    """後方互換: 距離認識モデルで求めた (ヨー[deg], 残差) を返す。"""
    m = measure_wall(cam, crop_frac=crop_frac, n=n)
    if m is None:
        return None, None
    return m.yaw_deg, m.res_px


def center_on_front_wall(link, cam: OnboardCamera, *,
                         res_max: float = FORWARD_OFFSET_MAX_RES,
                         crop_frac: float = 0.3,
                         expect_wall: bool = True) -> Optional[ForwardOffset]:
    """前壁に対しマス中心(壁90mm)へ寄せる(壁上面位置補正の位置成分)。

    2段階: (1)row駆動の接近でrowをROW_NEAR_STOP(≈95mm)まで前進、(2)近距離域で
    mm較正を使い JOGFWD/JOGBACK で offset→0 に微調整。前壁が近距離域より遠くても
    近距離まで安全に寄せられる。汚染(res>res_max)・検出不能・総前進上限で安全中断。
    ⚠️ 呼ぶ前に前壁へ概ね正対していること(必要なら reanchor_heading/relock で先に
    正対)。低速JOGはヨーを保持するので接近中に横へ逸れにくいが、初期のヨーずれは
    そのまま横位置ずれになる。戻り値は最終の前後オフセット推定(Noneは失敗)。
    """
    import time as time_module
    t_total = time_module.time()
    # (1) row駆動の接近
    total_fwd = 0.0
    back_off_total = 0.0
    t_phase1 = time_module.time()
    n_approach_steps = 0
    for _ in range(40):
        row, res = measure_front_row(cam, crop_frac=crop_frac, n=5)
        if row is None or res is None or res > res_max:
            # 未検出/汚染。既知の壁がある前提(expect_wall)なら、壁へ寄りすぎて枠外に
            # なっている可能性があるので少し後退して視野に入れてから再測定する。
            # 上限まで後退しても駄目なら本当に壁が無い/掴めないとして中断。
            if expect_wall and back_off_total < BACKOFF_CAP_MM:
                _jog(link, f"JOGBACK,{BACKOFF_STEP_MM:.1f}")
                back_off_total += BACKOFF_STEP_MM
                time_module.sleep(0.15)
                continue
            print(f"center_on_front_wall perf: phase1(row approach)={time_module.time()-t_phase1:.3f}s "
                  f"steps={n_approach_steps} total_mm={total_fwd:.0f}")
            return None
        if row > ROW_TOO_CLOSE:
            back = (row - CAMERA_ROW_AT_90MM) / CAMERA_ROW_PX_PER_MM
            _jog(link, f"JOGBACK,{max(2.0, back):.1f}")
            continue
        if row >= ROW_NEAR_STOP:
            break  # 近距離域に到達
        step = approach_step_mm(row)
        if total_fwd + step > APPROACH_TOTAL_CAP_MM:
            break  # 総前進上限(バックストップ)
        total_fwd += step
        n_approach_steps += 1
        _jog(link, f"JOGFWD,{step:.1f}")
        time_module.sleep(0.2)
    print(f"center_on_front_wall perf: phase1(row approach)={time_module.time()-t_phase1:.3f}s "
          f"steps={n_approach_steps} total_mm={total_fwd:.0f}")

    # (2) 近距離域での mm 微調整
    t_phase2 = time_module.time()
    last: Optional[ForwardOffset] = None
    n_tune_steps = 0
    for _ in range(6):
        row, res = measure_front_row(cam, crop_frac=crop_frac, n=6)
        if row is None or res is None or res > res_max:
            print(f"center_on_front_wall perf: phase2(mm tune)={time_module.time()-t_phase2:.3f}s "
                  f"steps={n_tune_steps} total={time_module.time()-t_total:.3f}s")
            return last
        off = forward_offset_from_row(row)
        last = ForwardOffset(offset_mm=off, row_at_center=row,
                             residual_px=res, confident=abs(off) <= FORWARD_OFFSET_MAX_MM)
        if abs(off) <= CENTER_TOL_MM:
            print(f"center_on_front_wall perf: phase2(mm tune)={time_module.time()-t_phase2:.3f}s "
                  f"steps={n_tune_steps} total={time_module.time()-t_total:.3f}s -> centered")
            return last
        move = max(-15.0, min(15.0, -off))  # +前進/-後退、1回15mm上限
        if move > 0:
            _jog(link, f"JOGFWD,{move:.1f}")
        else:
            _jog(link, f"JOGBACK,{-move:.1f}")
        n_tune_steps += 1
        time.sleep(0.2)
    print(f"center_on_front_wall perf: phase2(mm tune)={time_module.time()-t_phase2:.3f}s "
          f"steps={n_tune_steps} total={time_module.time()-t_total:.3f}s -> limit reached")
    return last


def estimate_forward_offset(cam: OnboardCamera, *, crop_frac: float = 0.3,
                            n: int = 5) -> Optional[ForwardOffset]:
    """搭載カメラで前後オフセットを推定(撮影のみ=移動しない=安全)。

    n フレーム撮り、検出できた row_at_center の中央値で頑健化する。清浄フィット
    (res<FORWARD_OFFSET_MAX_RES)が過半数に満たない、または offset が範囲外なら
    confident=False(=中心化の移動に使ってはいけない)。実際の前後移動は呼び出し側
    (監督下)が行う。ここは絶対基準の測定のみを担う。
    """
    rows: list[float] = []
    ress: list[float] = []
    for _ in range(n):
        est = forward_offset_from_image(cam.capture(), crop_frac=crop_frac)
        if est is not None:
            rows.append(est.row_at_center)
            ress.append(est.residual_px)
        time.sleep(0.05)
    if not rows:
        return None
    row_med = float(np.median(rows))
    res_med = float(np.median(ress))
    offset = forward_offset_from_row(row_med)
    clean = sum(1 for r in ress if r < FORWARD_OFFSET_MAX_RES)
    confident = (res_med < FORWARD_OFFSET_MAX_RES
                 and abs(offset) <= FORWARD_OFFSET_MAX_MM
                 and clean >= (n + 1) // 2)
    return ForwardOffset(offset_mm=offset, row_at_center=row_med,
                         residual_px=res_med, confident=confident)


# 方位規約(超信地旋回・SANG用、deg): 北=0, 西=+90(+CCW=TURN正), 東=-90, 南=±180。
HEADING_NORTH = 0.0
HEADING_WEST = 90.0
HEADING_EAST = -90.0
HEADING_SOUTH = 180.0

# --- カメラによる近距離前壁検出(前壁センサの非単調特性を回避、2026-08-03) ---
# 前壁センサ(lf)は近すぎると値が下がり「近い壁」と「開放」を区別できない
# (ユーザー指摘、CLAUDE.md参照)。代わりにカメラの赤帯上端で判定する。
# 実測(マス中心): 壁@90mm=clean(res<2)6/6・row_at_center≈667、開放=clean0/6
# (res≈50の不良フィット)・row≈241。row_at_center は画面下ほど大=壁が近い。
FRONT_WALL_MAX_RES = 2.0     # これ未満の清浄フィットのみ採用
FRONT_WALL_ROW_MIN = 450     # row_at_center がこれ以上(画面下=近)なら90mm前壁
FRONT_WALL_LF = 300          # (参考)lf しきい値。マス中心限定でしか信頼できない


def front_wall_by_camera(cam: OnboardCamera, *, crop_frac: float = 0.5,
                         n: int = 5) -> bool:
    """カメラで 90mm 前壁の有無を返す(前壁センサの近すぎ低値問題を回避)。

    清浄フィット(res<FRONT_WALL_MAX_RES)かつ row_at_center>FRONT_WALL_ROW_MIN
    (画面下=近い)なフレームが過半数なら壁ありとみなす。row_at_center は
    中央クロップの水平中心での赤帯上端行で、クロップ幅に依らず画像中心の行を指す。
    """
    votes = 0
    for _ in range(n):
        img = cam.capture()
        h, w, _ = img.shape
        half = max(0.05, min(0.5, crop_frac / 2.0))
        lo = int(round(w * (0.5 - half)))
        hi = int(round(w * (0.5 + half)))
        crop = np.ascontiguousarray(img[:, lo:hi, :])
        cw = crop.shape[1]
        e = detect_red_band_top_edge(crop)
        if e is not None and e.residual_std < FRONT_WALL_MAX_RES:
            row_c = e.slope * (cw / 2) + e.intercept
            if row_c > FRONT_WALL_ROW_MIN:
                votes += 1
        time.sleep(0.05)
    return votes >= (n + 1) // 2


# 正味の物理回転量[deg]の累積(RANG/SANGでodo_angがリセットされても物理回転は
# 追える)。電源ケーブルのよじれ対策(2026-08-03、ユーザー指摘): 同方向に偏って
# 旋回するとケーブルがよじれるので、これを見て左右バランスよく回す/ほどく。
_net_phys_deg = 0.0


def net_rotation_deg() -> float:
    """セッション中の正味物理回転量[deg]。+ = CCW偏り。"""
    return _net_phys_deg


def reset_net_rotation() -> None:
    global _net_phys_deg
    _net_phys_deg = 0.0


# mob の旋回プロファイル(pivot_accel / pivot_max_radps)。待ち始めの目安にだけ使う。
_TURN_ACCEL = 20.0
_TURN_MAX_RADPS = 6.24
_STILL_RATE_RADPS = math.radians(3.0)
_STILL_TIME_S = 0.08


def turn_profile_s(delta_rad: float) -> float:
    """TURN の目標角が delta_rad に届くまでの時間[s](台形プロファイル、純関数)。"""
    a = abs(delta_rad)
    if a < _TURN_MAX_RADPS ** 2 / _TURN_ACCEL:
        return 2.0 * math.sqrt(a / _TURN_ACCEL)
    return a / _TURN_MAX_RADPS + _TURN_MAX_RADPS / _TURN_ACCEL


def _wait_turn_settled(link, delta_rad: float, max_s: float) -> bool:
    """旋回が終わり、角速度が小さいまま続くまで待つ。max_s で打ち切る。

    TURN は完了を通知しない。JOGTURN の DONE は90°旋回後に残る約2°の誤差で
    返らないことがある(2026-12-26 実測)ので、ジャイロで停止を確かめる。
    """
    start = time.perf_counter()
    time.sleep(min(turn_profile_s(delta_rad), max_s))
    still_since = None
    while time.perf_counter() - start < max_s:
        s = link.read_sen(timeout_s=0.1)
        now = time.perf_counter()
        if s is None or abs(s["gyro_z"]) > _STILL_RATE_RADPS:
            still_since = None
        elif still_since is None:
            still_since = now
        elif now - still_since >= _STILL_TIME_S:
            return True
        time.sleep(0.01)
    return False


def _hold_turn(link, delta_rad: float, *, settle_s: float = 0.8) -> None:
    """相対 delta_rad だけ TURN し、止まるまで待つ。stop() は呼ばず保持継続(drift防止)。

    settle_s は停止を確認できないときの待ち時間の上限を決める。
    """
    global _net_phys_deg
    if abs(delta_rad) < 1e-4:
        return
    max_wait = settle_s + abs(delta_rad) / 2.5
    t_turn = time.perf_counter()
    link.send(f"TURN,{delta_rad:.5f}")
    settled = _wait_turn_settled(link, delta_rad, max_wait)
    _net_phys_deg += math.degrees(delta_rad)
    print(
        f"hold_turn perf: delta={math.degrees(delta_rad):+.2f}deg "
        f"max_wait={max_wait:.3f}s settled={settled} actual={time.perf_counter()-t_turn:.3f}s "
        f"net_phys={_net_phys_deg:+.2f}deg"
    )


def _read_ang_deg(link):
    for _ in range(8):
        s = link.read_sen()
        if s:
            return math.degrees(s["odo_ang"])
        time.sleep(0.02)
    return None


def turn_to(link, target_deg: float, *, tol: float = 1.0, tries: int = 4) -> Optional[float]:
    """超信地旋回で odo_ang を target_deg[deg] へ合わせる(hold継続)。

    ケーブルよじれ対策: 最短方向(err)と逆回り(alt=err∓360)がほぼ同じ手数のとき
    (=|err|が180付近で曖昧なとき)は、正味回転(_net_phys_deg)を0へ近づける向きを
    選ぶ。明確に短い旋回では最短を使う(無駄な大回転を避ける)。
    """
    t_total = time.perf_counter()
    for i in range(tries):
        t_try = time.perf_counter()
        cur = _read_ang_deg(link)
        if cur is None:
            print(f"turn_to perf: target={target_deg:+.2f} try={i+1}/{tries} read_ang=None")
            continue
        err = target_deg - cur
        while err > 180.0:
            err -= 360.0
        while err < -180.0:
            err += 360.0
        if abs(err) <= tol:
            print(
                f"turn_to perf: target={target_deg:+.2f} try={i+1}/{tries} cur={cur:+.2f} "
                f"err={err:+.2f} tol={tol:.2f} -> reached in {time.perf_counter()-t_try:.3f}s "
                f"total={time.perf_counter()-t_total:.3f}s"
            )
            return cur
        # 逆回り候補(|alt| = 360-|err|)。ほぼ同手数(|err|が150°超)かつよじれを
        # 減らすなら逆回りを選ぶ。
        alt = err - 360.0 if err > 0 else err + 360.0
        delta = err
        if abs(err) > 150.0 and abs(_net_phys_deg + alt) < abs(_net_phys_deg + err):
            delta = alt
        print(
            f"turn_to perf: target={target_deg:+.2f} try={i+1}/{tries} cur={cur:+.2f} "
            f"err={err:+.2f} alt={alt:+.2f} chosen={delta:+.2f}"
        )
        _hold_turn(link, math.radians(delta), settle_s=0.6)
        print(
            f"turn_to perf: target={target_deg:+.2f} try={i+1}/{tries} "
            f"try_total={time.perf_counter()-t_try:.3f}s"
        )
    last = _read_ang_deg(link)
    print(
        f"turn_to perf: target={target_deg:+.2f} exhausted tries={tries} "
        f"last={last} total={time.perf_counter()-t_total:.3f}s"
    )
    return last


def unwind_cable(link, *, max_deg: float = 200.0) -> float:
    """電源ケーブルのよじれをほどく: 正味物理回転(_net_phys_deg)を打ち消す向きへ
    超信地旋回する。大回転は壁と干渉し危険なので max_deg でクランプ(必要なら
    複数回呼ぶ)。呼び出し後は heading が変わるので B(reanchor)で貼り直すこと。
    戻り値: 残りの正味回転[deg]。"""
    if abs(_net_phys_deg) < 5.0:
        return _net_phys_deg
    d = max(-max_deg, min(max_deg, -_net_phys_deg))
    _hold_turn(link, math.radians(d))
    link.stop()
    return _net_phys_deg


def reanchor_heading(link, cam: OnboardCamera, target_heading_deg: float) -> bool:
    """B: カメラで壁に正対してヨーを較正し、heading を絶対方位へ貼り直す。

    target_heading_deg は「その壁に正対したときの真の方位」(北=0/西=+90/東=-90/
    南=±180)。既知マスの既知の壁を選んで呼ぶ。手順:
      1. その方位へ超信地旋回で大まかに向く(gyroはドリフトしていてOK)
      2. align_to_wall(半セル, crop0.3)で壁に正確に正対(角度成分の壁上面位置補正)
      3. is_confident でなければ諦める(汚染/壁掴めず)
      4. stop→SANG で odo_ang を target_heading_deg に上書き(=絶対基準に貼り直す)
    停止中はジャイロ積分が凍結される(FW側)ので、この基準は静止中ドリフトしない。
    成功で True。
    """
    turn_to(link, target_heading_deg)
    time.sleep(0.2)
    est = align_to_wall(
        link, cam, iterations=5, deadband_deg=0.8, max_step_deg=15,
        set_reference=False, stop_at_end=True, check_dist=False,
        slope_gain=SLOPE_DEG_PER_YAW_DEG_HALFCELL_BOTTOM,
        straight_slope=STRAIGHT_SLOPE_DEG_HALFCELL_BOTTOM, crop_frac=0.3,
        detector=detect_red_band_bottom_edge,
    )
    if est is None or not is_confident(est, check_dist=False):
        return False
    link.stop()
    time.sleep(0.2)
    link.send(f"SANG,{math.radians(target_heading_deg):.5f}")
    link.wait_for("DONE", timeout_s=1.0)
    return True


def relock_heading(
    link,
    cam: OnboardCamera,
    face_steps: int,
    *,
    iterations: int = 5,
    deadband_deg: float = 0.8,
) -> Optional[PoseEstimate]:
    """face_steps だけ回って壁に正対→カメラでヨー補正→元の向きへ戻す。

    face_steps: +1=右90°(CW), -1=左90°(CCW), ±2=180°。0 なら今の前壁で補正。
    戻り値は align_to_wall の推定(ログ用、補正できなければ None 相当)。

    手順:
      1. face_steps ぶん hold 旋回して壁に正対
      2. align_to_wall(半セル較正, set_reference=True): ヨーを詰めて
         内部で stop→SANG,0(=正対を角度0基準に)
      3. -face_steps ぶん hold 旋回して元の向きへ戻す
      4. stop→RANG で gyro を「元の向き=迷路軸」に0基準化
    正味: gyro を壁基準で再ロックし、機体を迷路軸へ物理的に揃え直す。
    """
    turn = -face_steps * (math.pi / 2.0)  # +1(右/CW) = 負のrad
    _hold_turn(link, turn)
    time.sleep(0.2)

    est = align_to_wall(
        link, cam,
        iterations=iterations, deadband_deg=deadband_deg, max_step_deg=15,
        set_reference=True, check_dist=False,
        slope_gain=SLOPE_DEG_PER_YAW_DEG_HALFCELL_BOTTOM,
        straight_slope=STRAIGHT_SLOPE_DEG_HALFCELL_BOTTOM,
        crop_frac=0.3,  # 側壁正対時の隣壁混入を減らす(清浄な角度範囲を広げる)
        detector=detect_red_band_bottom_edge,
    )
    # align_to_wall は set_reference=True 時に内部で stop→SANG,0 済み。
    # ここから元の向きへ戻す(逆回転)。
    _hold_turn(link, -turn)
    link.stop()
    time.sleep(0.2)
    link.send("RANG")
    link.wait_for("DONE", timeout_s=2.0)
    return est


def choose_face_steps(front: bool, left: bool, right: bool) -> Optional[int]:
    """再ロックに使う壁を選び face_steps を返す。壁が無ければ None。

    前壁があれば旋回不要(0)。無ければ側壁(右優先=CW側は汚染しやすいので
    実際は呼び出し側が向きに応じて選ぶ余地あり。ここでは単純に前>右>左)。
    """
    if front:
        return 0
    if right:
        return 1   # 右90°で右壁を正面に
    if left:
        return -1  # 左90°で左壁を正面に
    return None
