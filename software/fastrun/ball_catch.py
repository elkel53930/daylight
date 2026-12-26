"""ball_catch.py — 搭載カメラでボールに寄り、吸引でキャッチし、発射する(2026-12-26)。

カメラはアームのサーボに載っているため、アームを動かすとカメラの向きも変わる。
ボールや壁を見るのは必ずアーム0度のときだけにする。

リロードサーボ(mob の SRV)は発射用のバネを扱う:
    0 = 初期位置(バネを緩める) / 140 = バネを引いて待機 / 180 = 発射
0 → 140 → 180 の順で使い、キャッチに失敗したら 0 へ戻して緩める。
"""
from __future__ import annotations

import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "vision"))

import recenter
from mission import MissionError

LOG_DIR = Path(__file__).resolve().parent / "logs"
ARM_HOME_DEG = 0.0
ARM_CATCH_DEG = 103.0
SRV_HOME, SRV_READY, SRV_FIRE = 0, 140, 180

# 吸引ファンの Duty は必ず50%未満(ユーザー指示)。127/255 = 49.8% が上限。
FAN_BYTE_MAX = 127
FAN_BYTE = 115  # 45%

# ボールセンサ: 未保持で約20〜40、吸着・保持で約190〜209(2026-12-26 実測)。
BALL_HELD = 100

# 搭載カメラ(768x432)での目標。直径251pxでキャッチ成功、248pxで失敗(2026-12-26)。
IMG_CENTER_X = 384.0
# 滑らかなJOG(FW 0.5.7)での実測6回から求めた値。距離[mm] = DIST_K / 直径[px]。
DIST_K = 23300.0
FOCAL_PX = DIST_K / 70.0   # 直径70mmのボール
CAM_AHEAD_MM = 70.0        # カメラは旋回中心より前にある(旋回量と見え方の変化から)
SHORT_MM = 8.0             # 長く進むときは、ボールを押さないよう手前で一度止めて測り直す
TARGET_DIA_PX = 254.0
DIA_TOL_PX = 4.0
CENTER_TOL_PX = 6.0
MAX_STEPS = 12
MAX_TURN_DEG = 60.0     # 隣のマスのボールなら、この範囲に必ず入る
MAX_FORWARD_MM = 130.0  # 隣のマスの奥の境目(マス中心から270mm)のボールで約110mm進む
MAX_BACK_MM = 40.0


@dataclass(frozen=True)
class BallView:
    x_px: float
    dia_px: float

    @property
    def distance_mm(self) -> float:
        """カメラからボール中心までの距離。"""
        return DIST_K / self.dia_px

    @property
    def turn_deg(self) -> float:
        """ボールを正面に入れるための旋回量[deg](正=左/CCW)。"""
        left = -(self.x_px - IMG_CENTER_X) / FOCAL_PX * self.distance_mm
        return math.degrees(math.atan2(left, self.distance_mm + CAM_AHEAD_MM))


TARGET_DISTANCE_MM = DIST_K / TARGET_DIA_PX


def next_move(v: BallView) -> Optional[Tuple[str, float]]:
    """次に行う位置調整 ("turn", deg) / ("jog", mm)。合っていれば None(純関数)。"""
    if abs(v.x_px - IMG_CENTER_X) > CENTER_TOL_PX:
        return "turn", v.turn_deg
    if abs(v.dia_px - TARGET_DIA_PX) > DIA_TOL_PX:
        mm = v.distance_mm - TARGET_DISTANCE_MM
        if mm > 30.0:
            mm -= SHORT_MM
        return "jog", math.copysign(max(2.0, abs(mm)), mm)
    return None


def look_ball(cam, n: int = 3) -> Optional[BallView]:
    """ボールの見え方の中央値。過半数の画像で見つからなければ None。"""
    from ball import estimate_yellow_ball
    from color import DEFAULT_YELLOW
    seen = []
    for _ in range(n):
        r = estimate_yellow_ball(cam.capture(fresh=True)[:, :, ::-1].copy(), DEFAULT_YELLOW)
        if r is not None:
            seen.append((r.center_x, r.diameter))
    if len(seen) * 2 <= n:
        return None
    mid = len(seen) // 2
    return BallView(sorted(s[0] for s in seen)[mid], sorted(s[1] for s in seen)[mid])


class BallHandler:
    """アーム・ファン・リロードサーボと、キャッチのための細かい移動。"""

    def __init__(self, link, cam):
        self.link, self.cam = link, cam
        # 行った前後移動 (そのときの向き[deg], mm)。undo() でまとめて戻す。
        self._jogs: List[Tuple[float, float]] = []
        self._peak = 0  # 直前の吸引中のボールセンサ最大値

    # ----- 部品 -----

    def set_reload(self, deg: int) -> None:
        self.link.ser.reset_input_buffer()
        self.link.send(f"SRV,{deg}")
        if self.link.wait_for(f"#SRV angle={deg}", timeout_s=1.0) is None:
            raise MissionError(f"リロードサーボ {deg}度の応答がありません")

    def set_fan(self, value: int) -> None:
        self.link.send(f"FAN,{max(0, min(FAN_BYTE_MAX, int(value)))}")

    def _arm(self, deg: float, move_s: float) -> None:
        self.cam.arm.set_angle(deg, move_time_ms=int(move_s * 1000))
        time.sleep(move_s + 0.2)

    def ball_raw(self) -> int:
        """ボールセンサの中央値(3回)。読めなければ MissionError。"""
        vals = [s["ball_raw"] for s in (self.link.read_sen() for _ in range(3)) if s]
        if not vals:
            raise MissionError("ボールセンサを読めません")
        return sorted(vals)[len(vals) // 2]

    def holding(self) -> bool:
        return self.ball_raw() > BALL_HELD

    def _heading(self) -> float:
        deg = recenter._read_ang_deg(self.link)
        if deg is None:
            raise MissionError("向きを読めません")
        return deg

    def safe(self) -> None:
        """ファンを止め、バネを緩める(終了時・失敗時)。"""
        self.set_fan(0)
        self.link.send(f"SRV,{SRV_HOME}")

    # ----- 手順 -----

    def approach(self, facing_deg: float) -> bool:
        """手順6: ボールを正面・決まった距離に入れる。見つからなければ False。"""
        first = not self._jogs
        if first:
            recenter.turn_to(self.link, facing_deg)
            self.link.stop()
        for _ in range(MAX_STEPS):
            view = look_ball(self.cam)
            if view is None:
                print("[catch] ボールが見えません")
                return False
            move = next_move(view)
            print(f"[catch] x={view.x_px:.0f} 直径={view.dia_px:.0f}px → {move or '位置OK'}")
            if move is None:
                return True
            kind, amount = move
            heading = self._heading()
            if kind == "turn":
                off = (heading + amount - facing_deg + 180.0) % 360.0 - 180.0
                if abs(off) > MAX_TURN_DEG:
                    print(f"[catch] 旋回が大きすぎます({off:+.0f}deg)")
                    return False
                recenter._hold_turn(self.link, math.radians(amount), settle_s=0.6)
                self.link.stop()
                time.sleep(0.05)
            else:
                total = sum(mm for _, mm in self._jogs) + amount
                if not -MAX_BACK_MM <= total <= MAX_FORWARD_MM:
                    print(f"[catch] 前後移動が大きすぎます({total:+.0f}mm)")
                    return False
                self._jog(amount)
                self._jogs.append((heading, amount))
        print("[catch] 位置が合いません")
        return False

    def _jog(self, mm: float) -> None:
        ok = recenter._jog(self.link, f"{'JOGFWD' if mm > 0 else 'JOGBACK'},{abs(mm):.1f}")
        self.link.stop()
        if not ok:
            raise MissionError(f"前後移動 {mm:+.1f}mm が完了しません")

    def catch(self) -> bool:
        """手順7: バネを引き、アームを下ろして吸い、上げる。保持できたら True。"""
        self.set_reload(SRV_HOME)
        time.sleep(0.5)
        self.set_reload(SRV_READY)
        time.sleep(0.5)
        held = False
        try:
            self._arm(ARM_CATCH_DEG, 2.0)
            self.set_fan(FAN_BYTE)
            sucked = self._wait_sucked(3.0)
            if not sucked:
                self.set_fan(0)  # 半端に吸ったまま持ち上げて落とさない
            self._arm(ARM_HOME_DEG, 1.0)
            self.set_fan(0)
            time.sleep(0.5)
            held = sucked and self.holding()
        finally:
            if not held:
                self.safe()
        print(f"[catch] {'保持' if held else '失敗'}"
              f"(吸引中のボールセンサ最大 {self._peak}、判定は {BALL_HELD} 超)")
        if not held:
            self._save_view()
        return held

    def _save_view(self) -> None:
        """キャッチ失敗直後の見え方を残す(原因を調べるため)。試合は止めない。"""
        try:
            import cv2
            path = LOG_DIR / f"catch_fail_{time.strftime('%Y%m%d_%H%M%S')}.jpg"
            cv2.imwrite(str(path), self.cam.capture(fresh=True)[:, :, ::-1])
            print(f"[catch] 画像: {path}")
        except Exception as e:
            print(f"[catch] 画像を残せません: {e}")

    def _wait_sucked(self, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        streak = self._peak = 0
        while time.monotonic() < deadline:
            s = self.link.read_sen(timeout_s=0.2)
            if s:
                self._peak = max(self._peak, s["ball_raw"])
            streak = streak + 1 if s and s["ball_raw"] > BALL_HELD else 0
            if streak >= 3:
                return True
            time.sleep(0.02)
        return False

    def undo(self, facing_deg: float) -> None:
        """手順10: キャッチのための前後移動を打ち消してマス中心へ戻り、最初の向きを向く。

        行きの移動を合計し、まっすぐ1回で戻る(1つずつ逆にたどるのと同じ位置に着く)。
        """
        x = sum(mm * math.cos(math.radians(a)) for a, mm in self._jogs)
        y = sum(mm * math.sin(math.radians(a)) for a, mm in self._jogs)
        dist = math.hypot(x, y)
        if dist >= 1.0:
            recenter.turn_to(self.link, math.degrees(math.atan2(y, x)))
            self._jog(-dist)
        self._jogs.clear()
        recenter.turn_to(self.link, facing_deg)
        self.link.stop()

    def fire(self) -> bool:
        """手順13: 発射する。ボールを保持していなければ発射せず False。"""
        if not self.holding():
            print("[fire] ボールを保持していません。発射しません")
            self.safe()
            return False
        self.link.stop()
        try:
            self.set_reload(SRV_FIRE)
            time.sleep(0.5)
            left = self.holding()
        finally:
            self.link.send(f"SRV,{SRV_HOME}")
        if left:
            raise MissionError("発射後もボールが残っています")
        print("[fire] 発射しました")
        return True
