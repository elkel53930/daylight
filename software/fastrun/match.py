#!/usr/bin/env python3
"""match.py — RoboSweep の試合を最初から最後まで自動で行う(2026-12-26)。

手順(ユーザー指定):
  1-3. (0,7) 南向きで待機し、スタートゲートが消えたら開始。振動が収まるまで2秒待つ
  4.   Eiffel の壁情報を固定する
  5.   最寄りのボールの隣のマスまで走る
  6-9. カメラで位置を合わせてキャッチ。失敗したら位置合わせからやり直す(最大3回)
  10-13. 動いた分を戻し、recenter して、自陣の北端 (x,7) から北へ発射
  14-16. 次のボールへ。なければ、見つかって3秒間変わらなくなるまで待つ
止めるまで(Ctrl-C / SIGTERM)続ける。電池が減ったときと、手順9では自分で止まる。
経路は、検出した全てのボールのマスを避ける。

使い方:
    match.py --dry-run     # Eiffel の情報で、今ならどう動くかを表示(動かさない)
    match.py               # 本番。ゲート(前壁)がある状態で起動する
"""
from __future__ import annotations

import argparse
import fcntl
import signal
import sys
import time
import urllib.error
import urllib.request
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

import eiffel_client
from geometry import Direction
from goto_ball import Candidate, select_ball
from liner_center import available_faces
from liner_pose import LinerPose, direction_to_gyro_deg
from mission import (MissionError, _preload_camera, best_launch, compensate_lookahead,
                     load_config, plan_route)
from planner import PlannerConfig

Cell = Tuple[int, int]
Balls = Dict[Cell, float]  # マス → 黄色の割合

BATTERY_MIN_V = 6.7      # これを下回ったら止まって充電を待つ(ユーザー指定)
GATE_SETTLE_S = 2.0
GATE_MIN = 100           # 前壁センサがこれ以上ならゲートあり(正対で約650、斜めで217、なしで0〜2)
POST_TIMEOUT_S = 15.0
MAX_RETRY = 3            # 最初の1回を除くやり直し回数
IGNORE_S = 10.0          # 寄れなかったボールを、ほかに行けるボールがないとき無視し続ける時間
STABLE_S = 3.0           # 待機後、ボール情報がこの時間変わらなければ動く
MIN_FRAC = 0.07          # まとまりの最大値がこれ未満なら誤検出とみなす(境目のボールで0.098の実測あり)
MAX_CLUSTER = 4          # これより広がっていたらボールではない(手・機材など)


# ----- ボール情報の整理(純関数) -----

def clusters(balls: Balls) -> List[FrozenSet[Cell]]:
    """斜めも含めて隣り合う検出を1つにまとめる。境目のボールは複数マスに出るため。"""
    left, out = set(balls), []
    while left:
        group, todo = set(), [left.pop()]
        while todo:
            x, y = todo.pop()
            group.add((x, y))
            near = {c for c in left if abs(c[0] - x) <= 1 and abs(c[1] - y) <= 1}
            left -= near
            todo.extend(near)
        out.append(frozenset(group))
    return out


def real_balls(balls: Balls) -> List[FrozenSet[Cell]]:
    """ボールとして狙ってよいまとまり。"""
    return [c for c in clusters(balls)
            if len(c) <= MAX_CLUSTER and max(balls[b] for b in c) >= MIN_FRAC]


def brightest(cluster: Iterable[Cell], balls: Balls) -> Cell:
    return max(cluster, key=lambda c: (balls[c], c))


def same_layout(a: Sequence[Cell], b: Sequence[Cell]) -> bool:
    """ボールの数と位置が同じか。境目のボールは隣のマスへ揺れるので1マスまで許す。"""
    if len(a) != len(b):
        return False
    rest = list(b)
    for x, y in a:
        hit = next((c for c in rest if abs(c[0] - x) <= 1 and abs(c[1] - y) <= 1), None)
        if hit is None:
            return False
        rest.remove(hit)
    return True


def near(c: Cell, d: Cell) -> bool:
    return abs(c[0] - d[0]) <= 1 and abs(c[1] - d[1]) <= 1


# ----- 計画(純関数) -----

@dataclass(frozen=True)
class Leg:
    goal: Cell
    launch: Direction
    final: Direction
    segs: tuple        # 先読み補償済み。空なら移動しない


def plan_leg(snap, pose: LinerPose, goal: Cell, cfg: dict, avoid: Iterable[Cell]) -> Leg:
    """現在位置から goal までの1区間。走れない経路は MissionError。"""
    if goal == pose.cell:
        return Leg(goal, pose.heading, pose.heading, ())
    pcfg = PlannerConfig(straight_cruise_mmps=cfg["drive"]["straight_mmps"],
                         slalom_mmps=cfg["drive"]["slalom_mmps"])
    avoid = [c for c in avoid if c != pose.cell]
    try:
        launch, _ = best_launch(snap.wm.with_blocked(avoid), pose.cell, pose.heading,
                                goal, pcfg)
    except ValueError as e:
        raise MissionError(str(e)) from e
    segs, _, final = plan_route(snap, pose.cell, launch, goal, cfg, avoid)
    return Leg(goal, launch, final, tuple(compensate_lookahead(segs)))


def path_cells(snap, pose: LinerPose, goal: Cell, cfg: dict, avoid) -> int:
    pcfg = PlannerConfig(straight_cruise_mmps=cfg["drive"]["straight_mmps"],
                         slalom_mmps=cfg["drive"]["slalom_mmps"])
    wm = snap.wm.with_blocked([c for c in avoid if c != pose.cell])
    return len(best_launch(wm, pose.cell, pose.heading, goal, pcfg)[1])


def choose_ball(snap, balls: Balls, pose: LinerPose, cfg: dict,
                ignore: Set[Cell] = frozenset()) -> Optional[Tuple[Candidate, Leg]]:
    """最寄りの、隣まで走って行けるボール。無ければ None。

    1つのボールが複数マスに出ているときは、行けるマスのうち最も黄色いマスを狙う。
    """
    seen = {c: f for c, f in balls.items() if c != pose.cell}
    _, cands = select_ball(snap, sorted(seen), pose.cell, pose.heading, cfg)
    by_cell = {c.ball: c for c in cands}
    picks = []
    for group in real_balls(seen):
        reachable = [c for c in group if c in by_cell]
        if reachable and not group & ignore:
            picks.append(by_cell[brightest(reachable, seen)])
    for cand in sorted(picks):
        try:
            leg = plan_leg(snap, pose, cand.stop, cfg, seen)
            # 取った後に発射位置まで運べるか。別のボールにふさがれるなら、そちらが先。
            target = next(c for c in clusters(seen) if cand.ball in c)
            choose_fire_leg(snap, LinerPose(*cand.stop, Direction[cand.facing]), cfg,
                            set(seen) - target)
            return cand, leg
        except MissionError as e:
            print(f"[plan] ボール{cand.ball} は後回し: {e}")
    return None


def min_steps(wm, start: Cell) -> Dict[Cell, int]:
    """start から各マスへの最短手数(向きを考えない幅優先探索)。"""
    steps, todo = {start: 0}, [start]
    for c in todo:
        for d in Direction:
            n = (c[0] + d.delta[0], c[1] + d.delta[1])
            if n not in steps and wm.can_move(*c, d):
                steps[n] = steps[c] + 1
                todo.append(n)
    return steps


def choose_fire_leg(snap, pose: LinerPose, cfg: dict, avoid: Iterable[Cell]) -> Leg:
    """自陣の北端のうち最寄りのマスまでの区間。"""
    avoid = set(avoid) - {pose.cell}
    # 経路のマス数は、斜め移動も許した最短手数より小さくならない。手数の少ない順に調べ、
    # 残りがもう勝てないと分かった時点で決める(全マスの経路計算は数秒かかる)。
    steps = min_steps(snap.wm.with_blocked(avoid), pose.cell)
    goals = sorted((n, c) for c, n in steps.items() if c[1] == snap.rows - 1)
    options: List[Tuple[int, Cell]] = []
    while goals or options:
        if goals and (not options or goals[0][0] < min(options)[0]):
            _, goal = goals.pop(0)
            try:
                options.append((path_cells(snap, pose, goal, cfg, avoid) - 1, goal))
            except ValueError:
                pass
            continue
        best = min(options)
        options.remove(best)
        try:
            return plan_leg(snap, pose, best[1], cfg, avoid)
        except MissionError as e:
            print(f"[plan] 発射位置 {best[1]} へは走れません: {e}")
    raise MissionError("北端へ行ける経路がありません")


# ----- Eiffel -----

class Eiffel:
    """Eiffel 1号機。2号機は1号機の壁固定に自動で追従する。"""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        e = cfg["eiffel"]
        self._ready: Optional[Balls] = None  # lock() 中にまとめたボール情報
        self._base = f"http://{e['host']}:{e['port']}"

    def status(self) -> dict:
        e = self.cfg["eiffel"]
        return eiffel_client.fetch_status(e["host"], e["port"], e["timeout_s"])

    def _post(self, path: str) -> None:
        req = urllib.request.Request(self._base + path, data=b"", method="POST")
        try:
            # 固定の処理は status の取得より長くかかる(2秒では応答前に切れた)。
            with urllib.request.urlopen(req, timeout=POST_TIMEOUT_S) as r:
                r.read()
        except urllib.error.HTTPError as e:
            if e.code != 409:  # 409 = すでにその状態。応答だけ失われた後の再送で起きる
                raise eiffel_client.EiffelUnavailable(f"{path} に失敗: {e}") from e
        except OSError as e:
            raise eiffel_client.EiffelUnavailable(f"{path} に失敗: {e}") from e

    def snapshot(self, status: dict):
        return eiffel_client.snapshot_from_status(
            status, valid_policy=self.cfg["map_sync"]["valid_policy"])

    @staticmethod
    def balls(status: dict) -> Balls:
        d, _ = eiffel_client._map_dict_from_status(status)
        return {(int(b["col"]), int(b["row"])): float(b.get("yellow_frac", 0.0))
                for b in d.get("balls", [])}

    def updates(self, n: int, timeout_s: float = 8.0) -> List[dict]:
        """これから新しく更新される n 回分の状態。timeout で得られた分だけ返す。

        通信の失敗は timeout まで再試行する。
        """
        out: List[dict] = []
        last = None
        end = time.monotonic() + timeout_s
        while len(out) < n and time.monotonic() < end:
            try:
                s = self.status()
            except eiffel_client.EiffelUnavailable as e:
                print(f"[eiffel] {e}")
                time.sleep(0.3)
                continue
            if last is not None and s.get("last_update") != last:
                out.append(s)
            last = s.get("last_update")
            time.sleep(0.1)
        return out

    def observe(self) -> Balls:
        """新しい3回分のうち、過半数に出たボールだけを返す。"""
        ready, self._ready = self._ready, None
        if ready is not None:
            return ready
        frames = self.updates(3)
        if len(frames) < 2:
            raise eiffel_client.EiffelUnavailable("Eiffel の更新が止まっています")
        return self._majority(frames)

    def _majority(self, frames: List[dict]) -> Balls:
        seen: Counter = Counter()
        frac: Balls = {}
        for s in frames:
            for c, f in self.balls(s).items():
                seen[c] += 1
                frac[c] = max(frac.get(c, 0.0), f)
        return {c: frac[c] for c, k in seen.items() if k * 2 > len(frames)}

    def unlock(self) -> None:
        self._post("/walls/unlock")

    def lock(self, start: Optional[LinerPose]):
        """今の壁情報を固定し、その迷路を返す。できるまで繰り返す。

        start を渡すと、その正面(ゲートの場所)に壁が残っていれば固定し直す。

        固定の処理(約4秒)を待つ間に届いた状態からボール位置もまとめておき、
        直後の observe() がすぐ返せるようにする。
        """
        while True:
            try:
                frames: List[dict] = []
                with ThreadPoolExecutor(1) as pool:
                    job = pool.submit(self._post, "/walls/lock")
                    while not job.done():
                        frames += self.updates(1, timeout_s=1.5)
                    job.result()
                snap = None
                end = time.monotonic() + 4.0
                while snap is None and time.monotonic() < end:
                    try:
                        s = self.status()
                    except eiffel_client.EiffelUnavailable:
                        continue  # 固定は済んでいるので、つながるまで待つだけでよい
                    d, _ = eiffel_client._map_dict_from_status(s)
                    # 2号機の固定後の壁が全体図に入るまで待つ。
                    if (s.get("walls_locked") and not d.get("peer_stale")
                            and (d.get("peer_last_update") or "")
                            >= (s.get("walls_locked_at") or "")):
                        snap = self.snapshot(s)
                    else:
                        time.sleep(0.1)
                if snap is None:
                    print("[eiffel] 2号機の固定を確認できません。固定し直します")
                elif start and snap.wm.has_wall(*start.cell, start.heading):
                    print("[eiffel] スタートの前がまだ壁です。固定し直します")
                else:
                    print(f"[eiffel] 壁を固定しました({s.get('walls_locked_at')})"
                          f" 未検出マス={snap.undetected_cells}")
                    frames.append(s)
                    if len(frames) >= 3:
                        self._ready = self._majority(frames[-3:])
                    return snap
                self.unlock()
            except eiffel_client.EiffelUnavailable as e:
                print(f"[eiffel] {e}")
                time.sleep(0.5)


# ----- Liner の実機 -----

class Liner:
    """実機。試合の間、シリアルとカメラ(=アームの保持)を開いたままにする。"""

    def __init__(self, link, cam, cfg: dict):
        from ball_catch import BallHandler
        self.link, self.cam, self.cfg = link, cam, cfg
        self.hand = BallHandler(link, cam)

    def front(self) -> Optional[int]:
        s = self.link.read_sen()
        return None if s is None else s["lf"]

    def walls_led(self, on: bool) -> None:
        self.link.send(f"WALL,{int(on)}")

    def battery_v(self) -> Optional[float]:
        s = self.link.read_sen()
        return None if s is None else s["vbatt"]

    def beep(self) -> None:
        from notify import beep
        beep()

    def drive(self, snap, pose: LinerPose, leg: Leg) -> LinerPose:
        """手順5/11/12: recenter して走る。leg が空なら recenter だけ行う。"""
        from mission import drive_leg, recenter_before_drive
        camera = any(available_faces(snap.wm, *pose.cell))
        if not leg.segs:
            recenter_before_drive(self.link, self.cam, snap.wm, pose, leg.launch,
                                  camera=camera)
            return replace(pose, heading=leg.launch)
        r = drive_leg(self.link, self.cam, snap.wm, self.cfg, pose, leg.launch,
                      list(leg.segs), leg.goal,
                      camera_recenter=camera)
        if r.collision is not None or not r.reached:
            raise MissionError(f"走行に失敗しました(衝突={r.collision})。ログ: {r.log_path}")
        return LinerPose(*leg.goal, leg.final)

    def approach(self, facing: Direction) -> bool:
        return self.hand.approach(direction_to_gyro_deg(facing))

    def catch(self) -> bool:
        return self.hand.catch()

    def undo(self, facing: Direction) -> None:
        self.hand.undo(direction_to_gyro_deg(facing))

    def face(self, d: Direction) -> None:
        import recenter
        deg = direction_to_gyro_deg(d)
        got = recenter.turn_to(self.link, deg)
        self.link.stop()
        if got is None or abs((got - deg + 180.0) % 360.0 - 180.0) > 3.0:
            raise MissionError(f"{d.name}を向けません(ang={got})")

    def fire(self) -> bool:
        return self.hand.fire()

    def safe(self) -> None:
        self.link.send("")  # 送信の途中で中断されていても、次の停止命令を壊さない
        self.link.stop()
        self.hand.safe()
        self.walls_led(False)


# ----- 試合の進行 -----

class Match:
    def __init__(self, liner, eiffel, cfg: dict, start: LinerPose, *,
                 clock=time.monotonic, sleep=time.sleep):
        self.liner, self.eiffel, self.cfg = liner, eiffel, cfg
        self.pose = start
        self.clock, self.sleep = clock, sleep
        self.t0: Optional[float] = None
        self.snap = None
        self.ghosts: Set[Cell] = set()  # 行っても寄れなかった検出(しばらく無視)
        self.fired = 0
        self.failed = 0                 # 続けてキャッチに失敗した回数(選び直しても数え続ける)

    def check_battery(self) -> None:
        v = self.liner.battery_v()
        if v is not None and v < BATTERY_MIN_V:
            raise MissionError(f"電池が {v:.2f}V です。充電してください(発射 {self.fired}個)")

    def log(self, msg: str) -> None:
        t = "待機" if self.t0 is None else f"{self.clock() - self.t0:5.1f}s"
        print(f"[match {t}] {msg}", flush=True)

    # 手順1-3
    def wait_gate(self) -> None:
        """前壁センサでゲートの有無を見る。まずゲートがあることを確かめてから待つ。"""
        self.liner.walls_led(True)
        self.sleep(0.2)
        closed: List[int] = []
        told = False
        while len(closed) < 20:
            v = self.liner.front()
            if v is not None and v >= GATE_MIN:
                closed.append(v)
            elif v is not None:
                closed.clear()
                if not told:
                    self.log(f"ゲートが見えません(前壁センサ {v})。置かれるのを待ちます")
                    told = True
            self.sleep(0.05)
        base = sorted(closed)[len(closed) // 2]
        self.log(f"ゲートを確認(前壁センサ {base})。開くのを待っています")
        opened = 0
        while opened < 5:
            v = self.liner.front()
            if v is not None:
                opened = opened + 1 if v < base * 0.25 else 0
            self.sleep(0.02)
        self.t0 = self.clock()
        self.liner.walls_led(False)
        self.log("ゲートが開きました。競技開始")
        self.liner.beep()
        self.sleep(max(0.0, self.t0 + GATE_SETTLE_S - self.clock()))

    def observe(self) -> Balls:
        balls = {c: f for c, f in self.eiffel.observe().items()
                 if c != self.pose.cell}
        self.ghosts &= set(balls)  # 消えた誤検出は忘れる
        return balls

    # 手順15-16
    def wait_ball(self) -> Tuple[Balls, Candidate, Leg]:
        """行けるボールが現れ、情報が3秒間変わらなくなるまで待つ。"""
        self.log("ボールを待っています")
        layout: Optional[List[Cell]] = None
        since = 0.0
        while True:
            self.check_battery()
            balls = self.observe()
            now = self.clock()
            new = sorted(brightest(c, balls) for c in real_balls(balls))
            if layout is None or not same_layout(layout, new):
                layout, since = new, now
                continue
            if now - since < STABLE_S:
                continue
            picked = choose_ball(self.snap, balls, self.pose, self.cfg, self.ghosts)
            if picked:
                return (balls, *picked)
            if self.ghosts and now - since >= IGNORE_S:
                self.log("ほかに行けるボールがないので、寄れなかったボールを狙い直します")
                self.ghosts.clear()

    def plan_fire(self, others: Set[Cell], beside: Set[Cell]) -> Leg:
        """ボールを持って発射位置へ行く経路。ふさがれていれば空くまで待つ。

        others は回収前に見えた別のボール、beside は取ったボールと隣り合う検出。
        """
        told = False
        while True:
            try:
                others = {c for c in others if near(c, self.pose.cell)} | {
                    c for c in self.observe() if not near(c, self.pose.cell)}
            except eiffel_client.EiffelUnavailable as e:
                self.log(f"前のボール情報で走ります: {e}")
            # 隣り合う検出には別のボールが混じることがある。まずそのマスも避け、
            # 道がなければ(1個が境目に出ていただけとみて)通る。
            for avoid in (others | beside, others):
                try:
                    return choose_fire_leg(self.snap, self.pose, self.cfg, avoid)
                except MissionError:
                    pass
            if not told:
                self.log("発射位置への道がボールでふさがれています。空くのを待ちます")
                told = True
            self.check_battery()
            self.sleep(1.0)

    # 手順5-13
    def one_ball(self, balls: Balls, cand: Candidate, leg: Leg) -> bool:
        """1個を回収して発射する。手順9の「終了」にあたるときだけ False。"""
        facing = Direction[cand.facing]
        self.log(f"ボール{cand.ball} → 停止マス{cand.stop}({cand.n_cells}マス)")
        if leg.segs:
            self.pose = self.liner.drive(self.snap, self.pose, leg)
        held = False
        first = True
        while not held and self.failed <= MAX_RETRY:
            if not self.liner.approach(facing):
                if first:
                    self.log("ボールに寄れないので、この検出は無視します")
                    self.ghosts |= next(c for c in clusters(balls) if cand.ball in c)
                else:
                    self.log("ボールが届かない所へ動いたので、選び直します")
                self.liner.undo(facing)
                self.pose = replace(self.pose, heading=facing)
                return True
            first = False
            held = self.liner.catch()
            if not held:
                self.failed += 1
                self.log(f"キャッチ失敗({self.failed}回目)")
        self.liner.undo(facing)
        self.pose = replace(self.pose, heading=facing)
        if not held:
            self.log("やり直してもキャッチできないので終了します")
            return False
        self.failed = 0
        self.log("キャッチ成功")

        # 保持中のボールは Liner の近くに検出されるので、近くは回収前の情報を使う。
        target = next(c for c in clusters(balls) if cand.ball in c)
        fire_leg = self.plan_fire(set(balls) - target, target - {cand.ball})
        self.log(f"発射位置 {fire_leg.goal} へ")
        self.pose = self.liner.drive(self.snap, self.pose, fire_leg)
        self.liner.beep()
        self.liner.face(Direction.N)
        self.pose = replace(self.pose, heading=Direction.N)
        if self.liner.fire():
            self.fired += 1
            self.ghosts.clear()  # 場所が変わったので、寄れなかったボールも狙い直す
            self.log(f"発射({self.fired}個目)")
        else:
            self.log("運ぶ途中でボールを落としました")
        return True

    def start_now(self) -> None:
        """試験用: ゲートを待たずに始める。"""
        self.t0 = self.clock()
        self.log("ゲートなしで開始")

    def run(self, gate: bool = True) -> int:
        try:
            self.wait_gate() if gate else self.start_now()
            self.snap = self.eiffel.lock(self.pose if gate else None)
            while True:
                self.check_battery()
                try:
                    balls = self.observe()
                    picked = choose_ball(self.snap, balls, self.pose, self.cfg, self.ghosts)
                    todo = (balls, *picked) if picked else self.wait_ball()
                except eiffel_client.EiffelUnavailable as e:
                    self.log(f"Eiffel を待っています: {e}")
                    self.sleep(0.5)
                    continue
                if not self.one_ball(*todo):
                    return 1
        except (MissionError, eiffel_client.EiffelError) as e:
            self.log(f"中止: {e}")
            return 2
        finally:
            self.liner.safe()


def dry_run(cfg: dict, start: LinerPose) -> int:
    """今の Eiffel の情報で、最初のボールと発射位置を表示する。何も動かさない。"""
    ei = Eiffel(cfg)
    frames = ei.updates(1)
    if not frames:
        print("Eiffel から情報を取れません")
        return 1
    snap = ei.snapshot(frames[-1])
    balls = {c: f for c, f in ei.observe().items() if c != start.cell}
    print("壁の固定:", frames[-1].get("walls_locked"), " 未検出マス:", snap.undetected_cells)
    print("検出:", {c: round(f, 2) for c, f in sorted(balls.items())})
    print("ボール:", [sorted(c) for c in real_balls(balls)])
    picked = choose_ball(snap, balls, start, cfg)
    if not picked:
        print("行けるボールはありません")
        return 0
    cand, leg = picked
    print(f"狙うボール {cand.ball}、停止マス {cand.stop}({cand.facing}側)、{cand.n_cells}マス")
    target = next(c for c in clusters(balls) if cand.ball in c)
    fire = choose_fire_leg(snap, LinerPose(*cand.stop, Direction[cand.facing]), cfg,
                           set(balls) - target)
    print(f"発射位置 {fire.goal}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config")
    ap.add_argument("--start", help='スタートのマス "x,y"(既定 0,7)')
    ap.add_argument("--dir", choices=["N", "E", "S", "W"], help="スタートの向き(既定 S)")
    ap.add_argument("--now", action="store_true",
                    help="試験用: ゲートを待たず、--start の位置からすぐ始める")
    ap.add_argument("--dry-run", action="store_true", help="判断だけ表示(動かさない)")
    args = ap.parse_args()
    cfg = load_config(args.config)
    cell = tuple(map(int, args.start.split(","))) if args.start else cfg["liner"]["start_cell"]
    start = LinerPose(*cell, Direction[args.dir or cfg["liner"]["start_dir"]])
    if args.dry_run:
        return dry_run(cfg, start)

    import threading
    threading.Thread(target=_preload_camera, daemon=True).start()
    from camera_align import OnboardCamera
    from mob_link import MobLink
    from notify import warn_before_move

    # 2つ同時に動くと、同じ機体へ別々の命令を送ってしまう。終了すると自動で外れる。
    (Path(__file__).parent / "logs").mkdir(exist_ok=True)
    lock = open(Path(__file__).parent / "logs/match.lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        print("match.py はすでに動いています")
        return 1

    def stop(*_):
        # 停止処理の途中でもう一度止められても、最後までやり切る。
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    eiffel = Eiffel(cfg)
    try:
        eiffel.status()
        eiffel.unlock()  # 前の試合の壁を使わないよう、開始後に固定し直す
    except eiffel_client.EiffelUnavailable as e:
        print(f"Eiffel に接続できません: {e}")
        return 1
    with MobLink(cfg["drive"]["port"]) as link:
        time.sleep(1.0)
        sen = link.read_sen()
        if sen is None or not 6.7 <= sen["vbatt"] < 8.5:
            print(f"電圧または通信が正常ではありません: {sen}")
            return 1
        print(f"電圧 {sen['vbatt']:.2f}V")
        link.stop()
        if not link.gyro_calibrate():
            print("ジャイロの校正に失敗しました")
            return 1
        warn_before_move(1.0)  # カメラを正面へ向けるためにアームが動く
        with OnboardCamera() as cam:
            liner = Liner(link, cam, cfg)
            liner.safe()
            try:
                return Match(liner, eiffel, cfg, start).run(gate=not args.now)
            except KeyboardInterrupt:
                print("中断しました")
                return 130


if __name__ == "__main__":
    raise SystemExit(main())
