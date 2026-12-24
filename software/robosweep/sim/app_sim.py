"""robosweep_app.py を仮想時計・仮想機体・仮想 Eiffel で動かす。

機体は micromouse/simulator.py の SimMobileBase を使う。壁を突き抜けると
SimulationCrash になるので、アプリの経路や座標の誤りがそのまま失敗になる。
"""

from __future__ import annotations

import dataclasses
import sys
from pathlib import Path
from typing import Optional

_ROBOSWEEP = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(_ROBOSWEEP.parent / "micromouse"))
sys.path.insert(0, str(_ROBOSWEEP / "sim"))
sys.path.insert(0, str(_ROBOSWEEP))

from config import RobosweepConfig  # noqa: E402
from eiffel_client import EiffelClient  # noqa: E402
from maze import Direction, Maze, WallState  # noqa: E402
from robosweep_app import PatrolRun, heading_from_deg  # noqa: E402
from session_log import SessionLogger  # noqa: E402
from simulator import SimMobileBase  # noqa: E402

from ball_dynamics import BallWorld  # noqa: E402
from eiffel_sim import EiffelNoiseParams, EiffelSim  # noqa: E402
from field_gen import Field, generate_field  # noqa: E402

FRONT_WALL_VALUE = 800  # セル中心で前壁90mmの実測に合わせる


class VirtualClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


class AppSimBase(SimMobileBase):
    """動作時間ぶん仮想時計を進める SimMobileBase。"""

    def __init__(self, maze: Maze, clock: VirtualClock, start, heading: Direction,
                 abort_check=None):
        super().__init__(maze, trace=[], abort_check=abort_check)
        self._clock = clock
        self.x_mm = (start[0] + 0.5) * self.cell
        self.y_mm = (start[1] + 0.5) * self.cell
        self.heading = heading
        self.visited = [self.current_cell]

    def stop_at(self, speed_mmps, accel_mmps2, distance_mm) -> None:
        super().stop_at(speed_mmps, accel_mmps2, distance_mm)
        self._clock.sleep(distance_mm / speed_mmps + 0.8)  # 加減速＋整定
        self.visited.append(self.current_cell)

    def turn(self, angle_rad) -> None:
        super().turn(angle_rad)
        self._clock.sleep(1.2)

    def gyro_calibrate(self, timeout_s: float = 10.0) -> None:
        super().gyro_calibrate(timeout_s)
        self._clock.sleep(0.5)

    def read_sensors(self, timeout_s: float = 2.0):
        self._clock.sleep(0.01)
        frame = super().read_sensors(timeout_s)
        if self.wall_led_enabled and self.maze.wall(
                *self.current_cell, self.heading) == WallState.WALL:
            frame = dataclasses.replace(
                frame, lf=FRONT_WALL_VALUE, rf=FRONT_WALL_VALUE)
        return frame


def maze_from_field(field: Field) -> Maze:
    maze = Maze(field.size)
    for x in range(field.size):
        for y in range(field.size):
            for d in (Direction.EAST, Direction.NORTH):
                dx, dy = d.vector
                if maze.in_bounds(x + dx, y + dy):
                    maze.set_wall(x, y, d, WallState.WALL if field.wall_exists(x, y, d)
                                  else WallState.OPEN)
    return maze


def make_sim_run(
    config: RobosweepConfig, ui, log_path: Path, *, seed: int = 0,
    field: Optional[Field] = None,
    noise: Optional[EiffelNoiseParams] = None,
    ball_cells=None,
) -> PatrolRun:
    clock = VirtualClock()
    field = field or generate_field(seed)
    world = BallWorld(field, seed=seed)
    world.place_initial_balls(
        2, positions_mm=None if ball_cells is None
        else [field.cell_center_mm(c) for c in ball_cells])
    base = AppSimBase(
        maze_from_field(field), clock, config.start_cell,
        heading_from_deg(config.start_heading_deg), abort_check=ui.abort_requested)
    eiffel_sim = EiffelSim(
        field, world.ball_positions_mm, noise, clock=clock,
        robot_cell_provider=lambda: base.current_cell, seed=seed,
        url_to_unit={ep.status_url: ep.name for ep in config.eiffel_endpoints},
    )
    run = PatrolRun(
        config, base,
        EiffelClient(config, fetcher=eiffel_sim.fetcher, clock=clock),
        ui, SessionLogger(log_path, clock=clock),
        threaded_poll=False, clock=clock, sleep=clock.sleep,
    )
    run.eiffel_sim = eiffel_sim  # 途絶注入用
    return run
