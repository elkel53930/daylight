import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent.parent / "micromouse"))

from field_map import CellKind, FieldMap, edge_key
from maze import Direction, WallState


def cell(col, row, walls, valid=None):
    return {
        "col": col,
        "row": row,
        "walls": walls,
        "walls_valid": valid or {k: True for k in "NESW"},
    }


def open_corridor_cells():
    """(0,8)-(1,8)-(2,8) が東西に開け、北は壁、という観測。"""
    return [
        cell(0, 8, {"N": True, "E": False, "S": True, "W": True}),
        cell(1, 8, {"N": True, "E": False, "S": True, "W": False}),
        cell(2, 8, {"N": True, "E": True, "S": True, "W": False}),
    ]


class TestIngest(unittest.TestCase):
    def test_confirm_after_repeated_agreement(self):
        fm = FieldMap(confirm_count=3)
        for i in range(2):
            result = fm.ingest_eiffel_cells(
                open_corridor_cells(), source="sw", now=float(i)
            )
            self.assertEqual(result.newly_confirmed, [])
        # 2回一致ではまだ未確定（候補のみ）
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.UNKNOWN)
        self.assertEqual(fm.candidate_wall(0, 8, Direction.EAST), False)

        result = fm.ingest_eiffel_cells(
            open_corridor_cells(), source="sw", now=2.0
        )
        self.assertTrue(result.newly_confirmed)
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.OPEN)
        self.assertEqual(fm.wall(1, 8, Direction.EAST), WallState.OPEN)
        self.assertEqual(fm.wall(0, 8, Direction.NORTH), WallState.WALL)

    def test_invalid_edges_are_skipped(self):
        fm = FieldMap(confirm_count=1)
        cells = [cell(0, 8, {"N": True, "E": False, "S": True, "W": True},
                      valid={"N": False, "E": True, "S": True, "W": True})]
        result = fm.ingest_eiffel_cells(cells, source="sw", now=0.0)
        self.assertEqual(result.skipped_invalid, 1)
        self.assertEqual(fm.wall(0, 8, Direction.NORTH), WallState.UNKNOWN)
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.OPEN)

    def test_confirmed_edge_not_overturned_by_eiffel(self):
        fm = FieldMap(confirm_count=2)
        for i in range(2):
            fm.ingest_eiffel_cells(open_corridor_cells(), source="sw", now=float(i))
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.OPEN)

        # 確定後に矛盾する観測が続いても覆らず、要検証として記録される
        contradictory = [cell(0, 8, {"N": True, "E": True, "S": True, "W": True})]
        for i in range(3):
            result = fm.ingest_eiffel_cells(
                contradictory, source="sw", now=10.0 + i
            )
            self.assertIn(edge_key(0, 8, Direction.EAST), result.conflicts)
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.OPEN)
        self.assertIn(
            edge_key(0, 8, Direction.EAST), fm.needs_verification()
        )

    def test_robot_observation_overrides(self):
        fm = FieldMap(confirm_count=1)
        fm.ingest_eiffel_cells(open_corridor_cells(), source="sw", now=0.0)
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.OPEN)
        fm.observe_wall_robot(0, 8, Direction.EAST, True)
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.WALL)
        self.assertEqual(fm.wall(1, 8, Direction.WEST), WallState.WALL)

    def test_frame_internal_contradiction_not_counted(self):
        fm = FieldMap(confirm_count=1)
        cells = [
            cell(0, 8, {"N": True, "E": False, "S": True, "W": True}),
            # 隣接セルが同じ辺を「壁あり」と報告して食い違う
            cell(1, 8, {"N": True, "E": True, "S": True, "W": True}),
        ]
        fm.ingest_eiffel_cells(cells, source="sw", now=0.0)
        self.assertEqual(fm.wall(0, 8, Direction.EAST), WallState.UNKNOWN)


class TestCellKind(unittest.TestCase):
    def make_map(self):
        fm = FieldMap(confirm_count=1)
        fm.ingest_eiffel_cells(open_corridor_cells(), source="sw", now=0.0)
        # (0,9) は観測済みだが壁で隔てられている
        fm.ingest_eiffel_cells(
            [cell(0, 9, {"N": True, "E": True, "S": True, "W": True})],
            source="sw", now=0.0,
        )
        return fm

    def test_own_opponent_unknown(self):
        fm = self.make_map()
        self.assertEqual(fm.own_cells(), {(0, 8), (1, 8), (2, 8)})
        self.assertEqual(fm.cell_kind(1, 8), CellKind.OWN)
        self.assertEqual(fm.cell_kind(0, 9), CellKind.OPPONENT)
        self.assertEqual(fm.cell_kind(5, 5), CellKind.UNKNOWN)

    def test_boundary_cells(self):
        fm = self.make_map()
        # (0,8) は北の相手陣地セル (0,9) と確定壁で接する
        self.assertIn((0, 8), fm.boundary_cells())

    def test_visit_times(self):
        fm = FieldMap()
        self.assertEqual(fm.unconfirmed_age((1, 8), now=100.0), float("inf"))
        fm.mark_confirmed_empty((1, 8), now=90.0)
        self.assertEqual(fm.unconfirmed_age((1, 8), now=100.0), 10.0)
        self.assertEqual(fm.last_confirmed_empty((1, 8)), 90.0)


if __name__ == "__main__":
    unittest.main()
