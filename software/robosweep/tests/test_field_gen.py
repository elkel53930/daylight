import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))
sys.path.insert(0, str(Path(__file__).parent.parent / "sim"))

import field_gen
from field_gen import FieldGenParams, generate_field, mirror_cell, validate


class TestFieldGen(unittest.TestCase):
    def test_validate_passes_for_many_seeds(self):
        for seed in range(30):
            field = generate_field(seed)
            self.assertEqual(validate(field), [], f"seed={seed}")
            self.assertEqual(field.validate(), [], f"seed={seed}")

    def test_territory_symmetry_and_start(self):
        for seed in range(10):
            field = generate_field(seed)
            self.assertEqual(len(field.own_cells), 128)
            self.assertEqual(len(field.opponent_cells), 128)
            for cell in field.own_cells:
                self.assertIn(mirror_cell(cell), field.opponent_cells)
            # 自陣地は南半分16x8長方形、境界は row7/8 間の直線。
            self.assertEqual(
                field.own_cells,
                frozenset((x, y) for x in range(16) for y in range(8)),
            )
            self.assertEqual(field.start_cell, (0, 7))  # 自陣地の左上隅
            self.assertIn((8, 7), field.own_cells)
            self.assertIn((8, 8), field.opponent_cells)
            self.assertEqual(
                set(field.own_corners), {(0, 0), (15, 0), (0, 7), (15, 7)}
            )
            # 境界セルは row7 の16セル、境界辺は全面壁。
            self.assertEqual(
                field.boundary_cells(), {(x, 7) for x in range(16)}
            )
            for x in range(16):
                self.assertTrue(field.wall_exists(x, 7, "N"))
                self.assertFalse(field.is_partial_wall(x, 7, "N"))
            # 相手陣地の隅は自陣地の隅の中心点対称像。
            self.assertEqual(
                set(field.opponent_corners),
                {mirror_cell(c) for c in field.own_corners},
            )

    def test_boundary_separation_and_reachability(self):
        for seed in range(10):
            field = generate_field(seed)
            # 陣地をまたぐ開放辺が無い（物理的分断）。
            for x, y in field.own_cells:
                for d, (dx, dy) in field_gen._DIR_VECTORS.items():
                    if (x + dx, y + dy) in field.opponent_cells:
                        self.assertTrue(field.wall_exists(x, y, d))
                        self.assertFalse(field.can_pass(x, y, d))
            # 自陣地内は全セル到達可能、相手陣地へは行けない。
            reachable = field.reachable_from((0, 7))
            self.assertTrue(field.own_cells <= reachable)
            self.assertFalse(reachable & field.opponent_cells)

    def test_wall_total_length(self):
        for seed in range(20):
            field = generate_field(seed)
            self.assertLessEqual(field.wall_total_length_m(), 60.0)
            self.assertGreater(field.wall_total_length_m(), 0.0)

    def test_partial_walls(self):
        field = generate_field(0, FieldGenParams(partial_ratio=0.5))
        partial = field.partial_wall_edges()
        self.assertGreater(len(partial), 0)
        for key in partial:
            seg = field.walls[key]
            self.assertLess(seg.length_ratio, 1.0)
            # 部分壁は境界壁・外周壁には付かない。
            self.assertNotIn(key, field.boundary_edges())
        # 部分壁でもセル間移動は塞がれている扱い。
        kind, a, b = next(iter(partial))
        if kind == "h":
            self.assertTrue(field.wall_exists(a, b - 1, "N"))
            self.assertTrue(field.is_partial_wall(a, b - 1, "N"))
            self.assertFalse(field.can_pass(a, b - 1, "N"))
        else:
            self.assertTrue(field.wall_exists(a - 1, b, "E"))
            self.assertTrue(field.is_partial_wall(a - 1, b, "E"))
            self.assertFalse(field.can_pass(a - 1, b, "E"))

        no_partial = generate_field(0, FieldGenParams(partial_ratio=0.0))
        self.assertEqual(no_partial.partial_wall_edges(), set())

    def test_loop_open_ratio_reduces_walls(self):
        closed = generate_field(1, FieldGenParams(loop_open_ratio=0.0))
        open_ = generate_field(1, FieldGenParams(loop_open_ratio=1.0))
        self.assertLess(len(open_.walls), len(closed.walls))
        self.assertEqual(validate(open_), [])

    def test_reproducibility(self):
        a = generate_field(42)
        b = generate_field(42)
        self.assertEqual(a.own_cells, b.own_cells)
        self.assertEqual(a.walls, b.walls)
        c = generate_field(43)
        self.assertTrue(a.own_cells != c.own_cells or a.walls != c.walls)

    def test_wall_api_consistency(self):
        field = generate_field(5)
        opposite = {"N": "S", "S": "N", "E": "W", "W": "E"}
        for x in range(16):
            for y in range(16):
                for d, (dx, dy) in field_gen._DIR_VECTORS.items():
                    nx, ny = x + dx, y + dy
                    if field.in_bounds(nx, ny):
                        # 隣接セルから見た同じ辺は同じ壁有無。
                        self.assertEqual(
                            field.wall_exists(x, y, d),
                            field.wall_exists(nx, ny, opposite[d]),
                        )
        # 連続座標変換。
        self.assertEqual(field.cell_of_mm(0.0, 0.0), (0, 0))
        self.assertEqual(field.cell_of_mm(2879.0, 2879.0), (15, 15))
        self.assertEqual(field.cell_center_mm((0, 7)), (90.0, 1350.0))
        segments = field.wall_segments_mm()
        self.assertEqual(len(segments), len(field.walls))


if __name__ == "__main__":
    unittest.main()
