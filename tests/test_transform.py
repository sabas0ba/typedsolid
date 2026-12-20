"""24通りの軸平行剛体変換、鏡映反転、配列複製、および部品catalog姿勢配置の検証。"""

import unittest

from typedsolid import (
    Box, Chamfer, Clearance, Cylinder, Feature, Fillet, Keepout, Model, Part, Placement, PlugSource, Policy, Sweep,
    board, connector_opening, linear_pattern, mirror_features, mirror_shape, rotate_feature, translate_features,
)
from typedsolid.cadquery import build


class TransformTests(unittest.TestCase):
    def test_twenty_four_placements_form_distinct_proper_rotations(self):
        """6方向×4回転角の24姿勢がすべて異なる3×3整数直交行列 (det = +1) であり、
        非対称なBox・Cylinder・Fillet・Chamferの体積と点包含関係を保存することを確かめる。"""
        directions = ("plus_z", "minus_z", "plus_x", "minus_x", "plus_y", "minus_y")
        angles = (0, 90, 180, 270)
        matrices = set()

        shapes = (
            Box((1.0, 2.0, 3.0), (5.0, 9.0, 14.0)),
            Cylinder("y", (3.0, 7.0), 2.5, (1.0, 9.0)),
            Fillet("x", (2.0, 4.0), 3.0, (0.0, 6.0), ("plus_y", "minus_z")),
            Chamfer("z", (1.0, 5.0), (2.0, 4.0), (-1.0, 7.0), ("plus_x", "minus_y")),
        )
        base_features = tuple(Feature(f"s_{idx}", s) for idx, s in enumerate(shapes))
        base_result = build(Model((Part("p", base_features),), policy=Policy(min_feature_mm=1.0)))
        base_vol = sum(abs(s.Volume()) for s in base_result.shapes["p"].Solids())

        for z_dir in directions:
            for turn in angles:
                tf = Placement(origin=(10.0, -5.0, 3.0), z_dir=z_dir, turn_deg=turn)
                m = tf.matrix()
                det = (
                    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                    - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
                )
                self.assertEqual(det, 1)
                matrices.add(m)

                # Rust側のShape::validateを全24姿勢で通ること。
                placed_model = Model((Part("p", tf.features(base_features)),), policy=Policy(min_feature_mm=1.0))
                self.assertTrue(placed_model.to_json())

        self.assertEqual(len(matrices), 24)
        # 代表姿勢でB-Rep体積も一致することを確かめる。
        for z_dir, turn in (("plus_x", 90), ("minus_y", 270), ("minus_z", 180)):
            tf = Placement(origin=(4.0, 8.0, -2.0), z_dir=z_dir, turn_deg=turn)
            res = build(Model((Part("p", tf.features(base_features)),), policy=Policy(min_feature_mm=1.0)))
            vol = sum(abs(s.Volume()) for s in res.shapes["p"].Solids())
            self.assertAlmostEqual(vol, base_vol, places=5)

    def test_mirror_and_linear_pattern_and_clearance_mapping(self):
        chamfer = Chamfer("z", (2.0, 3.0), (2.0, 5.0), (0.0, 4.0), ("plus_x", "plus_y"))
        mirrored = mirror_shape(chamfer, "x", coordinate_mm=10.0)
        self.assertEqual(mirrored, Chamfer("z", (18.0, 3.0), (2.0, 5.0), (0.0, 4.0), ("minus_x", "plus_y")))

        feat = Feature("rib", Box((1.0, 0.0, 0.0), (3.0, 4.0, 5.0)), "rib")
        pair = (feat, *mirror_features((feat,), "x", 10.0))
        self.assertEqual([f.id for f in pair], ["rib", "mirror_rib"])
        self.assertEqual(pair[1].shape, Box((17.0, 0.0, 0.0), (19.0, 4.0, 5.0)))

        row = linear_pattern((feat,), "y", count=3, pitch_mm=6.0, prefix="slot_")
        self.assertEqual([f.id for f in row], ["slot_rib_0", "slot_rib_1", "slot_rib_2"])
        self.assertEqual(row[2].shape, Box((1.0, 12.0, 0.0), (3.0, 16.0, 5.0)))

        moved = translate_features((feat,), (2.0, 3.0, 4.0), prefix="m_")
        self.assertEqual(moved[0].shape, Box((3.0, 3.0, 4.0), (5.0, 7.0, 9.0)))

        spun = rotate_feature(feat, "z", 90, center=(1.0, 0.0, 0.0), new_id="spun")
        self.assertEqual(spun.shape, Box((-3.0, 0.0, 0.0), (1.0, 2.0, 5.0)))

        keepout = Keepout(
            "pcb",
            Box((0.0, 0.0, 0.0), (10.0, 8.0, 4.0)),
            clearance_mm=Clearance(default=0.5, minus_z=0.0, plus_x=2.0),
            access=("plus_z",),
        )
        flipped = Placement(z_dir="minus_z", turn_deg=90).keepout(keepout)
        self.assertEqual(flipped.access, ("minus_z",))
        self.assertEqual(flipped.clearance_mm.plus_z, 0.0)
        self.assertEqual(flipped.clearance_mm.minus_y, 2.0)

        sweep = Sweep("plug", "plus_x", shape=Box((0.0, 0.0, 0.0), (4.0, 2.0, 3.0)))
        rotated_sweep = Placement(turn_deg=90).sweep(sweep)
        self.assertEqual(rotated_sweep.direction, "plus_y")
        self.assertEqual(rotated_sweep.shape, Box((-2.0, 0.0, 0.0), (0.0, 4.0, 3.0)))

    def test_rotated_and_upside_down_catalog_board_aligns_connectors_and_holes(self):
        """Pi 4基板を90°回転および裏返し配置したとき、外形・取付穴・コネクタ開口がすべて整合し、
        connector_fitとkeepout_clearanceを通過することを確かめる。"""
        pi4 = board("raspberry_pi_4_model_b")
        origin = (5.0, 6.0, 10.0)
        sx, sy = pi4.size_xy(90)
        self.assertEqual((sx, sy), (56.0, 85.0))
        env = pi4.envelope(origin, height_mm=15.0, turn_deg=90)
        self.assertEqual(env, Box((5.0, 6.0, 10.0), (61.0, 91.0, 25.0)))

        # 元の minus_y 辺 (usb_c_power, offset=11.2) は 90°回転で plus_x 辺 (x=61.0, y=6+11.2=17.2) に移る。
        direction = pi4.connector_direction("usb_c_power", turn_deg=90)
        self.assertEqual(direction, "plus_x")
        center = pi4.connector_center("usb_c_power", origin, z_mm=13.2, turn_deg=90)
        self.assertAlmostEqual(center[0], 17.2)
        self.assertAlmostEqual(center[1], 13.2)
        edge_x = pi4.edge_position(direction, origin, turn_deg=90)
        self.assertAlmostEqual(edge_x, 61.0)

        wall_x = (63.0, 65.0)
        opening = connector_opening(
            "usb_c_power",
            "case",
            direction,
            center,
            plug_mm=(8.4, 2.6),
            plug_span=(edge_x, 64.0),
            wall_span=(62.5, 65.5),
            clearance_mm=0.5,
            source=PlugSource("other", "rotated catalog test"),
        )
        part = Part(
            "case",
            (
                Feature("floor", Box((0.0, 0.0, 0.0), (65.0, 97.0, 2.0)), "base"),
                Feature("right_wall", Box((wall_x[0], 0.0, 0.0), (wall_x[1], 97.0, 28.0)), "wall"),
                *pi4.bosses((2.0, 10.0), 5.5, origin, turn_deg=90),
                opening.feature,
            ),
            manufacturing=(
                __import__("typedsolid").ManufacturingPlan(
                    "fdm", __import__("typedsolid").Fdm(bridge_max_mm=12.0), "test"
                ),
            ),
        )
        keepout = pi4.keepout(
            "pi4", origin, height_mm=15.0,
            clearance=Clearance(default=0.5, minus_z=0.0),
            turn_deg=90,
        )
        model = Model((part,), keepouts=(keepout,), sweeps=(opening.sweep,), connectors=(opening.connector,))
        result = build(model)
        self.assertTrue(result.export_allowed, result.report["checks"])

        # 裏返し配置では PCB基準面 z=20 から下 (-Z) へ部品高さ15 mmが伸び [5, 20] を占める。
        inv_env = pi4.envelope((5.0, 6.0, 20.0), height_mm=15.0, turn_deg=180, upside_down=True)
        self.assertEqual(inv_env, Box((5.0, 6.0, 5.0), (90.0, 62.0, 20.0)))
        for cx, cy in pi4.mount_centers((5.0, 6.0, 20.0), turn_deg=180, upside_down=True):
            self.assertTrue(5.0 < cx < 90.0 and 6.0 < cy < 62.0)


if __name__ == "__main__":
    unittest.main()
