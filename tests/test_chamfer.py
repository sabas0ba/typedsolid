"""IR v15で追加したChamfer形状、B-Rep変換、voxel DFM、旧版昇格の検証。"""

from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

from typedsolid import (
    Assembly, Box, Chamfer, Fdm, Feature, ManufacturingPlan, Model, Move, Orientation, Part, Policy, Step, _native,
    bevel_edge, inner_chamfer, round_edge,
)
from typedsolid.cadquery import build, export


class ChamferTests(unittest.TestCase):
    def test_all_twelve_orientations_build_positive_analytic_volumes(self):
        """3軸×4象限の12通りすべてで、B-Repの体積が直角三角柱の解析値 0.5·d0·d1·L と一致し、
        面法線が外向き (Volume > 0) であることを確かめる。"""
        directions = {
            "x": (("minus_y", "plus_y"), ("minus_z", "plus_z")),
            "y": (("minus_x", "plus_x"), ("minus_z", "plus_z")),
            "z": (("minus_x", "plus_x"), ("minus_y", "plus_y")),
        }
        for axis, (first_dirs, second_dirs) in directions.items():
            for d0 in first_dirs:
                for d1 in second_dirs:
                    with self.subTest(axis=axis, toward=(d0, d1)):
                        prism = inner_chamfer("gusset", axis, (5.0, 6.0), (2.0, 3.0), (1.0, 5.0), (d0, d1))
                        part = Part("prism", (prism,))
                        model = Model((part,), policy=Policy(min_feature_mm=1.0))
                        result = build(model)
                        solids = result.shapes["prism"].Solids()
                        self.assertEqual(len(solids), 1)
                        self.assertGreater(solids[0].Volume(), 0.0)
                        self.assertAlmostEqual(solids[0].Volume(), 0.5 * 2.0 * 3.0 * 4.0, places=6)

    def test_add_and_cut_chamfers_match_expected_volume_and_export_cleanly(self):
        """直方体から凸辺をbevel_edgeで削り、L字内角をinner_chamferで埋めた部品の体積とSTL出力を確かめる。"""
        features = (
            Feature("wall", Box((0.0, 0.0, 0.0), (3.0, 12.0, 14.0)), "wall"),
            Feature("floor", Box((0.0, 0.0, 0.0), (14.0, 12.0, 3.0)), "base"),
            inner_chamfer("gusset", "y", (3.0, 3.0), (4.0, 4.0), (0.0, 12.0), ("plus_x", "plus_z"), role="rib"),
            bevel_edge("bottom_bevel", "y", (0.0, 0.0), 1.5, (-0.5, 12.5), ("plus_x", "plus_z")),
        )
        model = Model((Part("bracket", features),), policy=Policy(min_feature_mm=1.0))
        Path(".work").mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=".work") as root:
            out = Path(root) / "export"
            manifest = export(model, out, isolated=False, figures=False)
            self.assertTrue((out / "bracket.stl").is_file())
            self.assertTrue((out / "bracket.step").is_file())
            checks = {c["rule"]: c["status"] for c in manifest["report"]["checks"] if c.get("adopted", True)}
            self.assertEqual(checks["mesh_manifold"], "pass")
            self.assertEqual(checks["mesh_volume"], "pass")
            self.assertEqual(checks["support_free"], "pass")

        result = build(model)
        # 体積 = 壁(3*12*14) + 床の残り(11*12*3) + gusset(0.5*4*4*12) - 底辺面取り(0.5*1.5*1.5*12)
        expected = 3.0 * 12.0 * 14.0 + 11.0 * 12.0 * 3.0 + 0.5 * 4.0 * 4.0 * 12.0 - 0.5 * 1.5 * 1.5 * 12.0
        actual = sum(abs(s.Volume()) for s in result.shapes["bracket"].Solids())
        self.assertAlmostEqual(actual, expected, places=5)

    def test_bottom_bevel_passes_support_free_where_bottom_round_fails(self):
        """FDMで底面の外辺を丸めると接線が水平に近づきsupport_freeに落ちるが、45°のbevel_edgeは合格する。"""
        base_box = Feature("body", Box((0.0, 0.0, 0.0), (16.0, 16.0, 10.0)), "base")
        plan = ManufacturingPlan("fdm", Fdm(min_wall_mm=1.2, overhang_angle_deg=45.0, bridge_max_mm=5.0), "test")

        rounded = Model((Part("p", (base_box, round_edge("r", "y", (0.0, 0.0), 2.5, (-0.5, 16.5), ("plus_x", "plus_z"))), manufacturing=(plan,)),))
        beveled = Model((Part("p", (base_box, bevel_edge("b", "y", (0.0, 0.0), 2.5, (-0.5, 16.5), ("plus_x", "plus_z"))), manufacturing=(plan,)),))

        r_status = next(c["status"] for c in build(rounded).report["checks"] if c["rule"] == "support_free")
        b_status = next(c["status"] for c in build(beveled).report["checks"] if c["rule"] == "support_free")
        self.assertEqual(r_status, "fail")
        self.assertEqual(b_status, "pass")

    def test_disassembly_sweep_handles_chamfered_parts(self):
        """Chamferを持つ部品の分解経路 (_swept と横方向膨張) が正常に評価される。"""
        tray = Part("tray", (
            Feature("floor", Box((0.0, 0.0, 0.0), (20.0, 20.0, 2.0)), "base"),
            Feature("wall", Box((0.0, 0.0, 2.0), (2.0, 20.0, 10.0)), "wall"),
            inner_chamfer("rib", "y", (2.0, 2.0), 2.0, (0.0, 20.0), ("plus_x", "plus_z")),
        ))
        plug = Part("plug", (
            Feature("block", Box((2.5, 2.0, 4.5), (12.0, 18.0, 10.0)), "base"),
            bevel_edge("lead", "y", (2.5, 4.5), 2.0, (1.5, 18.5), ("plus_x", "plus_z")),
        ))
        step = Step("pull_plug", ("plug",), (Move("plus_z"),))
        model = Model((tray, plug), assembly=Assembly((step,), fit_clearance_mm=0.2))
        result = build(model)
        self.assertTrue(result.export_allowed, result.report["checks"])

    def test_json_round_trip_and_v14_rejection(self):
        part = Part("p", (
            Feature("b", Box((0.0, 0.0, 0.0), (10.0, 10.0, 10.0))),
            bevel_edge("c", "z", (0.0, 0.0), (1.5, 2.5), (-0.5, 10.5), ("plus_x", "plus_y")),
        ))
        original = Model((part,))
        raw = original.to_json()
        restored = Model.from_json(raw)
        self.assertEqual(restored.to_json(), raw)
        self.assertIsInstance(restored.parts[0].features[1].shape, Chamfer)

        v14_data = json.loads(raw)
        v14_data["schema_version"] = 14
        with self.assertRaisesRegex(ValueError, "chamfer"):
            _native.normalize_model(json.dumps(v14_data))


if __name__ == "__main__":
    unittest.main()
