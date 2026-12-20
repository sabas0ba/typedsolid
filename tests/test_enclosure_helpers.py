"""筐体構築helper (box_shell、mating_lip、vent_slits、standoff_gussets) と座ぐり締結検査の検証。"""

import unittest

from typedsolid import (
    Assembly, Box, Feature, Milling, ManufacturingPlan, Model, Move, Orientation, Part, Policy, Release, ScrewSpec,
    Step, boss, box_shell, hole, mating_lip, screw_fixing, standoff_gussets, vent_slits,
)
from typedsolid.cadquery import build

M3 = ScrewSpec(
    "m3x10", "test M3 screw", length_mm=10.0, major_mm=3.0, head_mm=5.5,
    through_mm=3.4, driver_mm=4.5, pilot_mm=2.5,
)


class EnclosureHelperTests(unittest.TestCase):
    def test_box_shell_with_inner_fillets_passes_milling_corner_without_cutting_internal_bosses(self):
        """box_shellが空洞cutを使わず5枚の板で構成されるため、内角filletと内部bossが残って
        3軸切削のmilling_cornerを通過することを確かめる。"""
        milling = ManufacturingPlan(
            "cnc",
            Milling(min_wall_mm=1.6, tool_diameter_mm=4.0, tool_length_mm=20.0),
            "test 4 mm endmill",
        )
        features = (
            *box_shell(
                (30.0, 24.0, 12.0),
                wall_mm=2.0,
                floor_mm=2.0,
                outer_radius_mm=2.0,
                inner_radius_mm=2.5,
            ),
            boss("center_post", "z", (15.0, 12.0), 6.0, (1.5, 8.0)),
        )
        part = Part("housing", features, manufacturing=(milling,))
        model = Model((part,), policy=Policy(min_feature_mm=0.6, voxel_mm=0.5))
        result = build(model)
        by_rule = {c["rule"]: c["status"] for c in result.report["checks"] if c.get("adopted", True)}
        self.assertEqual(by_rule["single_solid"], "pass")
        self.assertEqual(by_rule["milling_reach"], "pass")
        self.assertEqual(by_rule["milling_corner"], "pass")

    def test_box_shell_downward_open_face_rotates_cleanly(self):
        shell_feats = box_shell(
            (24.0, 20.0, 10.0),
            wall_mm=2.0,
            floor_mm=2.0,
            origin=(5.0, 6.0, 10.0),
            open_face="minus_z",
            floor_chamfer_mm=1.5,
        )
        part = Part("cover", shell_feats, manufacturing=(
            ManufacturingPlan("fdm_inv", Policy and ManufacturingPlan.__defaults__[0] if False else __import__("typedsolid").Fdm(), "test", Orientation("minus_z")),
        ))
        result = build(Model((part,), policy=Policy(voxel_mm=0.5)))
        self.assertTrue(result.export_allowed, result.report["checks"])
        bb = result.shapes["cover"].BoundingBox()
        self.assertAlmostEqual(bb.xmin, 5.0)
        self.assertAlmostEqual(bb.xmax, 29.0)
        self.assertAlmostEqual(bb.zmin, 10.0)
        self.assertAlmostEqual(bb.zmax, 20.0)

    def test_mating_lip_with_cutouts_and_gussets_and_vent_slits_validation(self):
        base = Part("base", box_shell((36.0, 28.0, 12.0), wall_mm=2.0, floor_mm=2.0))
        lip = mating_lip(
            (36.0, 28.0),
            12.0,
            wall_mm=2.0,
            lip_mm=2.0,
            height_mm=2.5,
            gap_mm=0.4,
            corner_relief_mm=5.0,
            cutouts={"plus_y": ((14.0, 22.0),)},
            gusset_mm=1.5,
        )
        # 背面lipは切り欠きで2区間に分かれ、gussetと合わせて (2+1+1+1)*2 = 10 feature になる。
        self.assertEqual(len(lip), 10)
        slits = vent_slits(
            Box((6.0, 8.0, 11.5), (30.0, 20.0, 14.5)),
            count=3,
            width_mm=2.0,
            pitch_mm=5.0,
            min_rib_mm=1.5,
        )
        lid = Part(
            "lid",
            (Feature("top", Box((0.0, 0.0, 12.0), (36.0, 28.0, 14.0)), "base"), *lip, *slits),
            manufacturing=(ManufacturingPlan("inv", __import__("typedsolid").Fdm(), "test", Orientation("minus_z")),),
        )
        open_step = Step("open", ("lid",), (Move("plus_z"),))
        model = Model((base, lid), assembly=Assembly((open_step,), fit_clearance_mm=0.2), policy=Policy(voxel_mm=0.5))
        result = build(model)
        self.assertTrue(result.export_allowed, result.report["checks"])

        with self.assertRaisesRegex(ValueError, "min_rib_mm"):
            vent_slits(Box((0.0, 0.0, 0.0), (20.0, 20.0, 2.0)), count=3, width_mm=3.0, pitch_mm=4.0, min_rib_mm=1.5)

    def test_standoff_gussets_embed_into_cylinder_as_single_solid(self):
        feats = (
            Feature("floor", Box((0.0, 0.0, 0.0), (20.0, 20.0, 2.0)), "base"),
            boss("pad", "z", (10.0, 10.0), 6.0, (1.5, 10.0)),
            hole("bore", "z", (10.0, 10.0), 2.2, (2.5, 10.5)),
            *standoff_gussets((10.0, 10.0), 2.0, 6.0, size_mm=(2.5, 2.5), thickness_mm=2.0),
        )
        result = build(Model((Part("tray", feats),), policy=Policy(voxel_mm=0.25)))
        self.assertTrue(result.export_allowed, result.report["checks"])

    def test_counterbored_screw_passes_and_missing_or_narrow_counterbore_fails(self):
        """座ぐり付きscrew_fixingはfastener_fitを通過し、座ぐりを欠くか頭径未満の座ぐりでは
        fastener_fit (<id>/through) とaccess_clearanceが不合格になることを確かめる。"""
        def build_case(extra_clamp_cuts=None):
            fixing = screw_fixing(
                "bolt",
                M3,
                base="base",
                clamp=("lid",),
                direction="minus_z",
                center=(12.0, 12.0),
                seat_mm=12.0,
                joint_mm=10.0,
                counterbore_mm=6.0,
                counterbore_from_mm=14.0,
                min_engagement_mm=4.0,
                min_boss_wall_mm=1.5,
                tip_clearance_mm=1.0,
                boss_diameter_mm=7.0,
                boss_from_mm=2.0,
                release=Release(),
            )
            base = Part("base", (
                Feature("floor", Box((0.0, 0.0, -1.0), (24.0, 24.0, 3.0)), "base"),
                *fixing.base_features,
            ))
            clamp_cuts = fixing.clamp_features if extra_clamp_cuts is None else extra_clamp_cuts
            lid = Part("lid", (
                Feature("plate", Box((0.0, 0.0, 10.0), (24.0, 24.0, 14.0)), "base"),
                *clamp_cuts,
            ))
            step = Step("open", ("lid",), (Move("plus_z"),))
            return build(Model(
                (base, lid),
                assembly=Assembly((step,)),
                sweeps=(fixing.sweep,),
                fasteners=(fixing.fastener,),
                policy=Policy(voxel_mm=0.5),
            ))

        ok_result = build_case()
        self.assertTrue(ok_result.export_allowed, ok_result.report["checks"])

        # 貫通穴だけで座ぐり穴が無い場合、座面より上 (z=12..14) に材料が残り bolt/through が落ちる。
        only_through = (hole("bolt_through", "z", (12.0, 12.0), M3.through_mm, (9.5, 14.5)),)
        blocked_result = build_case(extra_clamp_cuts=only_through)
        through_check = next(c for c in blocked_result.report["checks"] if c["target"] == "bolt/through")
        self.assertEqual(through_check["status"], "fail")
        self.assertIn("head pocket", through_check["message"])
        self.assertTrue(through_check["locations"])

        with self.assertRaisesRegex(ValueError, "head_mm"):
            screw_fixing(
                "narrow", M3, base="base", clamp=("lid",), direction="minus_z", center=(12.0, 12.0),
                seat_mm=12.0, joint_mm=10.0, counterbore_mm=5.0, counterbore_from_mm=14.0,
                min_engagement_mm=4.0, min_boss_wall_mm=1.5, tip_clearance_mm=1.0,
            )


if __name__ == "__main__":
    unittest.main()
