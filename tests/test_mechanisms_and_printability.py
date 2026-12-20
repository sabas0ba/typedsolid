"""造形実現性・製造姿勢最適化・機構可動域検査・ストラップ穴強度・モータ共振/熱連成寸法公差の検証。"""

from __future__ import annotations

import contextlib
from dataclasses import replace
import io
import json
import unittest

from examples.smart_actuator_case import smart_actuator_case
from typedsolid import (
    Analyses,
    Box,
    Chamfer,
    Convection,
    Elastic,
    Fdm,
    Feature,
    HeatInput,
    ManufacturingPlan,
    Material,
    ModalCase,
    Model,
    Orientation,
    Part,
    Policy,
    Surface,
    ThermalCase,
    ToleranceFit,
    apply_recommended_orientations,
    hinge_joint,
    lint_model,
    recommend_part_orientations,
    slider_joint,
    strap_hole,
)
from typedsolid.cadquery import build
from typedsolid.cli import main as cli_main

TEST_MAT = Material(
    id="petg",
    name="PETG",
    source="datasheet rev 2024",
    allowable_strain=0.03,
    elastic=Elastic(youngs_modulus_mpa=2100.0, poisson_ratio=0.38),
    allowable_stress_mpa=40.0,
    interlayer_allowable_stress_mpa=12.0,
    thermal_conductivity_w_per_mk=0.20,
    density_kg_per_m3=1270.0,
    thermal_expansion_per_k=65e-6,
)


class PrintabilityAndOrientationTests(unittest.TestCase):
    def _badly_oriented_vault_model(self) -> Model:
        # +Z造形では平坦天井の下に閉塞サポートが大量発生するが、-Z造形に反転すれば完全サポートレスになる部品。
        features = (
            Feature("outer", Box((0.0, 0.0, 0.0), (20.0, 20.0, 20.0))),
            Feature("upper_chamber", Box((2.0, 6.0, 9.0), (18.0, 14.0, 18.0)), operation="cut"),
            Feature("nozzle_slot", Box((8.5, 6.0, -1.0), (11.5, 14.0, 18.0)), operation="cut"),
            Feature(
                "vault_left",
                Chamfer("y", (8.5, 9.0), (6.5, 6.5), (6.0, 14.0), ("minus_x", "minus_z")),
                operation="cut",
            ),
            Feature(
                "vault_right",
                Chamfer("y", (11.5, 9.0), (6.5, 6.5), (6.0, 14.0), ("plus_x", "minus_z")),
                operation="cut",
            ),
        )
        plan = ManufacturingPlan(
            id="fdm_plan",
            process=Fdm(
                min_wall_mm=1.2,
                overhang_angle_deg=45.0,
                bridge_max_mm=5.0,
                max_support_ratio=0.08,
                min_support_access_mm=5.0,
                min_bed_area_mm2=100.0,
            ),
            orientation=Orientation(up="plus_z"),
            source="printer profile v1",
        )
        policy = Policy(
            min_feature_mm=1.2,
            voxel_mm=0.5,
            min_neck_mm=1.2,
            required=(*Policy().required, "print_feasibility"),
        )
        return Model(parts=(Part("chamber", features, manufacturing=(plan,), adopted="fdm_plan"),), policy=policy)

    def test_print_feasibility_blocks_trapped_support_and_auto_reorientation_fixes_it(self):
        bad_model = self._badly_oriented_vault_model()
        bad_res = build(bad_model)
        self.assertFalse(bad_res.export_allowed)
        feas = next(c for c in bad_res.report["checks"] if c["rule"] == "print_feasibility")
        self.assertEqual(feas["status"], "fail")
        self.assertIn("trapped behind passages narrower than 5 mm", feas["message"])
        self.assertTrue(feas.get("locations"))

        advice = recommend_part_orientations(bad_model, "chamber")
        self.assertTrue(advice.needs_change)
        self.assertEqual(advice.recommended_orientation, Orientation(up="minus_z"))
        self.assertTrue(advice.geometry_suggestions)

        fixed_model = apply_recommended_orientations(bad_model)
        fixed_res = build(fixed_model)
        self.assertTrue(fixed_res.export_allowed, fixed_res.report["checks"])

    def test_orient_cli_outputs_ranked_json(self):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = cli_main(["orient", "examples/smart_actuator_case.py", "--json"])
        self.assertEqual(rc, 0)
        payload = json.loads(buf.getvalue())
        self.assertEqual(len(payload), 2)
        self.assertEqual(payload[0]["part"], "housing")
        self.assertFalse(payload[0]["needs_change"])


class MechanismStrapAndToleranceTests(unittest.TestCase):
    def test_revolute_hinge_catches_mid_stroke_jam_invisible_at_assembled_pose(self):
        model = smart_actuator_case()
        # 組立状態 (0°) ではハッチと一切干渉しないが、約-35°開いた軌道上 (x = -1..3, z = 28..33) に障害壁を追加する。
        housing = model.parts[0]
        blocker = Feature("overhead_stop_wall", Box((-1.0, 22.0, 28.0), (3.0, 26.0, 33.0)), role="wall")
        jammed_housing = replace(housing, features=(housing.features[0], blocker, *housing.features[1:]))
        # 強度・熱・モーダルを除いて幾何・可動検査だけを高速実行する。
        jammed_model = replace(
            model,
            parts=(jammed_housing, model.parts[1]),
            tolerances=(),
            analyses=Analyses(),
            policy=Policy(voxel_mm=0.5),
        )
        res = build(jammed_model)
        # 0°の組立状態では部品間干渉は起きない。
        interference = next(c for c in res.report["checks"] if c["rule"] == "part_interference")
        self.assertEqual(interference["status"], "pass", interference["message"])
        # しかし可動域検査が回転途中の噛み込みを検出して出力を拒否する。
        motion = next(c for c in res.report["checks"] if c["target"] == "service_hatch_hinge/motion")
        self.assertEqual(motion["status"], "fail", motion["message"])
        self.assertIn("jams against housing", motion["message"])
        self.assertTrue(motion.get("locations"))
        self.assertFalse(res.export_allowed)

    def test_prismatic_slider_passes_free_track_and_catches_track_obstruction(self):
        slider = slider_joint(
            "drawer_slide",
            base="frame",
            part="drawer",
            direction="plus_x",
            runner_min=(4.0, 6.0, 4.0),
            runner_max=(14.0, 14.0, 8.0),
            range_mm=(0.0, 10.0),
            guide_clearance_mm=0.3,
            running_clearance_mm=0.15,
        )
        frame = Part(
            "frame",
            (
                Feature("frame_block", Box((0.0, 0.0, 0.0), (30.0, 20.0, 8.0))),
                *slider.base_features,
            ),
        )
        drawer = Part(
            "drawer",
            (
                Feature("knob", Box((6.0, 7.0, 8.0), (12.0, 13.0, 13.0))),
                *slider.part_features,
            ),
        )
        clean_model = Model(parts=(frame, drawer), joints=(slider.joint,), policy=Policy(voxel_mm=0.5))
        clean_res = build(clean_model)
        motion_ok = next(c for c in clean_res.report["checks"] if c["target"] == "drawer_slide/motion")
        self.assertEqual(motion_ok["status"], "pass", motion_ok["message"])

        # 溝のストローク自体を短く切った部品 (x = 18 mmまで) では、0 mm組立状態では干渉しないが +10 mm移動時に衝突する。
        short_slot = Feature("short_slot", Box((3.6, 5.7, 3.7), (18.0, 14.3, 8.5)), operation="cut")
        blocked_frame = Part("frame", (Feature("frame_block", Box((0.0, 0.0, 0.0), (30.0, 20.0, 8.0))), short_slot))
        blocked_res = build(replace(clean_model, parts=(blocked_frame, drawer)))
        motion_fail = next(c for c in blocked_res.report["checks"] if c["target"] == "drawer_slide/motion")
        self.assertEqual(motion_fail["status"], "fail", motion_fail["message"])
        self.assertFalse(blocked_res.export_allowed)

    def test_strap_hole_catches_overload_and_interlayer_pull_lint(self):
        lug = strap_hole(
            "wrist_strap",
            part="tag",
            wall_coord_mm=20.0,
            pull_direction="plus_x",
            bore_axis="z",
            lateral_center_mm=10.0,
            span=(0.0, 3.6),
            bore_mm=4.0,
            edge_wall_mm=2.4,
            pull_newtons=45.0,
            safety_factor=2.0,
        )
        plan_flat = ManufacturingPlan("flat", Fdm(min_wall_mm=1.2), "profile", Orientation(up="plus_z"))
        tag_feats = (Feature("body", Box((0.0, 0.0, 0.0), (20.0, 20.0, 3.6))), *lug.features)
        ok_model = Model(
            parts=(Part("tag", tag_feats, material="petg", manufacturing=(plan_flat,), adopted="flat"),),
            materials=(TEST_MAT,),
            sweeps=(lug.sweep,),
            strap_holes=(lug.strap_hole,),
            policy=Policy(voxel_mm=0.4),
        )
        self.assertEqual(lint_model(ok_model), [])
        ok_res = build(ok_model)
        self.assertTrue(ok_res.export_allowed, ok_res.report["checks"])

        # +X積層に変えると+X引張が層間剥離方向になり、Linter TS013警告と層間応力超過 (fail) が発生する。
        plan_upright = ManufacturingPlan("upright", Fdm(min_wall_mm=1.2), "profile", Orientation(up="plus_x"))
        upright_model = replace(
            ok_model,
            parts=(Part("tag", tag_feats, material="petg", manufacturing=(plan_upright,), adopted="upright"),),
            strap_holes=(replace(lug.strap_hole, pull_newtons=95.0),),
        )
        codes = {issue.code for issue in lint_model(upright_model)}
        self.assertIn("TS013", codes)
        fail_res = build(upright_model)
        lig_chk = next(c for c in fail_res.report["checks"] if c["target"] == "wrist_strap/ligament")
        self.assertEqual(lig_chk["status"], "fail", lig_chk["message"])

    def test_motor_resonance_and_heat_coupled_tolerance_stackup(self):
        # 固定端を持つ角棒 (24×8×8 mm) で定常熱伝導・モータ共振・熱膨張公差連成を検証する。
        plan = ManufacturingPlan("fdm", Fdm(min_wall_mm=1.2), "profile", Orientation(up="plus_z"))
        part = Part("mount", (Feature("bar", Box((0.0, 0.0, 0.0), (24.0, 8.0, 8.0))),), material="petg", manufacturing=(plan,))
        thermal = ThermalCase(
            id="motor_heat",
            part="mount",
            max_temperature_c=95.0,
            heat_inputs=(HeatInput(Box((18.0, -0.5, -0.5), (24.5, 8.5, 8.5)), watts=0.8),),
            convection=(Convection(Surface(), h_w_per_m2k=15.0, ambient_c=20.0),),
            voxel_mm=2.0,
        )
        # 昇温によりPETG軸 (65e-6 /K) が鋼スリーブ (12e-6 /K) の中で膨張して隙間を詰めるケース。
        seizing_tol = ToleranceFit(
            id="shaft_bush_fit",
            part="mount",
            part_is_outer=False,
            nominal_dimension_mm=25.0,
            nominal_gap_mm=0.14,
            part_tolerance_mm=0.08,
            mate_tolerance_mm=0.02,
            min_gap_mm=0.02,
            reference_temperature_c=20.0,
            thermal_case="motor_heat",
            mate_thermal_expansion_per_k=12e-6,
            source="FDM ±0.08 mm + steel sleeve ±0.02 mm (CTE 12e-6 /K)",
        )
        model = Model(
            parts=(part,),
            materials=(TEST_MAT,),
            tolerances=(seizing_tol,),
            analyses=Analyses(
                thermal=(thermal,),
                modal=(
                    ModalCase(
                        id="motor_vibe",
                        part="mount",
                        supports=(Box((-0.2, -0.5, -0.5), (0.2, 8.5, 8.5)),),
                        min_frequency_hz=100.0,
                        voxel_mm=2.0,
                    ),
                ),
            ),
            policy=Policy(voxel_mm=0.5),
        )
        first = build(model)
        tol_chk = next(c for c in first.report["checks"] if c["rule"] == "dimensional_tolerance")
        self.assertEqual(tol_chk["status"], "fail", tol_chk["message"])
        self.assertIn("thermal shift -", tol_chk["message"])

        # 解かれた第1次固有振動数のすぐ近くにモータ加振周波数を置くと共振リスクでmodalがfailする。
        modal_chk = next(c for c in first.report["checks"] if c["rule"] == "modal")
        solved_hz = float(modal_chk["message"].split("fundamental frequency ")[1].split(" Hz")[0])
        resonant_model = replace(
            model,
            tolerances=(replace(seizing_tol, nominal_gap_mm=0.40),),
            analyses=replace(
                model.analyses,
                modal=(
                    replace(
                        model.analyses.modal[0],
                        excitation_hz=(round(solved_hz * 1.05, 2),),
                        min_resonance_margin=0.20,
                    ),
                ),
            ),
        )
        second = build(resonant_model)
        tol_ok = next(c for c in second.report["checks"] if c["rule"] == "dimensional_tolerance")
        self.assertEqual(tol_ok["status"], "pass", tol_ok["message"])
        res_fail = next(c for c in second.report["checks"] if c["rule"] == "modal")
        self.assertEqual(res_fail["status"], "fail", res_fail["message"])
        self.assertIn("resonates near excitation", res_fail["message"])

    def test_smart_actuator_case_example_passes_strict_lint_and_all_checks(self):
        model = smart_actuator_case()
        self.assertEqual(lint_model(model), [])
        res = build(model)
        self.assertTrue(res.export_allowed, [c for c in res.report["checks"] if c["status"] != "pass"])


if __name__ == "__main__":
    unittest.main()
