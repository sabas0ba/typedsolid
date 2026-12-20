"""追加物理シミュレーション (自重・加速度、熱弾性連成、固有振動数、重心・転倒安定性) と整理・収納機能の検証。"""

from dataclasses import replace
import json
from pathlib import Path
import re
import tempfile
import unittest

from examples.desk_organizer import desk_organizer
from typedsolid import (
    Analyses,
    Assembly,
    Box,
    Elastic,
    Fdm,
    Feature,
    FixedTemperature,
    ManufacturingPlan,
    Material,
    ModalCase,
    Model,
    Molding,
    Move,
    Orientation,
    Part,
    Payload,
    Policy,
    StabilityCase,
    Step,
    StructuralCase,
    ThermalCase,
    _native,
    cable_comb,
    grid_baseplate,
    grid_bin,
    lint_model,
    lint_python_source,
    tool_slots,
)
from typedsolid.cadquery import build, write_viewer_figure

TEST_MATERIAL = Material(
    "test_mat",
    "test polymer",
    "Datasheet Rev 1 (test fixture)",
    elastic=Elastic(youngs_modulus_mpa=1000.0, poisson_ratio=0.0),
    allowable_stress_mpa=100.0,
    interlayer_allowable_stress_mpa=40.0,
    thermal_conductivity_w_per_mk=1.0,
    density_kg_per_m3=1250.0,
    thermal_expansion_per_k=1e-4,
)
MOLDED_PLAN = ManufacturingPlan("molded", Molding(min_wall_mm=0.5, max_wall_mm=100.0), "Molding guideline Rev 1")
FDM_PLAN = ManufacturingPlan(
    "upright",
    Fdm(min_wall_mm=1.2, overhang_angle_deg=45.0, bridge_max_mm=8.0),
    "0.4 mm FDM test profile",
    Orientation(up="plus_z"),
)


def _by_target(result, target: str) -> dict:
    return next(c for c in result.report["checks"] if c["target"] == target)


class SimulationTests(unittest.TestCase):
    def test_ir_v15_new_simulation_fields_round_trip_and_reject_v14(self):
        part = Part("bar", (Feature("body", Box((0, 0, 0), (20, 6, 6))),), material="test_mat", manufacturing=(MOLDED_PLAN,))
        end0 = Box((-0.1, -1.0, -1.0), (0.1, 10.0, 10.0))
        analyses = Analyses(
            structural=(
                StructuralCase(
                    "grav_therm",
                    "bar",
                    supports=(end0,),
                    safety_factor=1.5,
                    max_deflection_mm=1.0,
                    acceleration_m_per_s2=(0.0, 0.0, -9.80665),
                    thermal_case="warm",
                    reference_temperature_c=20.0,
                ),
            ),
            thermal=(
                ThermalCase("warm", "bar", max_temperature_c=100.0, fixed_temperatures=(FixedTemperature(end0, 60.0),)),
            ),
            modal=(ModalCase("vibe", "bar", supports=(end0,), min_frequency_hz=200.0),),
            stability=(
                StabilityCase(
                    "tip",
                    parts=("bar",),
                    min_tip_angle_deg=15.0,
                    payloads=(Payload("weight", 12.5, (10.0, 3.0, 8.0)),),
                ),
            ),
        )
        policy = Policy(voxel_mm=1.0, required=(*Policy().required, "thermal", "modal", "stability"))
        model = Model((part,), materials=(TEST_MATERIAL,), analyses=analyses, policy=policy)
        raw = model.to_json()
        restored = Model.from_json(raw)
        self.assertEqual(restored.to_json(), raw)

        # schema_version 14 は v15 で追加した密度・線膨張係数・modal・stability・体積力を受理しない。
        v14 = json.loads(raw)
        v14["schema_version"] = 14
        with self.assertRaises(ValueError):
            _native.normalize_model(json.dumps(v14))

    def test_modal_and_thermo_elastic_and_viewer_mode_shape_from_python(self):
        part = Part("bar", (Feature("body", Box((0, 0, 0), (48, 12, 12))),), material="test_mat", manufacturing=(MOLDED_PLAN,))
        end0 = Box((-0.1, -1.0, -1.0), (0.1, 20.0, 20.0))
        analyses = Analyses(
            thermal=(
                ThermalCase(
                    "grad",
                    "bar",
                    max_temperature_c=120.0,
                    fixed_temperatures=(
                        FixedTemperature(Box((-1.0, -1.0, -0.1), (49.0, 13.0, 0.1)), 20.0),
                        FixedTemperature(Box((-1.0, -1.0, 11.9), (49.0, 13.0, 12.1)), 70.0),
                    ),
                    voxel_mm=2.0,
                ),
            ),
            structural=(
                StructuralCase(
                    "warp_and_grav",
                    "bar",
                    supports=(end0,),
                    safety_factor=1.5,
                    max_deflection_mm=2.0,
                    acceleration_m_per_s2=(0.0, 0.0, -50.0),
                    thermal_case="grad",
                    reference_temperature_c=20.0,
                    voxel_mm=2.0,
                ),
            ),
            modal=(ModalCase("vibe", "bar", supports=(end0,), min_frequency_hz=500.0, voxel_mm=2.0),),
        )
        model = Model(
            (part,),
            materials=(TEST_MATERIAL,),
            analyses=analyses,
            policy=Policy(voxel_mm=1.0, required=(*Policy().required, "thermal", "modal")),
        )
        result = build(model)
        self.assertEqual(_by_target(result, "vibe/frequency")["status"], "pass")
        self.assertEqual(_by_target(result, "warp_and_grav/deflection")["status"], "pass")
        self.assertTrue(any(f["quantity"] == "mode_shape" for f in result.fields))

        with tempfile.TemporaryDirectory(dir=".work") as root:
            html = write_viewer_figure(result, Path(root) / "viewer.html").read_text(encoding="utf-8")
        data = json.loads(re.search(r'id="viewer-data">(.*?)</script>', html, re.S).group(1))
        mode_field = next(f for f in data["fields"] if f["quantity"] == "mode_shape")
        self.assertEqual(mode_field["unit"], "rel")
        self.assertGreater(mode_field["maximum"], 0.9)


class StorageAndOrganizerTests(unittest.TestCase):
    def test_stackable_grid_bins_and_cable_comb_pass_dfm_and_sweeps(self):
        lower = grid_bin(
            "low",
            grid_xy=(1, 1),
            pitch_mm=42.0,
            height_mm=22.0,
            wall_mm=2.4,
            floor_mm=4.2,
            base_step_mm=3.2,
            dividers_y=1,
            scoop_radius_mm=2.8,
        )
        upper = grid_bin(
            "top",
            grid_xy=(1, 1),
            pitch_mm=42.0,
            height_mm=18.0,
            wall_mm=2.4,
            floor_mm=4.2,
            base_step_mm=3.2,
            origin=lower.stack_origin,
            label_depth_mm=4.0,
            label_thickness_mm=2.2,
        )
        comb = cable_comb(
            "comb",
            slot_count=3,
            cable_diameter_mm=4.0,
            pitch_mm=10.0,
            height_mm=12.0,
            origin=(50.0, 4.0, 0.0),
        )
        parts = (
            Part("lower_bin", lower.features, material="test_mat", manufacturing=(FDM_PLAN,), adopted="upright"),
            Part("upper_bin", upper.features, material="test_mat", manufacturing=(FDM_PLAN,), adopted="upright"),
            Part("cable_comb", comb.features, material="test_mat", manufacturing=(FDM_PLAN,), adopted="upright"),
        )
        assembly = Assembly(fit_clearance_mm=0.2, steps=(Step("unstack_upper", ("upper_bin",), (Move("plus_z"),)),))
        model = Model(
            parts=parts,
            sweeps=comb.sweeps,
            assembly=assembly,
            materials=(TEST_MATERIAL,),
            policy=Policy(min_feature_mm=0.8, voxel_mm=0.5, min_neck_mm=1.2),
        )
        result = build(model)
        self.assertTrue(
            result.export_allowed,
            [c for c in result.report["checks"] if c.get("adopted", True) and c["status"] != "pass"],
        )

    def test_desk_organizer_example_passes_all_rules_and_strict_lint(self):
        model = desk_organizer()
        py_issues = lint_python_source(
            Path("examples/desk_organizer.py").read_text(encoding="utf-8"),
            "examples/desk_organizer.py",
        )
        ir_issues = lint_model(model)
        self.assertEqual([*py_issues, *ir_issues], [])

        with tempfile.TemporaryDirectory(dir=".work") as cache_root:
            result = build(model, cache_dir=cache_root)
            self.assertTrue(
                result.export_allowed,
                [c for c in result.report["checks"] if c.get("adopted", True) and c["status"] != "pass"],
            )
            tip = _by_target(result, "loaded_organizer/tipping")
            self.assertEqual(tip["status"], "pass", tip["message"])
            self.assertIn("payloads", tip["message"])
            vibe = _by_target(result, "stand_modal/frequency")
            self.assertEqual(vibe["status"], "pass", vibe["message"])
            grav_def = _by_target(result, "plate_5g_load/deflection")
            self.assertEqual(grav_def["status"], "pass", grav_def["message"])

            # 極端に重い偏心荷重を追加すると stability が fail し export を拒否することを確かめる。
            overloaded = replace(
                model,
                analyses=replace(
                    model.analyses,
                    stability=(
                        replace(
                            model.analyses.stability[0],
                            payloads=(
                                *model.analyses.stability[0].payloads,
                                Payload("lead_brick", 2000.0, (95.0, 21.0, 80.0)),
                            ),
                        ),
                    ),
                ),
            )
            bad_result = build(overloaded, cache_dir=cache_root)
            self.assertFalse(bad_result.export_allowed)
            self.assertEqual(_by_target(bad_result, "loaded_organizer/tipping")["status"], "fail")


if __name__ == "__main__":
    unittest.main()
