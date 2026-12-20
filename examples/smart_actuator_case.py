"""モータ駆動スマートアクチュエータ筐体の作例。

1つのモデルで次の先見的検証を統合する:
- `hinge_joint` (`mechanism_motion`): 0°〜-90°の全開閉角度にわたるサービスハッチの回転干渉・動作隙間・軸受係合検査
- `strap_hole` (`strap_strength`): 65 N引張荷重に対するランヤードラグの貫通径、引き抜き・曲げ破断、積層方向剥離検査
- `motor_mount` (`thermal`, `modal`, `dimensional_tolerance`): 1.8 W発熱の定常熱伝導、3600 RPM (60/120 Hz) 共振回避、
  およびFEM昇温と製造公差を重ね合わせたインロー嵌合隙間検証
- `Fdm` (`print_feasibility`, `support_free`): サポート体積比上限、閉塞サポート除去アクセス、初層密着面積の検証
"""

from __future__ import annotations

from pathlib import Path

from typedsolid import (
    Analyses,
    Box,
    Elastic,
    Fdm,
    Feature,
    ManufacturingPlan,
    Material,
    Model,
    Orientation,
    Part,
    Policy,
    StabilityCase,
    hinge_joint,
    motor_mount,
    strap_hole,
)

PETG = Material(
    id="petg",
    name="PETG (Prusament PETG)",
    source="Prusament PETG Technical Data Sheet (2024) & layered tensile test",
    allowable_strain=0.03,
    elastic=Elastic(youngs_modulus_mpa=2100.0, poisson_ratio=0.38),
    allowable_stress_mpa=42.0,
    interlayer_allowable_stress_mpa=20.0,
    thermal_conductivity_w_per_mk=0.20,
    density_kg_per_m3=1270.0,
    thermal_expansion_per_k=60e-6,
)

FDM_PROCESS = Fdm(
    min_wall_mm=1.6,
    overhang_angle_deg=45.0,
    bridge_max_mm=6.0,
    max_support_ratio=0.05,
    min_support_access_mm=4.0,
    min_bed_area_mm2=200.0,
)


def smart_actuator_case() -> Model:
    hinge = hinge_joint(
        "service_hatch_hinge",
        base="housing",
        part="hatch",
        axis="y",
        pivot=(4.6, 22.0),
        span=(16.6, 31.4),
        range_deg=(-90.0, 0.0),
        pin_diameter_mm=3.2,
        barrel_diameter_mm=9.2,
        radial_clearance_mm=0.30,
        axial_clearance_mm=0.40,
        running_clearance_mm=0.25,
        part_central=False,
        base_attach_box=((0.0, 16.6, 14.5), (9.2, 31.4, 22.0)),
        part_attach_box=None,
    )

    lanyard = strap_hole(
        "lanyard_lug",
        part="housing",
        wall_coord_mm=0.0,
        pull_direction="minus_y",
        bore_axis="z",
        lateral_center_mm=28.0,
        span=(0.0, 4.0),
        bore_mm=4.2,
        edge_wall_mm=3.2,
        ear_margin_mm=3.4,
        pull_newtons=65.0,
        safety_factor=2.0,
    )

    # 背面の剛性スパイン外壁 (-X面, x = 0) を機体フレームへの固定面とする。
    spine_mount_support = Box((-0.15, 2.0, 0.5), (0.15, 46.0, 14.0))
    motor = motor_mount(
        "drive_motor",
        part="housing",
        axis="z",
        center=(33.0, 24.0),
        mount_face_mm=3.2,
        wall_thickness_mm=3.2,
        motor_into_direction="plus_z",
        body_size_mm=(28.0, 28.0, 15.0),
        mass_g=85.0,
        pilot_diameter_mm=16.0,
        pilot_nominal_gap_mm=0.24,
        shaft_diameter_mm=5.0,
        shaft_protrusion_mm=8.0,
        bolt_offsets_mm=((-10.5, -10.5), (10.5, -10.5), (-10.5, 10.5), (10.5, 10.5)),
        bolt_hole_mm=3.4,
        supports=(spine_mount_support,),
        rated_rpm=3600.0,
        harmonics=(1, 2),
        min_frequency_hz=150.0,
        min_resonance_margin=0.20,
        heat_watts=0.45,
        ambient_c=25.0,
        convection_h_w_per_m2k=12.0,
        max_temperature_c=75.0,
        part_tolerance_mm=0.12,
        pilot_boss_tolerance_mm=0.03,
        min_pilot_gap_mm=0.05,
        max_pilot_gap_mm=0.50,
        motor_boss_cte_per_k=23e-6,
        tolerance_source="0.4 mm FDM PETG bore tolerance ±0.12 mm + CNC Al 6061 motor boss ±0.03 mm (CTE 23e-6 /K)",
        clearance_mm=0.6,
        modal_voxel_mm=1.6,
    )

    housing_features = (
        Feature("outer_body", Box((0.0, 0.0, 0.0), (58.0, 48.0, 21.8)), role="base"),
        *lanyard.features[:-1],
        *hinge.base_features[:-1],
        Feature("inner_cavity", Box((9.2, 2.4, 3.2), (55.6, 45.6, 23.0)), operation="cut"),
        Feature("hinge_shelf_lo", Box((-0.5, -0.5, 14.6), (9.4, 21.55, 23.0)), operation="cut"),
        Feature("hinge_shelf_hi", Box((-0.5, 26.45, 14.6), (9.4, 48.5, 23.0)), operation="cut"),
        lanyard.features[-1],
        hinge.base_features[-1],
        *motor.features,
    )

    hatch_features = (
        Feature("hatch_main", Box((9.8, 0.0, 22.4), (58.0, 48.0, 26.6)), role="wall"),
        Feature("hatch_wing_lo", Box((0.0, 0.0, 22.0), (9.8, 21.26, 26.6)), role="mount"),
        Feature("hatch_wing_hi", Box((0.0, 26.74, 22.0), (9.8, 48.0, 26.6)), role="mount"),
        *hinge.part_features,
    )

    housing_plan = ManufacturingPlan(
        id="fdm_upright",
        process=FDM_PROCESS,
        orientation=Orientation(up="plus_z"),
        source="0.4 mm nozzle PETG profile (0.2 mm layer, 45 deg overhang, 6 mm bridge)",
    )
    hatch_plan = ManufacturingPlan(
        id="fdm_top_down",
        process=FDM_PROCESS,
        orientation=Orientation(up="minus_z"),
        source="0.4 mm nozzle PETG profile, lid printed top-face down on build plate",
    )

    default_req = Policy().required
    policy = Policy(
        min_feature_mm=1.2,
        voxel_mm=0.4,
        min_neck_mm=1.6,
        required=(
            *default_req,
            "print_feasibility",
            "mechanism_motion",
            "strap_strength",
            "dimensional_tolerance",
            "thermal",
            "modal",
            "stability",
        ),
    )

    stability = StabilityCase(
        id="actuator_resting_stability",
        parts=("housing", "hatch"),
        min_tip_angle_deg=25.0,
        payloads=(motor.payload,),
        voxel_mm=0.8,
    )

    return Model(
        parts=(
            Part("housing", housing_features, material="petg", manufacturing=(housing_plan,), adopted="fdm_upright"),
            Part("hatch", hatch_features, material="petg", manufacturing=(hatch_plan,), adopted="fdm_top_down"),
        ),
        keepouts=(motor.keepout,),
        sweeps=(lanyard.sweep, motor.shaft_sweep),
        materials=(PETG,),
        joints=(hinge.joint,),
        strap_holes=(lanyard.strap_hole,),
        tolerances=(motor.pilot_tolerance,),
        analyses=Analyses(
            thermal=(motor.thermal_case,),
            modal=(motor.modal_case,),
            stability=(stability,),
        ),
        policy=policy,
    )


if __name__ == "__main__":
    from typedsolid.cadquery import export

    out = Path(".work/smart-actuator-case")
    manifest = export(smart_actuator_case(), out, cache_dir=Path(".work/cache"))
    print(f"exported {len(manifest['files_sha256'])} files to {out}")
