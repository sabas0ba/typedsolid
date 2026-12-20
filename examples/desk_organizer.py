"""モジュラデスク・工具オーガナイザの作例 (整理・収納機能 + 転倒安定性・固有振動数・自重G荷重解析)。

42 mmピッチの2×1グリッドベースプレート上に、以下の2つのモジュールを嵌合配置する。
1. `parts_bin` (セル 0,0): 中央仕切り、小物を取り出しやすい指すくいR、45°サポートレスのラベル棚を備えた部品ビン。
2. `tool_stand` (セル 1,0): ニッパ (55 g)、精密ドライバ (18 g)、六角レンチ (8 g) を立てて収納する工具スタンド。

幾何・DFM・分解経路 (`+Z` 引き抜き) に加え、工具をすべて収納した状態での重心・静的転倒角 (`stability` >= 20°)、
工具スタンドの固有振動数 (`modal` >= 400 Hz)、および5G輸送加速度に対する強度・たわみ (`strength`) を検証する。
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

from typedsolid import (
    Analyses,
    Assembly,
    Box,
    Clearance,
    Elastic,
    Fdm,
    Feature,
    Keepout,
    ManufacturingPlan,
    Material,
    ModalCase,
    Model,
    Move,
    Orientation,
    Part,
    Policy,
    StabilityCase,
    Step,
    StructuralCase,
    ToolSlot,
    bevel_edge,
    grid_baseplate,
    grid_bin,
    round_edge,
    tool_slots,
)

PITCH_MM = 42.0
CLEARANCE_MM = 0.25
BASE_STEP_MM = 3.2

PLA = Material(
    id="pla",
    name="PLA",
    source="Prusament PLA Technical Data Sheet (Rev. 2023, rho=1240 kg/m3, E=2300 MPa)",
    allowable_strain=0.015,
    elastic=Elastic(youngs_modulus_mpa=2300.0, poisson_ratio=0.35),
    allowable_stress_mpa=30.0,
    interlayer_allowable_stress_mpa=14.0,
    thermal_conductivity_w_per_mk=0.13,
    density_kg_per_m3=1240.0,
    thermal_expansion_per_k=6.8e-5,
)

FDM_PROCESS = Fdm(min_wall_mm=1.2, overhang_angle_deg=45.0, bridge_max_mm=8.0)
FDM_SOURCE = "0.4 mm nozzle FDM profile, 3 perimeters, upright plus_z without supports"


def _inset_box(bounds: Box, margin_mm: float, height_ratio: float = 0.6) -> Box:
    x0, y0, z0 = bounds.min
    x1, y1, z1 = bounds.max
    return Box(
        (x0 + margin_mm, y0 + margin_mm, z0 + margin_mm),
        (x1 - margin_mm, y1 - margin_mm, z0 + margin_mm + (z1 - z0 - margin_mm) * height_ratio),
    )


def desk_organizer() -> Model:
    """2×1モジュラベースプレート + 仕切り付き小物ビン + 工具スタンドのモデルを返す。"""
    plate = grid_baseplate(
        "plate",
        grid_xy=(2, 1),
        pitch_mm=PITCH_MM,
        floor_mm=2.0,
        rib_height_mm=2.4,
        rib_half_width_mm=1.5,
    )

    pbin = grid_bin(
        "pbin",
        grid_xy=(1, 1),
        pitch_mm=PITCH_MM,
        height_mm=26.0,
        wall_mm=2.4,
        floor_mm=4.2,
        clearance_mm=CLEARANCE_MM,
        base_step_mm=BASE_STEP_MM,
        origin=plate.bin_origin(0, 0),
        dividers_x=1,
        scoop_radius_mm=3.0,
        label_depth_mm=4.2,
        label_thickness_mm=2.2,
    )

    # セル (1, 0) に置くソリッド工具スタンド本体 (45°底面嵌合ステップ + 外周4隅R2.0 + 工具スロット)。
    sx0, sy0, sz0 = plate.bin_origin(1, 0)
    x0, y0 = sx0 + CLEARANCE_MM, sy0 + CLEARANCE_MM
    x1, y1 = sx0 + PITCH_MM - CLEARANCE_MM, sy0 + PITCH_MM - CLEARANCE_MM
    sz1 = sz0 + 32.0

    tools = tool_slots(
        "tools",
        top_mm=sz1,
        attached_to="tool_stand",
        slots=(
            ToolSlot(
                "cutters",
                center=(sx0 + 14.0, sy0 + 21.0),
                section=(11.0, 5.6),
                depth_mm=21.0,
                protrusion_mm=34.0,
                clearance_mm=0.4,
                chamfer_mm=0.8,
                mass_g=55.0,
            ),
            ToolSlot(
                "driver",
                center=(sx0 + 31.0, sy0 + 13.0),
                section=5.0,
                depth_mm=21.0,
                protrusion_mm=32.0,
                clearance_mm=0.4,
                mass_g=18.0,
            ),
            ToolSlot(
                "hex_key",
                center=(sx0 + 31.0, sy0 + 29.0),
                section=3.6,
                depth_mm=19.0,
                protrusion_mm=26.0,
                clearance_mm=0.4,
                mass_g=8.0,
            ),
        ),
    )

    stand_features = (
        Feature("stand_body", Box((x0, y0, sz0), (x1, y1, sz1)), role="base"),
        bevel_edge("stand_step_mx", "y", (x0, sz0), BASE_STEP_MM, (y0 - 0.5, y1 + 0.5), ("plus_x", "plus_z")),
        bevel_edge("stand_step_px", "y", (x1, sz0), BASE_STEP_MM, (y0 - 0.5, y1 + 0.5), ("minus_x", "plus_z")),
        bevel_edge("stand_step_my", "x", (y0, sz0), BASE_STEP_MM, (x0 - 0.5, x1 + 0.5), ("plus_y", "plus_z")),
        bevel_edge("stand_step_py", "x", (y1, sz0), BASE_STEP_MM, (x0 - 0.5, x1 + 0.5), ("minus_y", "plus_z")),
        round_edge("stand_r_mm", "z", (x0, y0), 2.0, (sz0 - 0.5, sz1 + 0.5), ("plus_x", "plus_y")),
        round_edge("stand_r_pm", "z", (x1, y0), 2.0, (sz0 - 0.5, sz1 + 0.5), ("minus_x", "plus_y")),
        round_edge("stand_r_mp", "z", (x0, y1), 2.0, (sz0 - 0.5, sz1 + 0.5), ("plus_x", "minus_y")),
        round_edge("stand_r_pp", "z", (x1, y1), 2.0, (sz0 - 0.5, sz1 + 0.5), ("minus_x", "minus_y")),
        *tools.cuts,
    )

    plan = ManufacturingPlan("upright", FDM_PROCESS, FDM_SOURCE, Orientation(up="plus_z"))
    parts = (
        Part("baseplate", plate.features, material=PLA.id, manufacturing=(plan,), adopted="upright"),
        Part("parts_bin", pbin.features, material=PLA.id, manufacturing=(plan,), adopted="upright"),
        Part("tool_stand", stand_features, material=PLA.id, manufacturing=(plan,), adopted="upright"),
    )

    # 小物ビンの左右2区画に収納物のKeepoutを配置する (ビンと一緒に持ち上がる)。
    compartment_keepouts = tuple(
        Keepout(
            f"screws_lot_{idx}",
            _inset_box(comp, 0.8),
            Clearance(default=0.2),
            attached_to="parts_bin",
        )
        for idx, comp in enumerate(pbin.compartments)
    )

    assembly = Assembly(
        fit_clearance_mm=0.25,
        steps=(
            Step("lift_parts_bin", ("parts_bin",), (Move("plus_z"),)),
            Step("lift_tool_stand", ("tool_stand",), (Move("plus_z"),)),
        ),
    )

    stand_bottom_support = Box((x0 - 1.0, y0 - 1.0, sz0 - 0.2), (x1 + 1.0, y1 + 1.0, sz0 + 0.2))
    plate_cantilever_support = (Box((3.0, 3.0, -0.05), (14.0, PITCH_MM - 3.0, 0.05)),)
    analyses = Analyses(
        structural=(
            StructuralCase(
                id="plate_5g_load",
                part="baseplate",
                supports=plate_cantilever_support,
                safety_factor=2.0,
                max_deflection_mm=2.0,
                acceleration_m_per_s2=(0.0, 0.0, -9.80665 * 5.0),
                voxel_mm=1.0,
            ),
        ),
        modal=(
            ModalCase(
                id="stand_modal",
                part="tool_stand",
                supports=(stand_bottom_support,),
                min_frequency_hz=400.0,
                voxel_mm=1.0,
            ),
        ),
        stability=(
            StabilityCase(
                id="loaded_organizer",
                parts=("baseplate", "parts_bin", "tool_stand"),
                min_tip_angle_deg=20.0,
                payloads=tools.payloads,
                voxel_mm=1.0,
            ),
        ),
    )

    default_rules = Policy().required
    policy = Policy(
        min_feature_mm=1.2,
        voxel_mm=0.5,
        min_neck_mm=1.2,
        required=(*default_rules, "modal", "stability"),
    )

    return Model(
        parts=parts,
        keepouts=(*compartment_keepouts, *tools.keepouts),
        sweeps=tools.sweeps,
        assembly=assembly,
        materials=(PLA,),
        analyses=analyses,
        policy=policy,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(".work/desk_organizer"),
        help="出力先ディレクトリ (既定: .work/desk_organizer)",
    )
    parser.add_argument("--cache-dir", type=Path, default=Path(".work/cache"), help="部品キャッシュ先")
    args = parser.parse_args(argv)

    from typedsolid.cadquery import export

    manifest = export(desk_organizer(), args.output, cache_dir=args.cache_dir, progress=lambda s: print(s, file=sys.stderr))
    print(f"exported {len(manifest['files_sha256'])} files to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
