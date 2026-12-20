"""Arduino UNO R4 WiFiを90°回転して収める、薄肉 (1.8 mm) の上下2部品筐体。

高水準helper (box_shell、mating_lip、vent_slits)、部品catalogの90°回転配置、
M3熱圧入インサートと蓋の座ぐり (counterbore) 締結、底面外周と床内角の45°面取り、および4h格子
(2.0 mm) より薄い1.8 mm壁に対する壁要素の定常熱伝導解析を組み合わせた実用作例である。

基板外形・非対称4穴位置・PCB板厚・全高はcatalogの公式datasheet値を使う。USB-C開口の位置と
プラグ寸法、ネジ・インサート寸法、印刷機・材料定数、発熱条件はこの作例が定めた説明用の値であり、
特定製品の保証値ではない。
"""

from typedsolid import (
    Analyses, Assembly, AtKeepout, Box, Clearance, Convection, Elastic, Fdm, Feature, HeatInput, InsertSpec,
    ManufacturingPlan, Material, Milling, Model, Move, Orientation, Part, PlugSource, Policy, Release, ScrewSpec, Step,
    Surface, Sweep, ThermalCase, board, box_shell, connector_opening, mating_lip, screw_fixing, vent_slits,
)

UNO = board("arduino_uno_r4_wifi")
TURN_DEG = 90
WALL_MM = 1.8
FLOOR_MM = 1.8
BOARD_Z_MM = 6.8
PCB_MM = UNO.pcb_thickness_mm or 1.0
BOARD_HEIGHT_MM = UNO.height()

SPAN_X, SPAN_Y = UNO.size_xy(TURN_DEG)
OUTER_X = 74.0
OUTER_Y = 90.0
ORIGIN = ((OUTER_X - SPAN_X) / 2.0, (OUTER_Y - SPAN_Y) / 2.0, BOARD_Z_MM)
BASE_HEIGHT_MM = BOARD_Z_MM + BOARD_HEIGHT_MM + 3.7
LID_MM = 3.5
COUNTERBORE_DEPTH_MM = 1.5

POST_DIAMETER_MM = 8.2
POST_INSET_MM = 5.2
POST_CENTERS = {
    "fl": (POST_INSET_MM, POST_INSET_MM),
    "fr": (OUTER_X - POST_INSET_MM, POST_INSET_MM),
    "bl": (POST_INSET_MM, OUTER_Y - POST_INSET_MM),
    "br": (OUTER_X - POST_INSET_MM, OUTER_Y - POST_INSET_MM),
}

POLICY = Policy(
    min_feature_mm=0.6,
    voxel_mm=0.5,
    min_neck_mm=1.2,
    required=(*Policy().required, "thermal"),
)

FDM_PROCESS = Fdm(min_wall_mm=1.2, overhang_angle_deg=45.0, bridge_max_mm=12.0)
PROCESS_SOURCE = "example 0.4 mm nozzle FDM profile (45 deg overhang, 12 mm bridge)"
BASE_FDM = ManufacturingPlan("fdm", FDM_PROCESS, PROCESS_SOURCE)
# 比較用の3軸切削案。内角はR2.0に丸めてあるが、下穴や横開口で工具条件を比較する。
BASE_MILLING = ManufacturingPlan(
    "milling",
    Milling(
        min_wall_mm=1.2,
        tool_diameter_mm=3.0,
        tool_length_mm=25.0,
        additional_setups=(Orientation("minus_y"),),
    ),
    "example 3 mm flat endmill comparison plan",
)
# 蓋は天面を造形板に置く裏返し姿勢を採用する。座ぐり穴とlipがすべて上を向き支持材が不要になる。
LID_UPSIDE_DOWN = ManufacturingPlan(
    "fdm_upside_down", FDM_PROCESS, PROCESS_SOURCE, orientation=Orientation("minus_z"),
)
LID_UPRIGHT = ManufacturingPlan("fdm_upright", FDM_PROCESS, PROCESS_SOURCE)

MATERIAL = Material(
    "petg_example",
    "example PETG",
    "illustrative constants for typedsolid example, not a vendor datasheet",
    elastic=Elastic(youngs_modulus_mpa=2100.0, poisson_ratio=0.38),
    allowable_stress_mpa=35.0,
    interlayer_allowable_stress_mpa=14.0,
    thermal_conductivity_w_per_mk=0.19,
)

LID_SCREW = ScrewSpec(
    "m3x8_socket",
    "example M3 socket head cap screw",
    length_mm=8.0,
    major_mm=3.0,
    head_mm=5.5,
    through_mm=3.4,
    driver_mm=5.0,
)
LID_INSERT = InsertSpec(
    "m3x4_insert",
    "example M3 heat-set insert",
    hole_mm=4.0,
    length_mm=4.0,
)
BOARD_SCREW = ScrewSpec(
    "m2_5x5_pan",
    "example M2.5 self-tapping screw",
    length_mm=5.0,
    major_mm=2.5,
    head_mm=4.5,
    through_mm=2.8,
    driver_mm=3.5,
    pilot_mm=2.0,
)
OPEN_LID = Step("open_lid", ("lid",), (Move("plus_z"),))


def uno_r4_enclosure() -> Model:
    """90°回転したUNO R4 WiFiを収める薄肉2部品筐体。採用した製造案ですべての必須ruleを通る。"""
    base_shell = box_shell(
        (OUTER_X, OUTER_Y, BASE_HEIGHT_MM),
        wall_mm=WALL_MM,
        floor_mm=FLOOR_MM,
        outer_radius_mm=2.0,
        inner_radius_mm=2.0,
        bottom_chamfer_mm=0.6,
        floor_chamfer_mm=1.0,
    )

    lid_fixings = [
        screw_fixing(
            f"lid_{name}",
            LID_SCREW,
            base="base",
            clamp=("lid",),
            direction="minus_z",
            center=center,
            seat_mm=BASE_HEIGHT_MM + LID_MM - COUNTERBORE_DEPTH_MM,
            joint_mm=BASE_HEIGHT_MM,
            counterbore_mm=5.8,
            counterbore_from_mm=BASE_HEIGHT_MM + LID_MM,
            min_engagement_mm=3.5,
            min_boss_wall_mm=1.4,
            tip_clearance_mm=1.0,
            boss_diameter_mm=POST_DIAMETER_MM,
            boss_from_mm=FLOOR_MM - 0.5,
            insert=LID_INSERT,
            release=Release(),
        )
        for name, center in POST_CENTERS.items()
    ]

    mount_centers = UNO.mount_centers(ORIGIN, turn_deg=TURN_DEG)
    board_boss_mm = 6.4
    board_fixings = [
        screw_fixing(
            f"pcb_{idx}",
            BOARD_SCREW,
            base="base",
            clamp=(),
            direction="minus_z",
            center=center,
            seat_mm=BOARD_Z_MM + PCB_MM,
            joint_mm=BOARD_Z_MM,
            min_engagement_mm=3.0,
            min_boss_wall_mm=1.4,
            tip_clearance_mm=0.8,
            boss_diameter_mm=board_boss_mm,
            boss_from_mm=FLOOR_MM - 0.5,
            release=Release(OPEN_LID.id),
            clamp_keepouts=("uno",),
        )
        for idx, center in enumerate(mount_centers)
    ]

    # 90°回転後、基板の短辺が手前 (-Y) に向く。手前壁にUSB-C用の開口を設ける。
    front_edge_y = UNO.edge_position("minus_y", ORIGIN, turn_deg=TURN_DEG)
    usb_c = connector_opening(
        "usb_c",
        "base",
        "minus_y",
        center=(ORIGIN[0] + 19.0, BOARD_Z_MM + PCB_MM + 1.8),
        plug_mm=(9.0, 3.4),
        plug_span=(WALL_MM - 0.5, front_edge_y),
        wall_span=(-1.0, WALL_MM + 1.0),
        clearance_mm=0.5,
        source=PlugSource("other", "illustrative USB-C overmold envelope for rotated UNO R4 example"),
    )

    base = Part(
        "base",
        base_shell
        + (usb_c.feature,)
        + tuple(feat for fixing in lid_fixings + board_fixings for feat in fixing.base_features),
        material=MATERIAL.id,
        manufacturing=(BASE_FDM, BASE_MILLING),
        adopted=BASE_FDM.id,
    )

    lid_panel = box_shell(
        (OUTER_X, OUTER_Y, LID_MM),
        wall_mm=WALL_MM,
        floor_mm=LID_MM - 0.01,
        origin=(0.0, 0.0, BASE_HEIGHT_MM),
        open_face="minus_z",
        outer_radius_mm=2.0,
        bottom_chamfer_mm=0.6,
        prefix="lid",
    )
    lid_cuts = tuple(feat for feat in lid_panel if feat.operation == "cut")

    lid = Part(
        "lid",
        (Feature("lid_plate", Box((0.0, 0.0, BASE_HEIGHT_MM), (OUTER_X, OUTER_Y, BASE_HEIGHT_MM + LID_MM)), "base"),)
        + lid_cuts
        + mating_lip(
            (OUTER_X, OUTER_Y),
            BASE_HEIGHT_MM,
            wall_mm=WALL_MM,
            lip_mm=2.0,
            height_mm=2.5,
            gap_mm=0.4,
            corner_relief_mm=10.5,
        )
        + tuple(feat for fixing in lid_fixings for feat in fixing.clamp_features)
        + vent_slits(
            Box((18.0, 24.0, BASE_HEIGHT_MM - 0.5), (OUTER_X - 18.0, OUTER_Y - 24.0, BASE_HEIGHT_MM + LID_MM + 0.5)),
            through_axis="z",
            pattern_axis="x",
            count=5,
            width_mm=2.5,
            pitch_mm=5.0,
            min_rib_mm=1.5,
        ),
        material=MATERIAL.id,
        manufacturing=(LID_UPSIDE_DOWN, LID_UPRIGHT),
        adopted=LID_UPSIDE_DOWN.id,
    )

    keepout = UNO.keepout(
        "uno",
        ORIGIN,
        clearance=Clearance(default=0.5, minus_z=0.0),
        attached_to="base",
        turn_deg=TURN_DEG,
    )
    lift_board = Sweep("uno_lift", "plus_z", keepout="uno", after_step=OPEN_LID.id)

    outside_faces = (
        Box((-0.1, -1.0, -1.0), (0.1, OUTER_Y + 1.0, BASE_HEIGHT_MM + 1.0)),
        Box((OUTER_X - 0.1, -1.0, -1.0), (OUTER_X + 0.1, OUTER_Y + 1.0, BASE_HEIGHT_MM + 1.0)),
        Box((-1.0, -0.1, -1.0), (OUTER_X + 1.0, 0.1, BASE_HEIGHT_MM + 1.0)),
        Box((-1.0, OUTER_Y - 0.1, -1.0), (OUTER_X + 1.0, OUTER_Y + 0.1, BASE_HEIGHT_MM + 1.0)),
        Box((-1.0, -1.0, -0.1), (OUTER_X + 1.0, OUTER_Y + 1.0, 0.1)),
    )
    thermal = ThermalCase(
        "uno_heat",
        "base",
        max_temperature_c=60.0,
        heat_inputs=(HeatInput(AtKeepout("uno"), 0.06),),
        convection=tuple(Convection(region, 10.0, 25.0) for region in outside_faces)
        + (Convection(Surface(), 5.0, 38.0),),
    )

    return Model(
        parts=(base, lid),
        keepouts=(keepout,),
        policy=POLICY,
        assembly=Assembly(steps=(OPEN_LID,), fit_clearance_mm=0.2),
        sweeps=(lift_board, usb_c.sweep) + tuple(fixing.sweep for fixing in lid_fixings + board_fixings),
        fasteners=tuple(fixing.fastener for fixing in lid_fixings + board_fixings),
        materials=(MATERIAL,),
        connectors=(usb_c.connector,),
        analyses=Analyses(thermal=(thermal,)),
    )
