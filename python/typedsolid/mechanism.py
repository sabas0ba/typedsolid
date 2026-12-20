"""物理機構・ストラップ穴・振動発熱モータマウントの高水準ビルダ。

設計時に見落としやすい可動域途中の干渉 (ヒンジ・スライダ)、ストラップ穴の引きちぎれと層間剥離、
およびモータの発熱・振動共振・熱膨張寸法公差の複合制約を、形状featureと検証宣言の組として一括生成する。
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from .model import (
    Axis,
    Box,
    Clearance,
    Convection,
    Cylinder,
    Direction,
    Feature,
    HeatInput,
    Joint,
    Keepout,
    ModalCase,
    Payload,
    PrismaticJoint,
    Region,
    RevoluteJoint,
    StrapHole,
    Surface,
    Sweep,
    ThermalCase,
    ToleranceFit,
    Vec2,
    Vec3,
    bevel_edge,
    boss,
    hole,
    round_edge,
)

__all__ = [
    "HingeAssembly",
    "MotorMount",
    "SliderAssembly",
    "StrapLug",
    "hinge_joint",
    "motor_mount",
    "slider_joint",
    "strap_hole",
]

_AXES = ("x", "y", "z")


@dataclass(frozen=True)
class StrapLug:
    """ストラップ穴の形状feature、紐通し経路Sweep、および破断・層間剥離検査宣言の組。"""

    features: tuple[Feature, ...]
    sweep: Sweep
    strap_hole: StrapHole


def strap_hole(
    id: str,
    *,
    part: str,
    wall_coord_mm: float,
    pull_direction: Direction,
    bore_axis: Axis,
    lateral_center_mm: float,
    span: Vec2,
    bore_mm: float = 4.0,
    edge_wall_mm: float = 3.0,
    ear_margin_mm: float = 3.0,
    embed_mm: float = 1.0,
    support_chamfer_direction: Direction | None = None,
    pull_newtons: float,
    safety_factor: float = 2.0,
) -> StrapLug:
    """筐体側面から張り出す面取り付きストラップラグ (アイレット耳 + 貫通穴 + 紐通しSweep + StrapHole) を生成する。

    `wall_coord_mm` は筐体外壁の座標、`pull_direction` は外壁からラグが張り出しストラップが引かれる向き、
    `bore_axis` は紐を通す穴の軸 (`pull_direction` に垂直)、`lateral_center_mm` は残り1軸でのラグ中心座標、
    `span` は `bore_axis` 方向のラグ厚さ範囲 `[low, high]` である。
    造形板から浮いた位置にラグを設ける場合は、`support_chamfer_direction` に造形板側 (例: `"minus_z"`) を指定すると
    ラグ下面に45°サポートレス面取りを付与できる。
    """
    pull_axis_name = pull_direction[-1]
    if pull_axis_name == bore_axis:
        raise ValueError("bore_axis must be perpendicular to pull_direction")
    pull_idx = _AXES.index(pull_axis_name)
    bore_idx = _AXES.index(bore_axis)
    lat_idx = 3 - pull_idx - bore_idx
    pull_sign = 1.0 if pull_direction.startswith("plus") else -1.0

    r_bore = bore_mm / 2.0
    protrusion = bore_mm + edge_wall_mm + max(1.0, 0.25 * bore_mm)
    c_pull = wall_coord_mm + pull_sign * (protrusion - edge_wall_mm - r_bore)
    half_width = r_bore + ear_margin_mm
    span_lo, span_hi = float(span[0]), float(span[1])
    if span_hi <= span_lo:
        raise ValueError("span[1] must exceed span[0]")

    p_start = wall_coord_mm - pull_sign * embed_mm
    p_end = wall_coord_mm + pull_sign * protrusion
    low = [0.0, 0.0, 0.0]
    high = [0.0, 0.0, 0.0]
    low[pull_idx], high[pull_idx] = min(p_start, p_end), max(p_start, p_end)
    low[lat_idx], high[lat_idx] = lateral_center_mm - half_width, lateral_center_mm + half_width
    low[bore_idx], high[bore_idx] = span_lo, span_hi

    feats: list[Feature] = [
        Feature(
            f"{id}_ear",
            Box((low[0], low[1], low[2]), (high[0], high[1], high[2])),
            role="mount",
            operation="add",
        )
    ]

    # 外側の2角を丸めてストラップ紐の摩耗と応力集中を抑える。
    corner_r = min(edge_wall_mm * 0.8, half_width * 0.45)
    if corner_r >= 1.2:
        plane = [i for i in range(3) if i != bore_idx]
        inward_pull: Direction = f"{'minus' if pull_sign > 0 else 'plus'}_{pull_axis_name}"  # type: ignore[assignment]
        lat_name = _AXES[lat_idx]
        for tag, lat_edge, inward_lat in (
            ("neg", low[lat_idx], f"plus_{lat_name}"),
            ("pos", high[lat_idx], f"minus_{lat_name}"),
        ):
            edge_pt = [0.0, 0.0]
            toward_pair: list[Direction] = ["plus_x", "plus_y"]
            for slot, idx in enumerate(plane):
                if idx == pull_idx:
                    edge_pt[slot] = p_end
                    toward_pair[slot] = inward_pull
                else:
                    edge_pt[slot] = lat_edge
                    toward_pair[slot] = inward_lat  # type: ignore[assignment]
            feats.append(
                round_edge(
                    f"{id}_round_{tag}",
                    bore_axis,  # type: ignore[arg-type]
                    (edge_pt[0], edge_pt[1]),
                    corner_r,
                    (span_lo - 0.2, span_hi + 0.2),
                    (toward_pair[0], toward_pair[1]),
                )
            )

    # 浮いた耳の下面45°面取り (サポートレス造形用): bore_axis方向の端面を面取りする場合。
    if support_chamfer_direction is not None:
        sup_axis_name = support_chamfer_direction[-1]
        if sup_axis_name == bore_axis:
            chamfer_d = min(protrusion, (span_hi - span_lo) * 0.45)
            if chamfer_d >= 1.2:
                lat_axis: Axis = _AXES[lat_idx]  # type: ignore[assignment]
                c_plane = [i for i in range(3) if i != lat_idx]
                sup_edge = span_lo if support_chamfer_direction.startswith("minus") else span_hi
                inward_bore: Direction = (
                    f"{'plus' if support_chamfer_direction.startswith('minus') else 'minus'}_{bore_axis}"  # type: ignore[assignment]
                )
                inward_pull_dir: Direction = f"{'minus' if pull_sign > 0 else 'plus'}_{pull_axis_name}"  # type: ignore[assignment]
                e_coords = [0.0, 0.0]
                t_dirs: list[Direction] = ["plus_x", "plus_z"]
                for slot, idx in enumerate(c_plane):
                    if idx == pull_idx:
                        e_coords[slot] = p_end
                        t_dirs[slot] = inward_pull_dir
                    else:
                        e_coords[slot] = sup_edge
                        t_dirs[slot] = inward_bore
                feats.append(
                    bevel_edge(
                        f"{id}_bed_bevel",
                        lat_axis,
                        (e_coords[0], e_coords[1]),
                        chamfer_d,
                        (low[lat_idx] - 0.2, high[lat_idx] + 0.2),
                        (t_dirs[0], t_dirs[1]),
                    )
                )

    plane_axes = [i for i in range(3) if i != bore_idx]
    bore_center = (
        (c_pull, lateral_center_mm)
        if plane_axes[0] == pull_idx
        else (lateral_center_mm, c_pull)
    )
    feats.append(
        hole(
            f"{id}_bore",
            bore_axis,
            bore_center,
            bore_mm,
            (span_lo - 0.6, span_hi + 0.6),
        )
    )

    cord_r = max(0.4, bore_mm * 0.35)
    sweep_dir: Direction = f"plus_{bore_axis}"  # type: ignore[assignment]
    cord_sweep = Sweep(
        id=f"{id}_cord_pass",
        direction=sweep_dir,
        shape=Cylinder(
            axis=bore_axis,
            center=bore_center,
            radius=cord_r,
            span=(span_lo - 1.0, span_lo - 0.2),
        ),
        distance_mm=(span_hi - span_lo) + 2.5,
    )

    strap_decl = StrapHole(
        id=id,
        part=part,
        axis=bore_axis,
        center=bore_center,
        bore_mm=bore_mm,
        span=(span_lo, span_hi),
        pull_direction=pull_direction,
        pull_newtons=pull_newtons,
        safety_factor=safety_factor,
    )
    return StrapLug(tuple(feats), cord_sweep, strap_decl)


@dataclass(frozen=True)
class HingeAssembly:
    """回転ヒンジの固定側feature、可動側feature、およびRevolute可動域検査宣言の組。"""

    base_features: tuple[Feature, ...]
    part_features: tuple[Feature, ...]
    joint: Joint


def hinge_joint(
    id: str,
    *,
    base: str,
    part: str,
    axis: Axis,
    pivot: Vec2,
    span: Vec2,
    range_deg: Vec2,
    pin_diameter_mm: float = 3.2,
    barrel_diameter_mm: float = 7.6,
    radial_clearance_mm: float = 0.25,
    axial_clearance_mm: float = 0.35,
    running_clearance_mm: float = 0.2,
    part_central: bool = True,
    base_attach_box: tuple[Vec3, Vec3] | None = None,
    part_attach_box: tuple[Vec3, Vec3] | None = None,
) -> HingeAssembly:
    """3ナックル一体ピン式の回転ヒンジを生成する。

    `part_central=True` (既定) では固定側が両端ナックル (穴)、可動側が中央ナックル+軸ピンを持つ。
    `part_central=False` では固定側が中央ナックル (穴)、可動側が両端ナックルと両端を繋ぐブリッジ軸ピンを持ち、
    平板蓋を裏返してサポートレス造形する場合に適する。
    """
    s0, s1 = float(span[0]), float(span[1])
    total_len = s1 - s0
    if total_len < 6.0:
        raise ValueError("hinge span must be at least 6.0 mm")
    if barrel_diameter_mm <= pin_diameter_mm + 2.0 * radial_clearance_mm + 1.6:
        raise ValueError("barrel_diameter_mm is too small for pin_diameter_mm and min wall thickness")

    outer_len = (total_len - 2.0 * axial_clearance_mm) / 3.0
    mid_lo = s0 + outer_len + axial_clearance_mm
    mid_hi = s1 - outer_len - axial_clearance_mm
    bore_dia = pin_diameter_mm + 2.0 * radial_clearance_mm
    pin_tip_margin = max(0.4, axial_clearance_mm)
    a_idx = _AXES.index(axis)

    def _sliced_boxes(box: tuple[Vec3, Vec3], intervals: Sequence[Vec2], prefix: str) -> list[Feature]:
        out: list[Feature] = []
        for k, (iv0, iv1) in enumerate(intervals):
            lo, hi = list(box[0]), list(box[1])
            lo[a_idx], hi[a_idx] = iv0, iv1
            out.append(Feature(f"{prefix}_{k}", Box((lo[0], lo[1], lo[2]), (hi[0], hi[1], hi[2])), role="mount"))
        return out

    if part_central:
        base_feats: list[Feature] = []
        if base_attach_box is not None:
            base_feats.extend(_sliced_boxes(base_attach_box, ((s0, s0 + outer_len), (s1 - outer_len, s1)), f"{id}_base_bridge"))
        base_feats.extend([
            boss(f"{id}_knuckle_lo", axis, pivot, barrel_diameter_mm, (s0, s0 + outer_len)),
            boss(f"{id}_knuckle_hi", axis, pivot, barrel_diameter_mm, (s1 - outer_len, s1)),
            hole(f"{id}_bore_lo", axis, pivot, bore_dia, (s0 - 0.5, s0 + outer_len + 0.5)),
            hole(f"{id}_bore_hi", axis, pivot, bore_dia, (s1 - outer_len - 0.5, s1 + 0.5)),
        ])
        part_feats: list[Feature] = []
        if part_attach_box is not None:
            part_feats.extend(_sliced_boxes(part_attach_box, ((mid_lo, mid_hi),), f"{id}_part_leaf"))
        part_feats.extend([
            boss(f"{id}_knuckle_mid", axis, pivot, barrel_diameter_mm, (mid_lo, mid_hi)),
            boss(f"{id}_axle_pin", axis, pivot, pin_diameter_mm, (s0 + pin_tip_margin, s1 - pin_tip_margin)),
        ])
    else:
        base_feats = []
        if base_attach_box is not None:
            base_feats.extend(_sliced_boxes(base_attach_box, ((mid_lo, mid_hi),), f"{id}_base_bridge"))
        base_feats.extend([
            boss(f"{id}_knuckle_mid", axis, pivot, barrel_diameter_mm, (mid_lo, mid_hi)),
            hole(f"{id}_bore_mid", axis, pivot, bore_dia, (mid_lo - 0.5, mid_hi + 0.5)),
        ])
        part_feats = []
        if part_attach_box is not None:
            part_feats.extend(_sliced_boxes(part_attach_box, ((s0, s0 + outer_len), (s1 - outer_len, s1)), f"{id}_part_leaf"))
        part_feats.extend([
            boss(f"{id}_knuckle_lo", axis, pivot, barrel_diameter_mm, (s0, s0 + outer_len)),
            boss(f"{id}_knuckle_hi", axis, pivot, barrel_diameter_mm, (s1 - outer_len, s1)),
            boss(f"{id}_axle_pin", axis, pivot, pin_diameter_mm, (s0 + pin_tip_margin, s1 - pin_tip_margin)),
        ])

    joint = Joint(
        id=id,
        part=part,
        base=base,
        kind=RevoluteJoint(
            axis=axis,
            pivot=pivot,
            range_deg=range_deg,
            contact_radius_mm=barrel_diameter_mm / 2.0 + max(radial_clearance_mm, axial_clearance_mm),
        ),
        clearance_mm=running_clearance_mm,
    )
    return HingeAssembly(tuple(base_feats), tuple(part_feats), joint)


@dataclass(frozen=True)
class SliderAssembly:
    """並進スライダの固定側ガイド溝feature、可動側ランナfeature、およびPrismatic可動域検査宣言の組。"""

    base_features: tuple[Feature, ...]
    part_features: tuple[Feature, ...]
    joint: Joint


def slider_joint(
    id: str,
    *,
    base: str,
    part: str,
    direction: Direction,
    runner_min: Vec3,
    runner_max: Vec3,
    range_mm: Vec2,
    guide_clearance_mm: float = 0.25,
    running_clearance_mm: float = 0.15,
    end_stop_margin_mm: float = 0.4,
) -> SliderAssembly:
    """固定側部品にガイド溝を切り、可動側部品にランナ突起とPrismatic Jointを生成する。"""
    if guide_clearance_mm < running_clearance_mm:
        raise ValueError("guide_clearance_mm must be at least running_clearance_mm")
    axis_idx = _AXES.index(direction[-1])
    sign = 1.0 if direction.startswith("plus") else -1.0
    r_min, r_max = float(range_mm[0]), float(range_mm[1])
    d0, d1 = sorted((sign * r_min, sign * r_max))

    slot_lo = [runner_min[i] - guide_clearance_mm for i in range(3)]
    slot_hi = [runner_max[i] + guide_clearance_mm for i in range(3)]
    slot_lo[axis_idx] = runner_min[axis_idx] + d0 - end_stop_margin_mm
    slot_hi[axis_idx] = runner_max[axis_idx] + d1 + end_stop_margin_mm

    base_feats = (
        Feature(
            f"{id}_guide_slot",
            Box((slot_lo[0], slot_lo[1], slot_lo[2]), (slot_hi[0], slot_hi[1], slot_hi[2])),
            role="mount",
            operation="cut",
        ),
    )
    part_feats = (
        Feature(
            f"{id}_runner",
            Box(runner_min, runner_max),
            role="mount",
            operation="add",
        ),
    )
    joint = Joint(
        id=id,
        part=part,
        base=base,
        kind=PrismaticJoint(direction=direction, range_mm=(r_min, r_max)),
        clearance_mm=running_clearance_mm,
    )
    return SliderAssembly(base_feats, part_feats, joint)


@dataclass(frozen=True)
class MotorMount:
    """モータ固定の穴feature、Keepout、シャフトSweep、質量Payload、定常熱ケース、共振回避モーダルケース、熱連成寸法公差の組。"""

    features: tuple[Feature, ...]
    keepout: Keepout
    shaft_sweep: Sweep
    payload: Payload
    thermal_case: ThermalCase
    modal_case: ModalCase
    pilot_tolerance: ToleranceFit


def motor_mount(
    id: str,
    *,
    part: str,
    axis: Axis,
    center: Vec2,
    mount_face_mm: float,
    wall_thickness_mm: float,
    motor_into_direction: Direction,
    body_size_mm: Vec3,
    mass_g: float,
    pilot_diameter_mm: float,
    pilot_nominal_gap_mm: float,
    shaft_diameter_mm: float,
    shaft_protrusion_mm: float,
    bolt_offsets_mm: Sequence[Vec2],
    bolt_hole_mm: float,
    supports: Sequence[Region],
    rated_rpm: float,
    harmonics: Sequence[int] = (1, 2),
    min_frequency_hz: float,
    min_resonance_margin: float = 0.25,
    heat_watts: float,
    ambient_c: float,
    convection_h_w_per_m2k: float,
    max_temperature_c: float,
    part_tolerance_mm: float,
    pilot_boss_tolerance_mm: float,
    min_pilot_gap_mm: float,
    max_pilot_gap_mm: float | None,
    motor_boss_cte_per_k: float,
    tolerance_source: str,
    clearance_mm: float = 0.5,
    voxel_mm: float | None = None,
    thermal_voxel_mm: float | None = None,
    modal_voxel_mm: float | None = None,
) -> MotorMount:
    """発熱・振動するモータの取付穴、干渉Keepout、シャフトSweep、重心Payload、定常熱伝導ケース、
    回転数高調波との共振回避モーダルケース、および熱膨張連成インロー寸法公差を一括生成する。
    """
    if motor_into_direction[-1] != axis:
        raise ValueError("motor_into_direction must align with motor shaft axis")
    if rated_rpm <= 0.0:
        raise ValueError("rated_rpm must be positive")

    a_idx = _AXES.index(axis)
    plane = [i for i in range(3) if i != a_idx]
    into_sign = 1.0 if motor_into_direction.startswith("plus") else -1.0
    # モータ本体は mount_face_mm から motor_into_direction 側に置かれ、シャフトは逆向きに壁を貫通する。
    wall_other = mount_face_mm - into_sign * wall_thickness_mm
    cut_lo = min(mount_face_mm, wall_other) - 0.6
    cut_hi = max(mount_face_mm, wall_other) + 0.6

    pilot_bore_mm = pilot_diameter_mm + pilot_nominal_gap_mm
    feats: list[Feature] = [
        hole(f"{id}_pilot_bore", axis, center, pilot_bore_mm, (cut_lo, cut_hi)),
    ]
    for idx, (du, dv) in enumerate(bolt_offsets_mm):
        feats.append(
            hole(
                f"{id}_bolt_{idx}",
                axis,
                (center[0] + du, center[1] + dv),
                bolt_hole_mm,
                (cut_lo, cut_hi),
            )
        )

    # モータ本体Keepout (取付面からclearance_mm + 0.1 mm離して置き、AtKeepoutのreach内で熱入力面を拾う)
    ko_lo = [0.0, 0.0, 0.0]
    ko_hi = [0.0, 0.0, 0.0]
    face_standoff = clearance_mm + 0.2
    p0 = mount_face_mm + into_sign * face_standoff
    p1 = p0 + into_sign * body_size_mm[a_idx]
    ko_lo[a_idx], ko_hi[a_idx] = min(p0, p1), max(p0, p1)
    for slot, idx in enumerate(plane):
        half = body_size_mm[idx] / 2.0
        ko_lo[idx] = center[slot] - half
        ko_hi[idx] = center[slot] + half

    keepout = Keepout(
        id=f"{id}_body",
        shape=Box((ko_lo[0], ko_lo[1], ko_lo[2]), (ko_hi[0], ko_hi[1], ko_hi[2])),
        clearance_mm=Clearance(default=clearance_mm),
        attached_to=part,
    )

    shaft_out_dir: Direction = f"{'minus' if into_sign > 0 else 'plus'}_{axis}"  # type: ignore[assignment]
    s_start = mount_face_mm
    s_end = mount_face_mm - into_sign * 0.5
    shaft_sweep = Sweep(
        id=f"{id}_shaft",
        direction=shaft_out_dir,
        shape=Cylinder(
            axis=axis,
            center=center,
            radius=shaft_diameter_mm / 2.0,
            span=(min(s_start, s_end), max(s_start, s_end)),
        ),
        distance_mm=wall_thickness_mm + shaft_protrusion_mm,
    )

    com = (
        0.5 * (ko_lo[0] + ko_hi[0]),
        0.5 * (ko_lo[1] + ko_hi[1]),
        0.5 * (ko_lo[2] + ko_hi[2]),
    )
    payload = Payload(id=f"{id}_mass", mass_g=mass_g, center=com)

    # 熱入力領域: 取付平面 (mount_face_mm) の露出面だけを選ぶ薄いboxとし、小径ボルト穴側面の階段近似揺らぎを含めない。
    pad_lo = [0.0, 0.0, 0.0]
    pad_hi = [0.0, 0.0, 0.0]
    pad_lo[a_idx] = mount_face_mm - 0.15
    pad_hi[a_idx] = mount_face_mm + 0.15
    for slot, idx in enumerate(plane):
        half = max(body_size_mm[idx] * 0.5, pilot_bore_mm * 0.75)
        pad_lo[idx] = center[slot] - half
        pad_hi[idx] = center[slot] + half
    mount_pad = Box((pad_lo[0], pad_lo[1], pad_lo[2]), (pad_hi[0], pad_hi[1], pad_hi[2]))

    thermal = ThermalCase(
        id=f"{id}_thermal",
        part=part,
        max_temperature_c=max_temperature_c,
        heat_inputs=(HeatInput(mount_pad, heat_watts),),
        convection=(Convection(Surface(), convection_h_w_per_m2k, ambient_c),),
        voxel_mm=voxel_mm if thermal_voxel_mm is None else thermal_voxel_mm,
    )

    base_hz = rated_rpm / 60.0
    excitations = tuple(round(base_hz * int(h), 4) for h in harmonics if int(h) > 0)
    modal = ModalCase(
        id=f"{id}_modal",
        part=part,
        supports=tuple(supports),
        min_frequency_hz=min_frequency_hz,
        excitation_hz=excitations,
        min_resonance_margin=min_resonance_margin,
        voxel_mm=voxel_mm if modal_voxel_mm is None else modal_voxel_mm,
    )

    pilot_tol = ToleranceFit(
        id=f"{id}_pilot_fit",
        part=part,
        part_is_outer=True,
        nominal_dimension_mm=pilot_diameter_mm,
        nominal_gap_mm=pilot_nominal_gap_mm,
        part_tolerance_mm=part_tolerance_mm,
        mate_tolerance_mm=pilot_boss_tolerance_mm,
        min_gap_mm=min_pilot_gap_mm,
        max_gap_mm=max_pilot_gap_mm,
        reference_temperature_c=ambient_c,
        thermal_case=thermal.id,
        mate_thermal_expansion_per_k=motor_boss_cte_per_k,
        source=tolerance_source,
    )
    return MotorMount(
        features=tuple(feats),
        keepout=keepout,
        shaft_sweep=shaft_sweep,
        payload=payload,
        thermal_case=thermal,
        modal_case=modal,
        pilot_tolerance=pilot_tol,
    )
