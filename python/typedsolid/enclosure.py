"""実用的な筐体形状を少ない記述で組み立てる高水準helper。

生成するのはすべて既存の軸平行IR primitive (Box, Cylinder, Fillet, Chamfer) の組であり、
OCCTの面番号や辺選択には一切依存しない。TypedSolidのBoolean規則「全addの和から全cutの和を
引く」に従い、box_shellは空洞のcutを使わず床と4枚の壁のaddで構成する。そのため内角の丸み・
面取りや内部の台座・リブを追加しても空洞のcutに消されない。
"""

from collections.abc import Mapping, Sequence
import math
from typing import Literal

from .model import (
    Axis, Box, Direction, Feature, Vec2, Vec3, bevel_edge, inner_chamfer, inner_fillet, round_edge,
)
from .transform import Placement

__all__ = ["box_shell", "mating_lip", "standoff_gussets", "vent_slits"]

_CUT_MARGIN_MM = 0.5
_AXES: tuple[Axis, Axis, Axis] = ("x", "y", "z")


def _local_extents(size_mm: Vec3, open_face: Direction) -> Vec3:
    """世界座標の外形寸法 size_mm に対応する、open_face を +Z とした局所座標の寸法。"""
    matrix = Placement(z_dir=open_face).matrix()
    # 直交整数行列の逆行列は転置。各局所軸方向の長さは |R^T · size_mm|。
    return (
        abs(matrix[0][0] * size_mm[0] + matrix[1][0] * size_mm[1] + matrix[2][0] * size_mm[2]),
        abs(matrix[0][1] * size_mm[0] + matrix[1][1] * size_mm[1] + matrix[2][1] * size_mm[2]),
        abs(matrix[0][2] * size_mm[0] + matrix[1][2] * size_mm[1] + matrix[2][2] * size_mm[2]),
    )


def box_shell(
    size_mm: Vec3,
    wall_mm: float,
    floor_mm: float | None = None,
    *,
    origin: Vec3 = (0.0, 0.0, 0.0),
    open_face: Direction = "plus_z",
    outer_radius_mm: float = 0.0,
    inner_radius_mm: float = 0.0,
    bottom_chamfer_mm: float = 0.0,
    floor_fillet_mm: float = 0.0,
    floor_chamfer_mm: float = 0.0,
    prefix: str = "",
) -> tuple[Feature, ...]:
    """一面が開いた直方体シェル (床 + 4壁) と、任意の角丸め・面取りを生成する。

    open_faceは開口が向く方向 (既定は+Zで上開きの底箱、-Zなら下開きの蓋箱)。
    outer_radius_mmは外周4縦辺の丸め (cut)、inner_radius_mmは内周4縦隅の丸み (add)、
    bottom_chamfer_mmは底面外周4辺の45°面取り (cut、FDMの造形板側の辺に適する)、
    floor_fillet_mmまたはfloor_chamfer_mmは床と壁の内角4辺の丸みまたは45°面取り (add)。
    """
    floor = wall_mm if floor_mm is None else floor_mm
    if wall_mm <= 0.0 or floor <= 0.0:
        raise ValueError("wall_mm and floor_mm must be positive")
    for name, value in (
        ("outer_radius_mm", outer_radius_mm),
        ("inner_radius_mm", inner_radius_mm),
        ("bottom_chamfer_mm", bottom_chamfer_mm),
        ("floor_fillet_mm", floor_fillet_mm),
        ("floor_chamfer_mm", floor_chamfer_mm),
    ):
        if value < 0.0:
            raise ValueError(f"{name} must not be negative")
    if floor_fillet_mm > 0.0 and floor_chamfer_mm > 0.0:
        raise ValueError("specify at most one of floor_fillet_mm and floor_chamfer_mm")

    lx, ly, lz = _local_extents(size_mm, open_face)
    if lx <= 2.0 * wall_mm or ly <= 2.0 * wall_mm:
        raise ValueError("shell width and length must exceed 2 * wall_mm")
    if lz <= floor:
        raise ValueError("shell height must exceed floor_mm")
    cavity_x = lx - 2.0 * wall_mm
    cavity_y = ly - 2.0 * wall_mm
    if 2.0 * inner_radius_mm > min(cavity_x, cavity_y):
        raise ValueError("inner_radius_mm exceeds half of the inner cavity span")
    if 2.0 * outer_radius_mm > min(lx, ly):
        raise ValueError("outer_radius_mm exceeds half of the outer shell span")
    if bottom_chamfer_mm > min(lx / 2.0, ly / 2.0, lz):
        raise ValueError("bottom_chamfer_mm exceeds the shell dimensions")
    floor_seam = max(floor_fillet_mm, floor_chamfer_mm)
    if floor_seam > min(cavity_x / 2.0, cavity_y / 2.0, lz - floor):
        raise ValueError("floor inner seam size exceeds the inner cavity dimensions")

    tag = f"{prefix}_" if prefix and not prefix.endswith("_") else prefix
    features: list[Feature] = [
        Feature(f"{tag}floor", Box((0.0, 0.0, 0.0), (lx, ly, floor)), "base"),
        Feature(f"{tag}left", Box((0.0, 0.0, 0.0), (wall_mm, ly, lz)), "wall"),
        Feature(f"{tag}right", Box((lx - wall_mm, 0.0, 0.0), (lx, ly, lz)), "wall"),
        Feature(f"{tag}front", Box((0.0, 0.0, 0.0), (lx, wall_mm, lz)), "wall"),
        Feature(f"{tag}back", Box((0.0, ly - wall_mm, 0.0), (lx, ly, lz)), "wall"),
    ]

    if outer_radius_mm > 0.0:
        z_cut = (-_CUT_MARGIN_MM, lz + _CUT_MARGIN_MM)
        corners: tuple[tuple[str, Vec2, tuple[Direction, Direction]], ...] = (
            ("fl", (0.0, 0.0), ("plus_x", "plus_y")),
            ("fr", (lx, 0.0), ("minus_x", "plus_y")),
            ("bl", (0.0, ly), ("plus_x", "minus_y")),
            ("br", (lx, ly), ("minus_x", "minus_y")),
        )
        for suffix, edge, toward in corners:
            features.append(round_edge(f"{tag}outer_round_{suffix}", "z", edge, outer_radius_mm, z_cut, toward))

    if inner_radius_mm > 0.0:
        z_in = (floor, lz)
        inner_corners: tuple[tuple[str, Vec2, tuple[Direction, Direction]], ...] = (
            ("fl", (wall_mm, wall_mm), ("plus_x", "plus_y")),
            ("fr", (lx - wall_mm, wall_mm), ("minus_x", "plus_y")),
            ("bl", (wall_mm, ly - wall_mm), ("plus_x", "minus_y")),
            ("br", (lx - wall_mm, ly - wall_mm), ("minus_x", "minus_y")),
        )
        for suffix, edge, toward in inner_corners:
            features.append(inner_fillet(f"{tag}inner_round_{suffix}", "z", edge, inner_radius_mm, z_in, toward))

    if bottom_chamfer_mm > 0.0:
        x_cut = (-_CUT_MARGIN_MM, lx + _CUT_MARGIN_MM)
        y_cut = (-_CUT_MARGIN_MM, ly + _CUT_MARGIN_MM)
        features.extend((
            bevel_edge(f"{tag}bottom_bevel_front", "x", (0.0, 0.0), bottom_chamfer_mm, x_cut, ("plus_y", "plus_z")),
            bevel_edge(f"{tag}bottom_bevel_back", "x", (ly, 0.0), bottom_chamfer_mm, x_cut, ("minus_y", "plus_z")),
            bevel_edge(f"{tag}bottom_bevel_left", "y", (0.0, 0.0), bottom_chamfer_mm, y_cut, ("plus_x", "plus_z")),
            bevel_edge(f"{tag}bottom_bevel_right", "y", (lx, 0.0), bottom_chamfer_mm, y_cut, ("minus_x", "plus_z")),
        ))

    if floor_seam > 0.0:
        maker = inner_fillet if floor_fillet_mm > 0.0 else inner_chamfer
        kind = "fillet" if floor_fillet_mm > 0.0 else "chamfer"
        inset_x = (wall_mm + inner_radius_mm, lx - wall_mm - inner_radius_mm)
        inset_y = (wall_mm + inner_radius_mm, ly - wall_mm - inner_radius_mm)
        if inset_x[1] > inset_x[0]:
            features.extend((
                maker(f"{tag}floor_{kind}_front", "x", (wall_mm, floor), floor_seam, inset_x, ("plus_y", "plus_z")),
                maker(f"{tag}floor_{kind}_back", "x", (ly - wall_mm, floor), floor_seam, inset_x, ("minus_y", "plus_z")),
            ))
        if inset_y[1] > inset_y[0]:
            features.extend((
                maker(f"{tag}floor_{kind}_left", "y", (wall_mm, floor), floor_seam, inset_y, ("plus_x", "plus_z")),
                maker(f"{tag}floor_{kind}_right", "y", (lx - wall_mm, floor), floor_seam, inset_y, ("minus_x", "plus_z")),
            ))

    if open_face == "plus_z" and origin == (0.0, 0.0, 0.0):
        return tuple(features)
    raw = Placement(z_dir=open_face)
    rotated_box = raw.shape(Box((0.0, 0.0, 0.0), (lx, ly, lz)))
    assert isinstance(rotated_box, Box)
    placed = Placement(
        origin=(
            origin[0] - rotated_box.min[0],
            origin[1] - rotated_box.min[1],
            origin[2] - rotated_box.min[2],
        ),
        z_dir=open_face,
    )
    return placed.features(features)


def _subtract_intervals(span: Vec2, gaps: Sequence[Vec2]) -> list[Vec2]:
    """区間 span から複数の開区間 gaps を除いた残りの閉区間列。"""
    segments = [span]
    for low, high in sorted(gaps):
        if high <= low:
            raise ValueError(f"cutout interval ({low}, {high}) must have low < high")
        next_segments: list[Vec2] = []
        for s0, s1 in segments:
            if high <= s0 or low >= s1:
                next_segments.append((s0, s1))
                continue
            if low > s0:
                next_segments.append((s0, low))
            if high < s1:
                next_segments.append((high, s1))
        segments = next_segments
    return [seg for seg in segments if seg[1] - seg[0] >= 1e-3]


def mating_lip(
    outer_mm: Vec2,
    z_mm: float,
    wall_mm: float,
    lip_mm: float,
    height_mm: float,
    *,
    gap_mm: float,
    origin_xy: Vec2 = (0.0, 0.0),
    direction: Literal["minus_z", "plus_z"] = "minus_z",
    corner_relief_mm: float = 0.0,
    cutouts: Mapping[Direction, Sequence[Vec2]] | None = None,
    gusset_mm: float = 0.0,
    prefix: str = "lip",
) -> tuple[Feature, ...]:
    """上下筐体の嵌合段差 (lip) を4辺のaddセグメントとして生成する。

    outer_mmは相手部品の外形 (x幅, y幅)、wall_mmは相手部品の壁厚、gap_mmは壁内面との隙間
    (Assembly.fit_clearance_mm以上を取る)、lip_mmはlip自身の肉厚、height_mmは差し込み深さ。
    corner_relief_mmを外周からの距離として与えると四隅のネジ柱等を避けて手前で止める。
    cutoutsに辺の向き ("minus_y", "plus_y", "minus_x", "plus_x") ごとの切り欠き区間を与えると、
    snap fitの梁やコネクタ開口の位置を避けて分割する。gusset_mm > 0では根元の内側に45°の
    面取りリブを添え、正立造形での支持と接合部の剛性を補う。
    """
    if wall_mm <= 0.0 or lip_mm <= 0.0 or height_mm <= 0.0:
        raise ValueError("wall_mm, lip_mm, and height_mm must be positive")
    if gap_mm < 0.0 or corner_relief_mm < 0.0 or gusset_mm < 0.0:
        raise ValueError("gap_mm, corner_relief_mm, and gusset_mm must not be negative")
    if direction not in ("minus_z", "plus_z"):
        raise ValueError(f"direction must be 'minus_z' or 'plus_z'; got {direction!r}")
    if gusset_mm > height_mm:
        raise ValueError("gusset_mm must not exceed height_mm")

    x0, y0 = origin_xy
    sx, sy = outer_mm
    inset = wall_mm + gap_mm
    if sx <= 2.0 * (inset + lip_mm) or sy <= 2.0 * (inset + lip_mm):
        raise ValueError("outer_mm is too small for wall_mm + gap_mm + lip_mm")
    end_offset = max(inset, corner_relief_mm)
    x_span = (x0 + end_offset, x0 + sx - end_offset)
    y_span = (y0 + end_offset, y0 + sy - end_offset)
    if x_span[1] <= x_span[0] or y_span[1] <= y_span[0]:
        raise ValueError("corner_relief_mm leaves no room for lip segments")

    z_span = (z_mm - height_mm, z_mm) if direction == "minus_z" else (z_mm, z_mm + height_mm)
    gusset_z_dir: Direction = "minus_z" if direction == "minus_z" else "plus_z"
    gaps_by_side = cutouts or {}
    unknown = set(gaps_by_side) - {"minus_y", "plus_y", "minus_x", "plus_x"}
    if unknown:
        raise ValueError(f"cutouts keys must be planar directions; got {sorted(unknown)}")

    tag = f"{prefix}_" if prefix and not prefix.endswith("_") else prefix
    sides: tuple[tuple[Direction, str, Axis, Vec2, Vec2, float, Direction], ...] = (
        ("minus_y", "front", "x", x_span, (y0 + inset, y0 + inset + lip_mm), y0 + inset + lip_mm, "plus_y"),
        ("plus_y", "back", "x", x_span, (y0 + sy - inset - lip_mm, y0 + sy - inset), y0 + sy - inset - lip_mm, "minus_y"),
        ("minus_x", "left", "y", y_span, (x0 + inset, x0 + inset + lip_mm), x0 + inset + lip_mm, "plus_x"),
        ("plus_x", "right", "y", y_span, (x0 + sx - inset - lip_mm, x0 + sx - inset), x0 + sx - inset - lip_mm, "minus_x"),
    )

    out: list[Feature] = []
    for side_dir, label, along_axis, span, cross, inner_coord, inward_dir in sides:
        pieces = _subtract_intervals(span, gaps_by_side.get(side_dir, ()))
        for idx, seg in enumerate(pieces):
            suffix = f"{label}_{idx}" if len(pieces) > 1 else label
            if along_axis == "x":
                box = Box((seg[0], cross[0], z_span[0]), (seg[1], cross[1], z_span[1]))
            else:
                box = Box((cross[0], seg[0], z_span[0]), (cross[1], seg[1], z_span[1]))
            out.append(Feature(f"{tag}{suffix}", box, "wall"))
            if gusset_mm > 0.0:
                out.append(
                    inner_chamfer(
                        f"{tag}{suffix}_gusset",
                        along_axis,
                        (inner_coord, z_mm),
                        gusset_mm,
                        seg,
                        (inward_dir, gusset_z_dir),
                        role="rib",
                    )
                )
    return tuple(out)


def vent_slits(
    bounds: Box,
    *,
    through_axis: Axis = "z",
    pattern_axis: Axis = "x",
    count: int,
    width_mm: float,
    pitch_mm: float,
    min_rib_mm: float = 1.2,
    prefix: str = "vent",
) -> tuple[Feature, ...]:
    """指定範囲 bounds の中央に等間隔で並ぶ通気スリット (cut box列) を生成する。

    through_axisは壁を貫通する軸、pattern_axisはスリットを並べる軸。隣り合うスリットの間の
    桟の幅 (pitch_mm - width_mm) が min_rib_mm を下回るか、全体の幅が bounds をはみ出す場合は
    ValueErrorを送出する。
    """
    if through_axis not in _AXES or pattern_axis not in _AXES or through_axis == pattern_axis:
        raise ValueError("through_axis and pattern_axis must be distinct axes")
    if isinstance(count, bool) or count < 1:
        raise ValueError("count must be at least 1")
    if width_mm <= 0.0 or (count > 1 and pitch_mm <= 0.0):
        raise ValueError("width_mm and pitch_mm must be positive")
    if min_rib_mm < 0.0:
        raise ValueError("min_rib_mm must not be negative")
    if count > 1 and pitch_mm - width_mm < min_rib_mm - 1e-9:
        raise ValueError(
            f"{prefix}: rib width {pitch_mm - width_mm:.4g} mm is below min_rib_mm ({min_rib_mm} mm)"
        )

    p_idx = _AXES.index(pattern_axis)
    total = width_mm + (count - 1) * pitch_mm
    available = bounds.max[p_idx] - bounds.min[p_idx]
    if total > available + 1e-9:
        raise ValueError(f"{prefix}: total slit span {total:.4g} mm exceeds bounds ({available:.4g} mm)")

    center = 0.5 * (bounds.min[p_idx] + bounds.max[p_idx])
    start = center - 0.5 * total
    tag = f"{prefix}_" if prefix and not prefix.endswith("_") else prefix
    out: list[Feature] = []
    for idx in range(count):
        low = list(bounds.min)
        high = list(bounds.max)
        low[p_idx] = start + idx * pitch_mm
        high[p_idx] = low[p_idx] + width_mm
        out.append(Feature(f"{tag}{idx}", Box((low[0], low[1], low[2]), (high[0], high[1], high[2])), operation="cut"))
    return tuple(out)


def standoff_gussets(
    center: Vec2,
    base_z_mm: float,
    boss_diameter_mm: float,
    size_mm: float | Vec2,
    *,
    thickness_mm: float = 1.6,
    directions: Sequence[Direction] = ("minus_x", "plus_x", "minus_y", "plus_y"),
    prefix: str = "gusset",
) -> tuple[Feature, ...]:
    """Z軸円柱台座 (boss) の根元を床へつなぐ三角形リブ (Chamfer) を生成する。

    リブの縦の根元面を円柱内部の弦の位置まで食い込ませるため、円筒面とリブの間に三日月状の隙間が
    残らない。size_mmは外周から外側へ張り出す長さと高さ (単一値なら等脚、2値なら (径方向, 高さ))。
    """
    if boss_diameter_mm <= 0.0 or thickness_mm <= 0.0:
        raise ValueError("boss_diameter_mm and thickness_mm must be positive")
    if thickness_mm >= boss_diameter_mm:
        raise ValueError("thickness_mm must be smaller than boss_diameter_mm")
    if isinstance(size_mm, (int, float)) and not isinstance(size_mm, bool):
        radial_mm, height_mm = float(size_mm), float(size_mm)
    elif isinstance(size_mm, tuple) and len(size_mm) == 2:
        radial_mm, height_mm = float(size_mm[0]), float(size_mm[1])
    else:
        raise ValueError("size_mm must be a float or (radial_mm, height_mm)")
    if radial_mm <= 0.0 or height_mm <= 0.0:
        raise ValueError("gusset radial_mm and height_mm must be positive")

    radius = 0.5 * boss_diameter_mm
    half_t = 0.5 * thickness_mm
    chord_r = math.sqrt(radius * radius - half_t * half_t)
    embed_r = max(0.0, chord_r - min(0.2, 0.25 * chord_r))
    leg_r = (radius - embed_r) + radial_mm
    cx, cy = center
    tag = f"{prefix}_" if prefix and not prefix.endswith("_") else prefix

    out: list[Feature] = []
    for direction in directions:
        if direction == "plus_x":
            feat = inner_chamfer(
                f"{tag}plus_x", "y", (cx + embed_r, base_z_mm), (leg_r, height_mm),
                (cy - half_t, cy + half_t), ("plus_x", "plus_z"), role="rib",
            )
        elif direction == "minus_x":
            feat = inner_chamfer(
                f"{tag}minus_x", "y", (cx - embed_r, base_z_mm), (leg_r, height_mm),
                (cy - half_t, cy + half_t), ("minus_x", "plus_z"), role="rib",
            )
        elif direction == "plus_y":
            feat = inner_chamfer(
                f"{tag}plus_y", "x", (cy + embed_r, base_z_mm), (leg_r, height_mm),
                (cx - half_t, cx + half_t), ("plus_y", "plus_z"), role="rib",
            )
        elif direction == "minus_y":
            feat = inner_chamfer(
                f"{tag}minus_y", "x", (cy - embed_r, base_z_mm), (leg_r, height_mm),
                (cx - half_t, cx + half_t), ("minus_y", "plus_z"), role="rib",
            )
        else:
            raise ValueError(f"standoff_gussets directions must be planar; got {direction!r}")
        out.append(feat)
    return tuple(out)
