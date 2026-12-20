"""整理・収納 (モジュラグリッドビン、ベースプレート、工具スタンド、ケーブルコーム) 向けの高水準builder。

すべてのbuilderはTypedSolidの「全addの和から全cutの和を差し引く」順序非依存Booleanに従い、
仕切り板・指すくいR・45°ラベル棚・底面段差を内腔cutで消さずに加算壁面で構築する。
また、`up="plus_z"` のFDM積層でサポートなし (`support_free`) で造形できるよう、
底面嵌合ステップやラベル棚の下部はすべて45°以下の `Chamfer` で勾配を付ける。
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

from .model import (
    Axis,
    Box,
    Clearance,
    Cylinder,
    Direction,
    Feature,
    Keepout,
    Payload,
    Sweep,
    Vec2,
    Vec3,
    bevel_edge,
    hole,
    inner_chamfer,
    inner_fillet,
    round_edge,
)

__all__ = [
    "CableComb",
    "GridBaseplate",
    "GridBin",
    "ToolOrganizer",
    "ToolSlot",
    "cable_comb",
    "grid_baseplate",
    "grid_bin",
    "tool_slots",
]

_AXES = "xyz"


@dataclass(frozen=True)
class GridBin:
    """モジュラグリッド収納ビンの生成結果。"""

    features: tuple[Feature, ...]
    outer_bounds: Box
    compartments: tuple[Box, ...]
    stack_origin: Vec3


@dataclass(frozen=True)
class GridBaseplate:
    """モジュラグリッドベースプレートの生成結果。"""

    features: tuple[Feature, ...]
    outer_bounds: Box
    pitch_mm: float
    grid_xy: tuple[int, int]
    seat_z_mm: float

    def bin_origin(self, gx: int, gy: int) -> Vec3:
        """セル `(gx, gy)` にビンを嵌合配置する原点座標を返す。"""
        if not (0 <= gx < self.grid_xy[0] and 0 <= gy < self.grid_xy[1]):
            raise ValueError(f"cell ({gx}, {gy}) is outside grid {self.grid_xy}")
        x0, y0, _ = self.outer_bounds.min
        return (x0 + gx * self.pitch_mm, y0 + gy * self.pitch_mm, self.seat_z_mm)


@dataclass(frozen=True)
class ToolSlot:
    """工具・文具・測定器1本分の収納スロット仕様。

    `section` が単一floatなら円筒穴 (直径mm)、2要素tupleなら矩形穴 `(幅, 奥行)` (mm) とする。
    `mass_g` を与えると、収納状態の工具重心に `Payload` を自動生成し `StabilityCase` に渡せる。
    """

    id: str
    center: Vec2
    section: float | Vec2
    depth_mm: float
    protrusion_mm: float = 40.0
    clearance_mm: float = 0.4
    chamfer_mm: float = 0.8
    mass_g: float | None = None


@dataclass(frozen=True)
class ToolOrganizer:
    """工具スロット群の生成結果 (穴cut、工具Keepout、抜き出しSweep、転倒解析用Payload)。"""

    cuts: tuple[Feature, ...]
    keepouts: tuple[Keepout, ...]
    sweeps: tuple[Sweep, ...]
    payloads: tuple[Payload, ...]


@dataclass(frozen=True)
class CableComb:
    """ケーブル整理コームの生成結果。"""

    features: tuple[Feature, ...]
    sweeps: tuple[Sweep, ...]
    outer_bounds: Box


def grid_bin(
    id_prefix: str,
    *,
    grid_xy: tuple[int, int] = (1, 1),
    pitch_mm: float = 42.0,
    height_mm: float,
    wall_mm: float = 1.8,
    floor_mm: float = 3.6,
    clearance_mm: float = 0.25,
    base_step_mm: float = 2.4,
    origin: Vec3 = (0.0, 0.0, 0.0),
    dividers_x: int = 0,
    dividers_y: int = 0,
    divider_wall_mm: float | None = None,
    divider_top_inset_mm: float = 3.2,
    scoop_radius_mm: float = 0.0,
    label_depth_mm: float = 0.0,
    label_thickness_mm: float = 1.8,
    outer_radius_mm: float = 2.0,
) -> GridBin:
    """モジュラグリッド規格の収納ビンを構築する。

    - 外周は隣り合うビン同士が干渉しないよう各辺 `clearance_mm` だけ縮める。
    - `base_step_mm > 0` のとき底面4辺を45°で面取りし、`grid_baseplate` や下段ビンの開口へ
      サポートなし造形 (`support_free`) のまま嵌合させる。底角の肉厚低下を防ぐため内底にも45°面取りを補う。
    - `dividers_x`, `dividers_y` で内部を `(dividers_x + 1) × (dividers_y + 1)` 区画に仕切る。
    - `scoop_radius_mm > 0` で各区画の手前 (`-Y`) 底角に小物を取り出しやすい指すくいRを付ける。
    - `label_depth_mm > 0` で上縁手前 (`-Y`) に45°勾配付きのラベル貼り付け棚を付ける。
    """
    gx, gy = grid_xy
    if gx < 1 or gy < 1:
        raise ValueError("grid_xy must be at least (1, 1)")
    if pitch_mm <= 0 or height_mm <= 0 or wall_mm <= 0 or floor_mm <= 0:
        raise ValueError("pitch_mm, height_mm, wall_mm, and floor_mm must be positive")
    if clearance_mm < 0 or base_step_mm < 0:
        raise ValueError("clearance_mm and base_step_mm must be non-negative")
    if base_step_mm > 0 and floor_mm < base_step_mm + 0.8:
        raise ValueError("floor_mm must be at least base_step_mm + 0.8 mm to preserve bottom corner thickness")
    if dividers_x < 0 or dividers_y < 0:
        raise ValueError("dividers_x and dividers_y must be non-negative")

    x0 = origin[0] + clearance_mm
    y0 = origin[1] + clearance_mm
    x1 = origin[0] + gx * pitch_mm - clearance_mm
    y1 = origin[1] + gy * pitch_mm - clearance_mm
    z0 = origin[2]
    z1 = z0 + height_mm

    ix0, ix1 = x0 + wall_mm, x1 - wall_mm
    iy0, iy1 = y0 + wall_mm, y1 - wall_mm
    iz0 = z0 + floor_mm
    if ix1 - ix0 <= 2.0 or iy1 - iy0 <= 2.0 or z1 - iz0 <= 2.0:
        raise ValueError("bin interior dimensions are too small for the requested wall/floor thickness")

    div_t = wall_mm if divider_wall_mm is None else divider_wall_mm
    if div_t <= 0:
        raise ValueError("divider_wall_mm must be positive")
    div_z1 = z1 - max(0.0, divider_top_inset_mm)
    if (dividers_x > 0 or dividers_y > 0) and div_z1 <= iz0 + 1.0:
        raise ValueError("divider height is too small; increase height_mm or reduce divider_top_inset_mm")

    feats: list[Feature] = [
        Feature(f"{id_prefix}_floor", Box((x0, y0, z0), (x1, y1, iz0)), role="base"),
        Feature(f"{id_prefix}_wall_mx", Box((x0, y0, iz0), (ix0, y1, z1)), role="wall"),
        Feature(f"{id_prefix}_wall_px", Box((ix1, y0, iz0), (x1, y1, z1)), role="wall"),
        Feature(f"{id_prefix}_wall_my", Box((ix0, y0, iz0), (ix1, iy0, z1)), role="wall"),
        Feature(f"{id_prefix}_wall_py", Box((ix0, iy1, iz0), (ix1, y1, z1)), role="wall"),
    ]

    # 底面4辺の45°嵌合ステップと、肉厚を保つ内底4辺の45°ハンチ。
    if base_step_mm > 0:
        s = base_step_mm
        feats.extend([
            bevel_edge(f"{id_prefix}_step_mx", "y", (x0, z0), s, (y0 - 0.5, y1 + 0.5), ("plus_x", "plus_z")),
            bevel_edge(f"{id_prefix}_step_px", "y", (x1, z0), s, (y0 - 0.5, y1 + 0.5), ("minus_x", "plus_z")),
            bevel_edge(f"{id_prefix}_step_my", "x", (y0, z0), s, (x0 - 0.5, x1 + 0.5), ("plus_y", "plus_z")),
            bevel_edge(f"{id_prefix}_step_py", "x", (y1, z0), s, (x0 - 0.5, x1 + 0.5), ("minus_y", "plus_z")),
            inner_chamfer(f"{id_prefix}_haunch_mx", "y", (ix0, iz0), s, (iy0, iy1), ("plus_x", "plus_z"), role="rib"),
            inner_chamfer(f"{id_prefix}_haunch_px", "y", (ix1, iz0), s, (iy0, iy1), ("minus_x", "plus_z"), role="rib"),
            inner_chamfer(f"{id_prefix}_haunch_my", "x", (iy0, iz0), s, (ix0, ix1), ("plus_y", "plus_z"), role="rib"),
            inner_chamfer(f"{id_prefix}_haunch_py", "x", (iy1, iz0), s, (ix0, ix1), ("minus_y", "plus_z"), role="rib"),
        ])

    if outer_radius_mm > 0:
        r = outer_radius_mm
        z_cut = (z0 - 0.5, z1 + 0.5)
        feats.extend([
            round_edge(f"{id_prefix}_out_mm", "z", (x0, y0), r, z_cut, ("plus_x", "plus_y")),
            round_edge(f"{id_prefix}_out_pm", "z", (x1, y0), r, z_cut, ("minus_x", "plus_y")),
            round_edge(f"{id_prefix}_out_mp", "z", (x0, y1), r, z_cut, ("plus_x", "minus_y")),
            round_edge(f"{id_prefix}_out_pp", "z", (x1, y1), r, z_cut, ("minus_x", "minus_y")),
        ])
        ri = r - wall_mm
        if ri >= 1.2:
            feats.extend([
                inner_fillet(f"{id_prefix}_in_mm", "z", (ix0, iy0), ri, (iz0, z1), ("plus_x", "plus_y")),
                inner_fillet(f"{id_prefix}_in_pm", "z", (ix1, iy0), ri, (iz0, z1), ("minus_x", "plus_y")),
                inner_fillet(f"{id_prefix}_in_mp", "z", (ix0, iy1), ri, (iz0, z1), ("plus_x", "minus_y")),
                inner_fillet(f"{id_prefix}_in_pp", "z", (ix1, iy1), ri, (iz0, z1), ("minus_x", "minus_y")),
            ])

    # 区画境界の計算。
    nx = dividers_x + 1
    ny = dividers_y + 1
    avail_x = (ix1 - ix0) - dividers_x * div_t
    avail_y = (iy1 - iy0) - dividers_y * div_t
    if avail_x <= nx * 2.0 or avail_y <= ny * 2.0:
        raise ValueError("too many dividers for the bin width/depth")
    cell_w = avail_x / nx
    cell_d = avail_y / ny

    x_spans: list[tuple[float, float]] = []
    cur_x = ix0
    for i in range(nx):
        x_spans.append((cur_x, cur_x + cell_w))
        cur_x += cell_w
        if i < dividers_x:
            feats.append(
                Feature(
                    f"{id_prefix}_div_x_{i}",
                    Box((cur_x, iy0, iz0), (cur_x + div_t, iy1, div_z1)),
                    role="rib",
                )
            )
            cur_x += div_t

    y_spans: list[tuple[float, float]] = []
    cur_y = iy0
    for j in range(ny):
        y_spans.append((cur_y, cur_y + cell_d))
        cur_y += cell_d
        if j < dividers_y:
            feats.append(
                Feature(
                    f"{id_prefix}_div_y_{j}",
                    Box((ix0, cur_y, iz0), (ix1, cur_y + div_t, div_z1)),
                    role="rib",
                )
            )
            cur_y += div_t

    if scoop_radius_mm > 0:
        if scoop_radius_mm > cell_d * 0.6 or scoop_radius_mm > (div_z1 - iz0) * 0.8:
            raise ValueError("scoop_radius_mm exceeds compartment depth or height")
        for j, (cy0, _) in enumerate(y_spans):
            for i, (cx0, cx1) in enumerate(x_spans):
                feats.append(
                    inner_fillet(
                        f"{id_prefix}_scoop_{i}_{j}",
                        "x",
                        (cy0, iz0),
                        scoop_radius_mm,
                        (cx0, cx1),
                        ("plus_y", "plus_z"),
                        role="rib",
                    )
                )

    if label_depth_mm > 0:
        if label_thickness_mm <= 0 or label_depth_mm + label_thickness_mm > (z1 - iz0) * 0.8:
            raise ValueError("label shelf dimensions exceed available bin interior height")
        shelf_z0 = z1 - label_thickness_mm
        feats.append(
            Feature(
                f"{id_prefix}_label_top",
                Box((ix0, iy0, shelf_z0), (ix1, iy0 + label_depth_mm, z1)),
                role="wall",
            )
        )
        feats.append(
            inner_chamfer(
                f"{id_prefix}_label_wedge",
                "x",
                (iy0, shelf_z0),
                label_depth_mm,
                (ix0, ix1),
                ("plus_y", "minus_z"),
                role="rib",
            )
        )

    floor_clear = max(base_step_mm, scoop_radius_mm)
    front_clear = max(base_step_mm, scoop_radius_mm, label_depth_mm if iy0 else 0.0)
    compartments: list[Box] = []
    for j, (cy0, cy1) in enumerate(y_spans):
        y_front = cy0 + (front_clear if j == 0 else scoop_radius_mm)
        y_back = cy1 - (base_step_mm if j == ny - 1 else 0.0)
        for i, (cx0, cx1) in enumerate(x_spans):
            x_left = cx0 + (base_step_mm if i == 0 else 0.0)
            x_right = cx1 - (base_step_mm if i == nx - 1 else 0.0)
            compartments.append(Box((x_left, y_front, iz0 + floor_clear), (x_right, y_back, div_z1)))

    # 同じ規格の上段ビンを積む場合の原点Z。45°底ステップが上縁開口に0.6 mm沈み込んで位置決めされる。
    nest_z = z1 - min(0.6, 0.25 * base_step_mm) if base_step_mm >= wall_mm + 0.8 else z1 + 0.2
    return GridBin(
        features=tuple(feats),
        outer_bounds=Box((x0, y0, z0), (x1, y1, z1)),
        compartments=tuple(compartments),
        stack_origin=(origin[0], origin[1], nest_z),
    )


def grid_baseplate(
    id_prefix: str,
    *,
    grid_xy: tuple[int, int],
    pitch_mm: float = 42.0,
    floor_mm: float = 1.8,
    rib_height_mm: float = 2.0,
    rib_half_width_mm: float = 1.5,
    origin: Vec3 = (0.0, 0.0, 0.0),
    outer_radius_mm: float = 2.0,
) -> GridBaseplate:
    """モジュラグリッドのベースプレート (底板 + セル位置決めリブ格子) を構築する。

    各セル開口の内法は `[ix·P + rib_half_width_mm, (ix+1)·P - rib_half_width_mm]` となり、
    `grid_bin(..., clearance_mm=0.25, base_step_mm=2.4)` を `baseplate.bin_origin(ix, iy)` に置くと
    XY方向にガタなく保持されつつ `+Z` へ真上に引き抜ける。
    """
    gx, gy = grid_xy
    if gx < 1 or gy < 1:
        raise ValueError("grid_xy must be at least (1, 1)")
    if pitch_mm <= 0 or floor_mm <= 0 or rib_height_mm <= 0 or rib_half_width_mm <= 0:
        raise ValueError("baseplate dimensions must be positive")
    if 2.0 * rib_half_width_mm >= pitch_mm - 4.0:
        raise ValueError("rib_half_width_mm is too wide for pitch_mm")

    x0, y0, z0 = origin
    x1 = x0 + gx * pitch_mm
    y1 = y0 + gy * pitch_mm
    z_floor = z0 + floor_mm
    z_top = z_floor + rib_height_mm
    border_w = max(2.2, rib_half_width_mm + 0.7)

    feats: list[Feature] = [
        Feature(f"{id_prefix}_floor", Box((x0, y0, z0), (x1, y1, z_floor)), role="base"),
        Feature(f"{id_prefix}_rim_mx", Box((x0, y0, z_floor), (x0 + border_w, y1, z_top)), role="wall"),
        Feature(f"{id_prefix}_rim_px", Box((x1 - border_w, y0, z_floor), (x1, y1, z_top)), role="wall"),
        Feature(
            f"{id_prefix}_rim_my",
            Box((x0 + border_w, y0, z_floor), (x1 - border_w, y0 + border_w, z_top)),
            role="wall",
        ),
        Feature(
            f"{id_prefix}_rim_py",
            Box((x0 + border_w, y1 - border_w, z_floor), (x1 - border_w, y1, z_top)),
            role="wall",
        ),
    ]

    for ix in range(1, gx):
        cx = x0 + ix * pitch_mm
        feats.append(
            Feature(
                f"{id_prefix}_rib_x_{ix}",
                Box((cx - rib_half_width_mm, y0 + border_w, z_floor), (cx + rib_half_width_mm, y1 - border_w, z_top)),
                role="rib",
            )
        )
    for iy in range(1, gy):
        cy = y0 + iy * pitch_mm
        feats.append(
            Feature(
                f"{id_prefix}_rib_y_{iy}",
                Box((x0 + border_w, cy - rib_half_width_mm, z_floor), (x1 - border_w, cy + rib_half_width_mm, z_top)),
                role="rib",
            )
        )

    if outer_radius_mm > 0:
        r = outer_radius_mm
        z_cut = (z0 - 0.5, z_top + 0.5)
        feats.extend([
            round_edge(f"{id_prefix}_out_mm", "z", (x0, y0), r, z_cut, ("plus_x", "plus_y")),
            round_edge(f"{id_prefix}_out_pm", "z", (x1, y0), r, z_cut, ("minus_x", "plus_y")),
            round_edge(f"{id_prefix}_out_mp", "z", (x0, y1), r, z_cut, ("plus_x", "minus_y")),
            round_edge(f"{id_prefix}_out_pp", "z", (x1, y1), r, z_cut, ("minus_x", "minus_y")),
        ])
        ri = max(1.2, r - border_w + 1.2)
        feats.extend([
            inner_fillet(f"{id_prefix}_in_mm", "z", (x0 + border_w, y0 + border_w), ri, (z_floor, z_top), ("plus_x", "plus_y")),
            inner_fillet(f"{id_prefix}_in_pm", "z", (x1 - border_w, y0 + border_w), ri, (z_floor, z_top), ("minus_x", "plus_y")),
            inner_fillet(f"{id_prefix}_in_mp", "z", (x0 + border_w, y1 - border_w), ri, (z_floor, z_top), ("plus_x", "minus_y")),
            inner_fillet(f"{id_prefix}_in_pp", "z", (x1 - border_w, y1 - border_w), ri, (z_floor, z_top), ("minus_x", "minus_y")),
        ])

    # ビン底面が底板から浮き、リブ上端から0.5 mm沈み込んでXY位置決めされる座面高さ。
    seat_z = z_top - min(0.5, 0.35 * rib_height_mm)
    return GridBaseplate(
        features=tuple(feats),
        outer_bounds=Box((x0, y0, z0), (x1, y1, z_top)),
        pitch_mm=pitch_mm,
        grid_xy=grid_xy,
        seat_z_mm=seat_z,
    )


def _point3(axis: Axis, plane_uv: Vec2, along: float) -> Vec3:
    a_idx = _AXES.index(axis)
    plane = [i for i in range(3) if i != a_idx]
    out = [0.0, 0.0, 0.0]
    out[a_idx] = along
    out[plane[0]] = plane_uv[0]
    out[plane[1]] = plane_uv[1]
    return (out[0], out[1], out[2])


def tool_slots(
    id_prefix: str,
    *,
    top_mm: float,
    slots: Sequence[ToolSlot],
    axis: Axis = "z",
    into_negative: bool = True,
    attached_to: str | None = None,
) -> ToolOrganizer:
    """工具・アイテム収納ブロックの差し込み穴cut、Keepout、抜き出しSweep、転倒解析用Payloadを一括生成する。

    `into_negative=True` (既定) では `top_mm` の上面から負方向 (`-axis`) へ深さ `depth_mm` の穴を掘り、
    `plus_<axis>` 向きへ引き抜く `Sweep` を生成する。
    """
    if not slots:
        raise ValueError("slots must be non-empty")
    extract_dir: Direction = f"{'plus' if into_negative else 'minus'}_{axis}"  # type: ignore[assignment]
    a_idx = _AXES.index(axis)
    plane = [i for i in range(3) if i != a_idx]
    u_axis: Axis = _AXES[plane[0]]  # type: ignore[assignment]
    v_axis: Axis = _AXES[plane[1]]  # type: ignore[assignment]

    cuts: list[Feature] = []
    keepouts: list[Keepout] = []
    sweeps: list[Sweep] = []
    payloads: list[Payload] = []

    for slot in slots:
        if slot.depth_mm <= 0 or slot.protrusion_mm < 0 or slot.clearance_mm < 0:
            raise ValueError(f"slot {slot.id}: invalid depth, protrusion, or clearance")
        cu, cv = slot.center
        if into_negative:
            pocket_low = top_mm - slot.depth_mm
            pocket_high = top_mm + 0.6
            item_low = top_mm - slot.depth_mm + slot.clearance_mm
            item_high = top_mm + slot.protrusion_mm
        else:
            pocket_low = top_mm - 0.6
            pocket_high = top_mm + slot.depth_mm
            item_low = top_mm - slot.protrusion_mm
            item_high = top_mm + slot.depth_mm - slot.clearance_mm

        if isinstance(slot.section, (int, float)):
            dia = float(slot.section)
            if dia <= 0:
                raise ValueError(f"slot {slot.id}: diameter must be positive")
            hole_dia = dia + 2.0 * slot.clearance_mm
            cuts.append(hole(f"{id_prefix}_{slot.id}_hole", axis, (cu, cv), hole_dia, (pocket_low, pocket_high)))
            half_u = half_v = 0.5 * dia
            sweep_shape: Box | Cylinder = Cylinder(axis, (cu, cv), 0.5 * dia, (item_low, item_high))
        else:
            wu, wv = float(slot.section[0]), float(slot.section[1])
            if wu <= 0 or wv <= 0:
                raise ValueError(f"slot {slot.id}: section dimensions must be positive")
            hu = 0.5 * wu + slot.clearance_mm
            hv = 0.5 * wv + slot.clearance_mm
            p0 = _point3(axis, (cu - hu, cv - hv), pocket_low)
            p1 = _point3(axis, (cu + hu, cv + hv), pocket_high)
            box_min = (min(p0[0], p1[0]), min(p0[1], p1[1]), min(p0[2], p1[2]))
            box_max = (max(p0[0], p1[0]), max(p0[1], p1[1]), max(p0[2], p1[2]))
            cuts.append(Feature(f"{id_prefix}_{slot.id}_slot", Box(box_min, box_max), operation="cut"))
            if slot.chamfer_mm > 0:
                ch = slot.chamfer_mm
                toward_along: Direction = f"{'minus' if into_negative else 'plus'}_{axis}"  # type: ignore[assignment]
                # u_axis周りの辺のplaneは (v, along) または (along, v) になるため、軸順に合わせて並べる。
                for side_name, u_edge, u_in in (("mu", cu - hu, f"plus_{u_axis}"), ("pu", cu + hu, f"minus_{u_axis}")):
                    v_plane = [i for i in range(3) if i != _AXES.index(v_axis)]
                    if v_plane[0] == plane[0]:
                        edge_2d, tow_2d = (u_edge, top_mm), (u_in, toward_along)
                    else:
                        edge_2d, tow_2d = (top_mm, u_edge), (toward_along, u_in)
                    cuts.append(
                        bevel_edge(
                            f"{id_prefix}_{slot.id}_ch_{side_name}",
                            v_axis,
                            edge_2d,
                            ch,
                            (cv - hv, cv + hv),
                            tow_2d,  # type: ignore[arg-type]
                        )
                    )
                for side_name, v_edge, v_in in (("mv", cv - hv, f"plus_{v_axis}"), ("pv", cv + hv, f"minus_{v_axis}")):
                    u_plane = [i for i in range(3) if i != _AXES.index(u_axis)]
                    if u_plane[0] == plane[1]:
                        edge_2d, tow_2d = (v_edge, top_mm), (v_in, toward_along)
                    else:
                        edge_2d, tow_2d = (top_mm, v_edge), (toward_along, v_in)
                    cuts.append(
                        bevel_edge(
                            f"{id_prefix}_{slot.id}_ch_{side_name}",
                            u_axis,
                            edge_2d,
                            ch,
                            (cu - hu, cu + hu),
                            tow_2d,  # type: ignore[arg-type]
                        )
                    )
            half_u, half_v = 0.5 * wu, 0.5 * wv
            kp0 = _point3(axis, (cu - half_u, cv - half_v), item_low)
            kp1 = _point3(axis, (cu + half_u, cv + half_v), item_high)
            k_min = (min(kp0[0], kp1[0]), min(kp0[1], kp1[1]), min(kp0[2], kp1[2]))
            k_max = (max(kp0[0], kp1[0]), max(kp0[1], kp1[1]), max(kp0[2], kp1[2]))
            sweep_shape = Box(k_min, k_max)

        # Keepoutは常にBoxなので、円筒工具ではその内接正方形 (半径/√2) をKeepoutとし、円筒の実外形はSweepで検査する。
        k_hu = half_u * (0.707106 if isinstance(slot.section, (int, float)) else 1.0)
        k_hv = half_v * (0.707106 if isinstance(slot.section, (int, float)) else 1.0)
        kp0 = _point3(axis, (cu - k_hu, cv - k_hv), item_low)
        kp1 = _point3(axis, (cu + k_hu, cv + k_hv), item_high)
        k_min = (min(kp0[0], kp1[0]), min(kp0[1], kp1[1]), min(kp0[2], kp1[2]))
        k_max = (max(kp0[0], kp1[0]), max(kp0[1], kp1[1]), max(kp0[2], kp1[2]))
        keepout_clear = max(0.05, 0.5 * slot.clearance_mm)
        keepouts.append(
            Keepout(
                f"{id_prefix}_{slot.id}",
                Box(k_min, k_max),
                Clearance(default=keepout_clear),
                attached_to=attached_to,
            )
        )
        sweeps.append(
            Sweep(
                f"{id_prefix}_{slot.id}_extract",
                extract_dir,
                shape=sweep_shape,
                distance_mm="exit",
            )
        )
        if slot.mass_g is not None:
            com = _point3(axis, (cu, cv), 0.5 * (item_low + item_high))
            payloads.append(Payload(f"{id_prefix}_{slot.id}_load", slot.mass_g, com))

    return ToolOrganizer(
        cuts=tuple(cuts),
        keepouts=tuple(keepouts),
        sweeps=tuple(sweeps),
        payloads=tuple(payloads),
    )


def cable_comb(
    id_prefix: str,
    *,
    slot_count: int,
    cable_diameter_mm: float,
    pitch_mm: float,
    height_mm: float = 12.0,
    back_wall_mm: float = 3.2,
    clearance_mm: float = 0.4,
    neck_ratio: float = 0.82,
    origin: Vec3 = (0.0, 0.0, 0.0),
) -> CableComb:
    """デスク・ラック配線整理用の多連ケーブルコームを構築する。

    前面 (`+Y`) に `neck_ratio * cable_diameter_mm` の抜け止めスリットと45°導入面取りを持ち、
    奥に `cable_diameter_mm + 2·clearance_mm` の円筒保持穴と軸方向 (`+Z`) のケーブル通過 `Sweep` を生成する。
    """
    if slot_count < 1:
        raise ValueError("slot_count must be at least 1")
    if cable_diameter_mm <= 0 or pitch_mm <= 0 or height_mm <= 0 or back_wall_mm <= 0:
        raise ValueError("cable_comb dimensions must be positive")
    if not (0.5 <= neck_ratio <= 1.0):
        raise ValueError("neck_ratio must be in [0.5, 1.0]")

    pocket_d = cable_diameter_mm + 2.0 * clearance_mm
    if pitch_mm < pocket_d + 2.2:
        raise ValueError("pitch_mm is too narrow; tooth thickness between pockets must be at least 2.2 mm")

    x0, y0, z0 = origin
    total_x = slot_count * pitch_mm + 2.4
    depth_y = back_wall_mm + pocket_d + 2.6
    x1 = x0 + total_x
    y1 = y0 + depth_y
    z1 = z0 + height_mm
    pocket_cy = y0 + back_wall_mm + 0.5 * pocket_d
    neck_w = neck_ratio * cable_diameter_mm

    feats: list[Feature] = [
        Feature(f"{id_prefix}_body", Box((x0, y0, z0), (x1, y1, z1)), role="base"),
        round_edge(f"{id_prefix}_back_mx", "z", (x0, y0), 1.6, (z0 - 0.5, z1 + 0.5), ("plus_x", "plus_y")),
        round_edge(f"{id_prefix}_back_px", "z", (x1, y0), 1.6, (z0 - 0.5, z1 + 0.5), ("minus_x", "plus_y")),
    ]
    sweeps: list[Sweep] = []

    for i in range(slot_count):
        cx = x0 + 1.2 + (i + 0.5) * pitch_mm
        feats.append(hole(f"{id_prefix}_ch_{i}", "z", (cx, pocket_cy), pocket_d, (z0 - 0.6, z1 + 0.6)))
        feats.append(
            Feature(
                f"{id_prefix}_neck_{i}",
                Box((cx - 0.5 * neck_w, pocket_cy, z0 - 0.6), (cx + 0.5 * neck_w, y1 + 0.6, z1 + 0.6)),
                operation="cut",
            )
        )
        flare = min(0.9, 0.25 * (pitch_mm - neck_w))
        if flare >= 0.4:
            feats.extend([
                bevel_edge(
                    f"{id_prefix}_flare_m_{i}",
                    "z",
                    (cx - 0.5 * neck_w, y1),
                    flare,
                    (z0 - 0.6, z1 + 0.6),
                    ("minus_x", "minus_y"),
                ),
                bevel_edge(
                    f"{id_prefix}_flare_p_{i}",
                    "z",
                    (cx + 0.5 * neck_w, y1),
                    flare,
                    (z0 - 0.6, z1 + 0.6),
                    ("plus_x", "minus_y"),
                ),
            ])
        sweeps.append(
            Sweep(
                f"{id_prefix}_cable_{i}",
                "plus_z",
                shape=Cylinder("z", (cx, pocket_cy), 0.5 * cable_diameter_mm, (z0 + 0.5, z1 + 4.0)),
                distance_mm="exit",
            )
        )

    return CableComb(
        features=tuple(feats),
        sweeps=tuple(sweeps),
        outer_bounds=Box((x0, y0, z0), (x1, y1, z1)),
    )
