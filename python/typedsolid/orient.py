"""造形シミュレーションに基づく製造姿勢 (Orientation) の自動最適化と形状修正提案。

CadQuery/OCCTを起動せず、Rust coreの高速voxel積層シミュレータ (`recommend_orientations`) を用いて
6軸および45°傾斜姿勢を比較し、オーバーハング・サポート体積比・除去不能な閉塞サポート・
造形板密着面積・スナップフィット/ストラップ穴の層間剥離リスクを同時に最小化する。
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
import json

from . import _native
from .model import Fillet, ManufacturingPlan, Model, Orientation, Part

__all__ = [
    "OrientationAdvice",
    "OrientationCandidate",
    "apply_recommended_orientations",
    "recommend_part_orientations",
]

_AXES = ("x", "y", "z")


@dataclass(frozen=True)
class OrientationCandidate:
    orientation: Orientation
    feasible: bool
    unsupported_mm3: float
    bridged_mm3: float
    support_volume_mm3: float
    support_ratio: float
    trapped_support_mm3: float
    bed_area_mm2: float
    build_height_mm: float
    suction_regions: int
    snap_layer_failures: int
    strap_layer_warnings: int
    score: float
    notes: tuple[str, ...]


@dataclass(frozen=True)
class OrientationAdvice:
    part: str
    adopted_plan: str
    current_orientation: Orientation
    recommended_orientation: Orientation
    needs_change: bool
    candidates: tuple[OrientationCandidate, ...]
    geometry_suggestions: tuple[str, ...]

    def to_dict(self) -> dict:
        return {
            "part": self.part,
            "adopted_plan": self.adopted_plan,
            "current_orientation": {
                "up": self.current_orientation.up,
                "turn_deg": self.current_orientation.turn_deg,
                "tilt_deg": self.current_orientation.tilt_deg,
            },
            "recommended_orientation": {
                "up": self.recommended_orientation.up,
                "turn_deg": self.recommended_orientation.turn_deg,
                "tilt_deg": self.recommended_orientation.tilt_deg,
            },
            "needs_change": self.needs_change,
            "geometry_suggestions": list(self.geometry_suggestions),
            "candidates": [
                {
                    "orientation": {
                        "up": c.orientation.up,
                        "turn_deg": c.orientation.turn_deg,
                        "tilt_deg": c.orientation.tilt_deg,
                    },
                    "feasible": c.feasible,
                    "unsupported_mm3": round(c.unsupported_mm3, 3),
                    "bridged_mm3": round(c.bridged_mm3, 3),
                    "support_volume_mm3": round(c.support_volume_mm3, 3),
                    "support_ratio": round(c.support_ratio, 4),
                    "trapped_support_mm3": round(c.trapped_support_mm3, 3),
                    "bed_area_mm2": round(c.bed_area_mm2, 2),
                    "build_height_mm": round(c.build_height_mm, 2),
                    "suction_regions": c.suction_regions,
                    "snap_layer_failures": c.snap_layer_failures,
                    "strap_layer_warnings": c.strap_layer_warnings,
                    "score": round(c.score, 2),
                    "notes": list(c.notes),
                }
                for c in self.candidates
            ],
        }


def _adopted_plan(model: Model, part: Part) -> ManufacturingPlan:
    plans = part.manufacturing or (model.default_manufacturing,)
    if part.adopted is None:
        return plans[0]
    return next(p for p in plans if p.id == part.adopted)


def _geometry_suggestions(
    part: Part,
    current: OrientationCandidate | None,
    best: OrientationCandidate,
) -> tuple[str, ...]:
    suggestions: list[str] = []
    if current is not None and current.orientation != best.orientation:
        if current.trapped_support_mm3 > 0.0 and best.trapped_support_mm3 == 0.0:
            suggestions.append(
                f"現在の姿勢 ({current.orientation.up}) では内部に除去不能な閉塞サポート "
                f"({current.trapped_support_mm3:.1f} mm³) が生じます。推奨姿勢 ({best.orientation.up}) への変更で解消できます。"
            )
        elif current.support_volume_mm3 > best.support_volume_mm3 + 1e-6:
            suggestions.append(
                f"姿勢を {current.orientation.up} から {best.orientation.up} へ変更すると、"
                f"サポート体積が {current.support_volume_mm3:.1f} mm³ から {best.support_volume_mm3:.1f} mm³ へ減少します。"
            )
        if current.snap_layer_failures > best.snap_layer_failures:
            suggestions.append(
                f"現在の姿勢ではスナップフィット梁が積層方向に立ち層間剥離します。{best.orientation.up} への変更で層内曲げになります。"
            )
        if current.strap_layer_warnings > best.strap_layer_warnings:
            suggestions.append(
                f"現在の姿勢ではストラップ引張荷重が層間剥離方向に掛かります。{best.orientation.up} への変更で繊維方向の引張になります。"
            )

    if best.unsupported_mm3 > 0.0:
        suggestions.append(
            f"最良姿勢 ({best.orientation.up}) でも未支持オーバーハングが {best.unsupported_mm3:.1f} mm³ 残ります。"
            "水平棚の下面に inner_chamfer で45°ガセットを追加するか、部品分割を検討してください。"
        )
    if best.trapped_support_mm3 > 0.0:
        suggestions.append(
            f"最良姿勢でも閉塞サポート ({best.trapped_support_mm3:.1f} mm³) が残ります。"
            "内部天井を45°ボールト面取り (Chamfer) に変更するか、工具アクセス開口を拡幅してください。"
        )

    if best.orientation.tilt_deg == 0.0:
        up_dir = best.orientation.up
        up_idx = _AXES.index(up_dir[-1])
        bed_toward = f"{'plus' if up_dir.startswith('plus') else 'minus'}_{up_dir[-1]}"
        # 造形板側の水平エッジにcut Filletがあると初層直上が急勾配overhangになる。
        bottom_fillets = []
        for feat in part.features:
            if (
                feat.operation == "cut" and isinstance(feat.shape, Fillet) and feat.rotation is None
                and feat.shape.axis != up_dir[-1]
            ):
                plane = [i for i in range(3) if i != _AXES.index(feat.shape.axis)]
                slot = plane.index(up_idx)
                if feat.shape.toward[slot] == bed_toward:
                    bottom_fillets.append(feat.id)
        if bottom_fillets:
            joined = ", ".join(bottom_fillets[:4])
            suggestions.append(
                f"推奨姿勢の造形板側エッジに丸め ({joined}) がある場合、初層直上が急角度オーバーハングになりやすいため "
                "bevel_edge による45°面取り (Chamfer) への置換を推奨します。"
            )

    return tuple(suggestions)


def recommend_part_orientations(
    model: Model,
    part_id: str,
    *,
    include_tilts: bool = False,
) -> OrientationAdvice:
    """指定した部品の製造姿勢候補を造形シミュレーションで評価し、最良姿勢と形状修正提案を返す。"""
    raw = model.to_json()
    part = next((p for p in model.parts if p.id == part_id), None)
    if part is None:
        raise ValueError(f"unknown part: {part_id}")
    plan = _adopted_plan(model, part)
    ranked_raw = json.loads(_native.recommend_orientations(raw, part_id, include_tilts))
    candidates = tuple(
        OrientationCandidate(
            orientation=Orientation(
                up=item["orientation"]["up"],
                turn_deg=float(item["orientation"].get("turn_deg", 0.0)),
                tilt_deg=float(item["orientation"].get("tilt_deg", 0.0)),
            ),
            feasible=bool(item["feasible"]),
            unsupported_mm3=float(item["unsupported_mm3"]),
            bridged_mm3=float(item["bridged_mm3"]),
            support_volume_mm3=float(item["support_volume_mm3"]),
            support_ratio=float(item["support_ratio"]),
            trapped_support_mm3=float(item["trapped_support_mm3"]),
            bed_area_mm2=float(item["bed_area_mm2"]),
            build_height_mm=float(item["build_height_mm"]),
            suction_regions=int(item["suction_regions"]),
            snap_layer_failures=int(item["snap_layer_failures"]),
            strap_layer_warnings=int(item["strap_layer_warnings"]),
            score=float(item["score"]),
            notes=tuple(item["notes"]),
        )
        for item in ranked_raw
    )
    best = candidates[0]
    current_cand = next((c for c in candidates if c.orientation == plan.orientation), None)
    needs_change = best.orientation != plan.orientation and (
        current_cand is None or not current_cand.feasible or best.score + 1e-6 < current_cand.score
    )
    recommended = best.orientation if needs_change else plan.orientation
    suggestions = _geometry_suggestions(part, current_cand, best)
    return OrientationAdvice(
        part=part_id,
        adopted_plan=plan.id,
        current_orientation=plan.orientation,
        recommended_orientation=recommended,
        needs_change=needs_change,
        candidates=candidates,
        geometry_suggestions=suggestions,
    )


def apply_recommended_orientations(
    model: Model,
    *,
    parts: Sequence[str] | None = None,
    include_tilts: bool = False,
) -> Model:
    """各部品の採用製造案の姿勢を、造形シミュレーションの最良姿勢へ更新した新しいModelを返す。"""
    target_ids = {p.id for p in model.parts} if parts is None else set(parts)
    updated_parts: list[Part] = []
    for part in model.parts:
        if part.id not in target_ids:
            updated_parts.append(part)
            continue
        advice = recommend_part_orientations(model, part.id, include_tilts=include_tilts)
        if not advice.needs_change:
            updated_parts.append(part)
            continue
        plans = part.manufacturing or (model.default_manufacturing,)
        adopted_id = part.adopted or plans[0].id
        new_plans = tuple(
            replace(p, orientation=advice.recommended_orientation) if p.id == adopted_id else p
            for p in plans
        )
        updated_parts.append(replace(part, manufacturing=new_plans, adopted=adopted_id))
    return replace(model, parts=tuple(updated_parts))
