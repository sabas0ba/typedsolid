"""TypedSolid の高速静的・意味Linter (CadQuery/OCCT不要)。

重い3D Booleanやvoxel/FEM計算を回す前に、モデル記述上の典型的な設計ミス・量子化不足・
出典未記入・トポロジ番号依存を数ミリ秒で検出し、修正指針 (hint) 付きの診断コード (TS001〜TS012) を返す。
"""

from __future__ import annotations

import ast
from collections import deque
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import re
from typing import Literal

from .model import Box, Chamfer, Cylinder, Direction, Feature, Fillet, Model, Rotation, Shape

__all__ = ["LintIssue", "LintReport", "lint_model", "lint_python_source"]

Severity = Literal["error", "warning", "info"]

_AXES = ("x", "y", "z")
_PLACEHOLDER_RE = re.compile(r"\b(todo|tbd|fixme|xxx|placeholder)\b", re.IGNORECASE)
_TOPOLOGY_SELECTORS = frozenset({"edges", "faces", "vertices"})
_TOPOLOGY_MODIFIERS = frozenset({"fillet", "chamfer"})


@dataclass(frozen=True)
class LintIssue:
    code: str
    severity: Severity
    target: str
    message: str
    hint: str = ""
    line: int | None = None

    def to_dict(self) -> dict:
        data = asdict(self)
        return {k: v for k, v in data.items() if v is not None and v != ""}


@dataclass(frozen=True)
class LintReport:
    target: str
    issues: tuple[LintIssue, ...]

    @property
    def error_count(self) -> int:
        return sum(1 for item in self.issues if item.severity == "error")

    @property
    def warning_count(self) -> int:
        return sum(1 for item in self.issues if item.severity == "warning")

    def ok(self, *, strict: bool = False) -> bool:
        if self.error_count > 0:
            return False
        if strict and self.warning_count > 0:
            return False
        return True

    def to_dict(self) -> dict:
        return {
            "target": self.target,
            "ok": self.ok(strict=False),
            "strict_ok": self.ok(strict=True),
            "errors": self.error_count,
            "warnings": self.warning_count,
            "issues": [item.to_dict() for item in self.issues],
        }


def _shape_aabb(shape: Shape) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    if isinstance(shape, Box):
        return shape.min, shape.max
    a_idx = _AXES.index(shape.axis)
    plane = [i for i in range(3) if i != a_idx]
    low = [0.0, 0.0, 0.0]
    high = [0.0, 0.0, 0.0]
    low[a_idx], high[a_idx] = shape.span
    if isinstance(shape, Cylinder):
        for slot, idx in enumerate(plane):
            low[idx] = shape.center[slot] - shape.radius
            high[idx] = shape.center[slot] + shape.radius
    elif isinstance(shape, Fillet):
        for slot, idx in enumerate(plane):
            sign = 1.0 if shape.toward[slot].startswith("plus") else -1.0
            far = shape.edge[slot] + sign * shape.radius
            low[idx], high[idx] = min(shape.edge[slot], far), max(shape.edge[slot], far)
    elif isinstance(shape, Chamfer):
        for slot, idx in enumerate(plane):
            sign = 1.0 if shape.toward[slot].startswith("plus") else -1.0
            far = shape.edge[slot] + sign * shape.distances[slot]
            low[idx], high[idx] = min(shape.edge[slot], far), max(shape.edge[slot], far)
    return (low[0], low[1], low[2]), (high[0], high[1], high[2])


def _feature_aabb(feature: Feature) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """置いた形状の軸平行境界box。回した形状では、回す前のAABBの8頂点を回した外接boxとする。"""
    low, high = _shape_aabb(feature.shape)
    rotation = feature.rotation
    if rotation is None:
        return low, high
    angle = math.radians(rotation.angle_deg)
    c, s = math.cos(angle), math.sin(angle)
    a = _AXES.index(rotation.axis)
    u, v = [i for i in range(3) if i != a]
    if a == 1:
        # y軸まわりの右手系は (z, x) の面で回る。
        u, v = v, u
    corners = []
    for corner in range(8):
        point = [high[i] if corner >> i & 1 else low[i] for i in range(3)]
        du, dv = point[u] - rotation.pivot[u], point[v] - rotation.pivot[v]
        point[u] = rotation.pivot[u] + c * du - s * dv
        point[v] = rotation.pivot[v] + s * du + c * dv
        corners.append(point)
    return (
        (min(p[0] for p in corners), min(p[1] for p in corners), min(p[2] for p in corners)),
        (max(p[0] for p in corners), max(p[1] for p in corners), max(p[2] for p in corners)),
    )


def _aabb_overlaps_volume(
    a: tuple[tuple[float, float, float], tuple[float, float, float]],
    b: tuple[tuple[float, float, float], tuple[float, float, float]],
    tol: float = 1e-9,
) -> bool:
    return all(min(a[1][i], b[1][i]) - max(a[0][i], b[0][i]) > tol for i in range(3))


def _aabb_touches_or_overlaps(
    a: tuple[tuple[float, float, float], tuple[float, float, float]],
    b: tuple[tuple[float, float, float], tuple[float, float, float]],
    tol: float = 1e-6,
) -> bool:
    return all(min(a[1][i], b[1][i]) - max(a[0][i], b[0][i]) >= -tol for i in range(3))


def _opposite_dir(direction: Direction) -> Direction:
    sign, axis = direction.split("_")
    return f"{'minus' if sign == 'plus' else 'plus'}_{axis}"  # type: ignore[return-value]


def lint_python_source(source: str, path: str = "<string>") -> list[LintIssue]:
    """PythonソースのASTから、OCCTの面/辺選択呼び出し等の規約違反を検出する。"""
    try:
        tree = ast.parse(source, filename=path)
    except SyntaxError as err:
        return [
            LintIssue(
                "TS000",
                "error",
                path,
                f"Python syntax error: {err.msg}",
                hint="構文エラーを修正してください。",
                line=err.lineno,
            )
        ]

    issues: list[LintIssue] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if node.func.attr in _TOPOLOGY_MODIFIERS:
                inner = node.func.value
                while isinstance(inner, ast.Call) and isinstance(inner.func, ast.Attribute):
                    if inner.func.attr in _TOPOLOGY_SELECTORS:
                        issues.append(
                            LintIssue(
                                "TS012",
                                "error",
                                path,
                                f"OCCT topology selector '.{inner.func.attr}().{node.func.attr}()' is forbidden",
                                hint="Boolean後の辺・面番号は不安定なため、座標で定義する Fillet / Chamfer (inner_fillet, round_edge, inner_chamfer, bevel_edge) を使ってください。",
                                line=node.lineno,
                            )
                        )
                        break
                    inner = inner.func.value

    for stmt in tree.body:
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call):
            fn = stmt.value.func
            name = fn.id if isinstance(fn, ast.Name) else (fn.attr if isinstance(fn, ast.Attribute) else "")
            if name == "export":
                issues.append(
                    LintIssue(
                        "TS011",
                        "warning",
                        path,
                        "top-level 'export(...)' executes as an import side effect",
                        hint="CLIからの読み込み時に出力副作用を起こさないよう、export() は if __name__ == '__main__': ブロックまたは関数内に置いてください。",
                        line=stmt.lineno,
                    )
                )
    return issues


def lint_model(model: Model) -> list[LintIssue]:
    """Model の意味・幾何・量子化・出典・検査設定を静的に検査する。"""
    issues: list[LintIssue] = []
    try:
        raw_json = model.to_json()
        preflight = model.preflight()
    except ValueError as err:
        return [
            LintIssue(
                "TS001",
                "error",
                "model",
                f"IR validation failed: {err}",
                hint="Rust coreのIR制約 (ID規則、正の寸法、参照先IDの存在、材料定数) を確認してください。",
            )
        ]

    for check in preflight["checks"]:
        if check["rule"] == "feature_thickness" and check["status"] == "fail":
            issues.append(
                LintIssue(
                    "TS002",
                    "error",
                    check["target"],
                    check["message"],
                    hint="primitive寸法を増やすか、製造可能な範囲で Policy.min_feature_mm を見直してください。",
                )
            )

    normalized = json.loads(raw_json)
    voxel_mm = model.policy.voxel_mm

    for part, norm_part in zip(model.parts, normalized["parts"]):
        adds = [(feat, _feature_aabb(feat)) for feat in part.features if feat.operation == "add"]
        cuts = [(feat, _feature_aabb(feat)) for feat in part.features if feat.operation == "cut"]

        # TS005: 付加形状のAABB連結グラフが分断されている場合、必ず single_solid に落ちる。
        if len(adds) >= 2:
            visited = {0}
            queue: deque[int] = deque([0])
            while queue:
                cur = queue.popleft()
                for nxt in range(len(adds)):
                    if nxt not in visited and _aabb_touches_or_overlaps(adds[cur][1], adds[nxt][1]):
                        visited.add(nxt)
                        queue.append(nxt)
            if len(visited) < len(adds):
                isolated = [adds[i][0].id for i in range(len(adds)) if i not in visited]
                issues.append(
                    LintIssue(
                        "TS005",
                        "warning",
                        part.id,
                        f"additive feature AABBs form disconnected groups (unreached: {', '.join(isolated)})",
                        hint="付加形状の外接boxが互いに接していません。座標ずれにより single_solid が不合格になる可能性が高いです。",
                    )
                )

        # TS006: 同一部品内で operation と shape が完全一致する重複 feature。
        seen_shapes: dict[tuple[str, Shape, Rotation | None], str] = {}
        for feat in part.features:
            key = (feat.operation, feat.shape, feat.rotation)
            if key in seen_shapes:
                issues.append(
                    LintIssue(
                        "TS006",
                        "warning",
                        f"{part.id}/{feat.id}",
                        f"duplicate {feat.operation} geometry identical to '{seen_shapes[key]}'",
                        hint="コピー&ペーストによる座標の重複がないか確認してください。",
                    )
                )
            else:
                seen_shapes[key] = feat.id

        # TS004 & TS003: 空振りcut、および穴軸端面が外表面と同一平面にある共面cut。
        for cut_feat, cut_box in cuts:
            overlapping_adds = [add_box for _, add_box in adds if _aabb_overlaps_volume(cut_box, add_box)]
            if not overlapping_adds:
                issues.append(
                    LintIssue(
                        "TS004",
                        "warning",
                        f"{part.id}/{cut_feat.id}",
                        "cut feature AABB does not overlap any additive feature in this part",
                        hint="cutの位置または部品への割り当てがずれており、形状を一切削っていません。",
                    )
                )
                continue

            # 回した円柱の端面は軸平行の面ではないため、共面の判定は軸平行の穴に限る。
            if isinstance(cut_feat.shape, Cylinder) and cut_feat.rotation is None:
                a_idx = _AXES.index(cut_feat.shape.axis)
                env_low = min(box[0][a_idx] for box in overlapping_adds)
                env_high = max(box[1][a_idx] for box in overlapping_adds)
                s0, s1 = cut_feat.shape.span
                # 両端とも内部にある段付き止まり穴 (座ぐり底など) は対象外。外表面と一致し突き抜けていない端面を警告する。
                if abs(s0 - env_low) <= 1e-6 and s1 >= env_high - 1e-6:
                    issues.append(
                        LintIssue(
                            "TS003",
                            "warning",
                            f"{part.id}/{cut_feat.id}",
                            f"cylinder cut start ({s0:g} mm) is coplanar with additive boundary on {_AXES[a_idx]}",
                            hint="OCCTの数値誤差で厚さ0の薄膜が残るのを防ぐため、貫通側は外表面より 0.5 mm 程度外側へ突き抜けさせてください。",
                        )
                    )
                elif abs(s1 - env_high) <= 1e-6 and s0 <= env_low + 1e-6:
                    issues.append(
                        LintIssue(
                            "TS003",
                            "warning",
                            f"{part.id}/{cut_feat.id}",
                            f"cylinder cut end ({s1:g} mm) is coplanar with additive boundary on {_AXES[a_idx]}",
                            hint="OCCTの数値誤差で厚さ0の薄膜が残るのを防ぐため、貫通側は外表面より 0.5 mm 程度外側へ突き抜けさせてください。",
                        )
                    )

        # 採用製造案に関する量子化・造形板丸めの検査。
        adopted_id = norm_part["adopted"]
        adopted_plan = next(p for p in norm_part["manufacturing"] if p["id"] == adopted_id)
        proc = adopted_plan["process"]
        min_wall = proc["min_wall_mm"]
        if min_wall < 2.0 * voxel_mm:
            issues.append(
                LintIssue(
                    "TS007",
                    "warning",
                    f"{part.id}/{adopted_id}",
                    f"min_wall_mm ({min_wall:g} mm) is less than 2 * policy.voxel_mm ({2.0 * voxel_mm:g} mm)",
                    hint=f"格子が粗すぎると量子化により final_wall_thickness が偽陽性になります。voxel_mm を {min_wall / 3.0:.2g} mm 以下にしてください。",
                )
            )

        orient = adopted_plan.get("orientation", {"up": "plus_z", "tilt_deg": 0.0})
        if proc["kind"] in ("fdm", "resin") and orient.get("tilt_deg", 0.0) == 0.0 and adds:
            up_dir: Direction = orient.get("up", "plus_z")
            bed_dir = _opposite_dir(up_dir)
            up_axis_idx = _AXES.index(up_dir[-1])
            bed_coord = (
                min(box[0][up_axis_idx] for _, box in adds)
                if up_dir.startswith("plus")
                else max(box[1][up_axis_idx] for _, box in adds)
            )
            for cut_feat, _ in cuts:
                if (
                    isinstance(cut_feat.shape, Fillet) and cut_feat.rotation is None
                    and cut_feat.shape.axis != up_dir[-1]
                ):
                    plane = [i for i in range(3) if i != _AXES.index(cut_feat.shape.axis)]
                    slot = plane.index(up_axis_idx)
                    if abs(cut_feat.shape.edge[slot] - bed_coord) <= 1e-6 and cut_feat.shape.toward[slot] == up_dir:
                        issues.append(
                            LintIssue(
                                "TS010",
                                "warning",
                                f"{part.id}/{cut_feat.id}",
                                f"cut Fillet on the build plate ({bed_dir} at {bed_coord:g} mm) creates a near-horizontal overhang",
                                hint="造形板に接する底辺の丸め (round_edge) は接線が水平になり support_free に落ちます。45°面取りの bevel_edge (Chamfer) への置き換えを推奨します。",
                            )
                        )

        for plan in norm_part["manufacturing"]:
            if _PLACEHOLDER_RE.search(plan["source"]):
                issues.append(
                    LintIssue(
                        "TS008",
                        "warning",
                        f"{part.id}/{plan['id']}",
                        f"manufacturing plan source looks like a placeholder: {plan['source']!r}",
                        hint="製造条件の出典 (実機テスト記録や業者指針) を明記してください。",
                    )
                )

    for mat in model.materials:
        if _PLACEHOLDER_RE.search(mat.source):
            issues.append(
                LintIssue(
                    "TS008",
                    "warning",
                    f"material:{mat.id}",
                    f"material source looks like a placeholder: {mat.source!r}",
                    hint="材料定数の出典 (datasheetの版や試験記録) を明記してください。",
                )
            )
    for conn in model.connectors:
        if _PLACEHOLDER_RE.search(conn.source.reference):
            issues.append(
                LintIssue(
                    "TS008",
                    "warning",
                    f"connector:{conn.id}",
                    f"connector source reference looks like a placeholder: {conn.source.reference!r}",
                    hint="プラグ外形の出典 (datasheet品番またはノギス実測記録) を明記してください。",
                )
            )
    for tol in model.tolerances:
        if _PLACEHOLDER_RE.search(tol.source):
            issues.append(
                LintIssue(
                    "TS008",
                    "warning",
                    f"tolerance:{tol.id}",
                    f"tolerance source looks like a placeholder: {tol.source!r}",
                    hint="寸法公差と線膨張係数の出典 (実機公差テストまたはdatasheet) を明記してください。",
                )
            )

    norm_parts_by_id = {p["id"]: p for p in normalized["parts"]}
    for strap in model.strap_holes:
        np = norm_parts_by_id.get(strap.part)
        if np is None:
            continue
        adopted_plan = next(p for p in np["manufacturing"] if p["id"] == np["adopted"])
        if adopted_plan["process"]["kind"] in ("fdm", "resin"):
            orient = adopted_plan.get("orientation", {"up": "plus_z", "tilt_deg": 0.0})
            if orient.get("tilt_deg", 0.0) == 0.0 and orient.get("up", "plus_z")[-1] == strap.pull_direction[-1]:
                issues.append(
                    LintIssue(
                        "TS013",
                        "warning",
                        f"strap_hole:{strap.id}",
                        f"strap pull_direction ({strap.pull_direction}) is aligned with layer stacking axis ({orient.get('up', 'plus_z')})",
                        hint="積層方向に引張荷重が掛かると層間剥離しやすくなります。製造姿勢を変更するか (typedsolid orient)、縁の肉厚を増やしてください。",
                    )
                )

    required = set(model.policy.required)
    if "strength" in required:
        issues.append(
            LintIssue(
                "TS009",
                "warning",
                "policy.required",
                "'strength' is listed in policy.required, which always blocks export",
                hint="拘束・荷重近傍の <case>/boundary_stress は常に not_evaluated として残る仕様です。'strength' を policy.required から外しても、analyses.structural で fail したケースは自動的に export を拒否します。",
            )
        )
    if "thermal" in required and not model.analyses.thermal:
        issues.append(
            LintIssue(
                "TS009",
                "warning",
                "policy.required",
                "'thermal' is required in policy, but analyses.thermal is empty",
                hint="ThermalCase を宣言しない限り thermal は not_evaluated となり export が拒否されます。",
            )
        )
    if "modal" in required and not model.analyses.modal:
        issues.append(
            LintIssue(
                "TS009",
                "warning",
                "policy.required",
                "'modal' is required in policy, but analyses.modal is empty",
                hint="ModalCase を宣言しない限り modal は not_evaluated となり export が拒否されます。",
            )
        )
    if "stability" in required and not model.analyses.stability:
        issues.append(
            LintIssue(
                "TS009",
                "warning",
                "policy.required",
                "'stability' is required in policy, but analyses.stability is empty",
                hint="StabilityCase を宣言しない限り stability は not_evaluated となり export が拒否されます。",
            )
        )
    if "mold_draft" in required:
        issues.append(
            LintIssue(
                "TS009",
                "warning",
                "policy.required",
                "'mold_draft' is never evaluated on axis-aligned IR and will always block export",
                hint="mold_draft を policy.required から外してください。",
            )
        )

    return issues
