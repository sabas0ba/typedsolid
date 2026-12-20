"""TypedSolidの統合CLI。

preflight、catalog、cache、およびSTLに対するexternalはCadQueryを読み込まずに動作する。
checkとexportは必要になった時点でtypedsolid.cadqueryを遅延読み込みする。
"""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict
import importlib
import importlib.util
import inspect
import json
from pathlib import Path
import sys
from types import ModuleType
from typing import Any

from . import cache
from .catalog import BOARDS, board
from .lint import LintReport, lint_model, lint_python_source
from .model import Model
from .schema import ir_json_schema

__all__ = ["load_model", "main"]


def _load_python_module(target: str) -> tuple[ModuleType, str | None]:
    path = Path(target)
    if path.is_file() or target.endswith(".py"):
        if not path.is_file():
            raise FileNotFoundError(f"model file not found: {path}")
        resolved = path.resolve()
        module_name = f"_typedsolid_target_{resolved.stem}"
        spec = importlib.util.spec_from_file_location(module_name, resolved)
        if spec is None or spec.loader is None:
            raise ValueError(f"cannot load Python module from {resolved}")
        module = importlib.util.module_from_spec(spec)
        parent = str(resolved.parent)
        added = False
        if parent not in sys.path:
            sys.path.insert(0, parent)
            added = True
        try:
            sys.modules[module_name] = module
            spec.loader.exec_module(module)
        finally:
            sys.modules.pop(module_name, None)
            if added and sys.path and sys.path[0] == parent:
                sys.path.pop(0)
        return module, resolved.stem
    return importlib.import_module(target), target.rsplit(".", 1)[-1]


def _can_call_without_args(fn: Any) -> bool:
    try:
        sig = inspect.signature(fn)
    except (TypeError, ValueError):
        return False
    return all(
        param.default is not inspect.Parameter.empty
        or param.kind in (inspect.Parameter.VAR_POSITIONAL, inspect.Parameter.VAR_KEYWORD)
        for param in sig.parameters.values()
    )


def _returns_model_annotation(fn: Any) -> bool:
    try:
        ann = inspect.signature(fn).return_annotation
    except (TypeError, ValueError):
        return False
    return ann is Model or ann == "Model" or (isinstance(ann, str) and ann.endswith(".Model"))


def _resolve_target_object(obj: Any, label: str) -> Model:
    if isinstance(obj, Model):
        return obj
    if callable(obj):
        value = obj()
        if isinstance(value, Model):
            return value
        raise ValueError(f"{label} returned {type(value).__name__}, expected Model")
    raise ValueError(f"{label} is {type(obj).__name__}, expected Model or callable returning Model")


def load_model(spec: str) -> Model:
    """`<file.json>`、`<file.py>[:<attr>]`、または `<module>[:<attr>]` から Model を読み込む。"""
    if ":" not in spec and Path(spec).suffix.lower() == ".json":
        path = Path(spec)
        if not path.is_file():
            raise FileNotFoundError(f"JSON model file not found: {path}")
        return Model.from_json(path.read_text(encoding="utf-8"))

    module_spec, has_attr, attr = spec.partition(":")
    if has_attr and not attr:
        raise ValueError(f"missing attribute name after ':' in {spec!r}")
    module, stem = _load_python_module(module_spec)

    if attr:
        if not hasattr(module, attr):
            raise AttributeError(f"{module_spec} has no attribute {attr!r}")
        return _resolve_target_object(getattr(module, attr), f"{module_spec}:{attr}")

    instances = [
        (name, val)
        for name, val in vars(module).items()
        if not name.startswith("_") and isinstance(val, Model)
    ]
    if len(instances) == 1:
        return instances[0][1]
    if len(instances) > 1:
        names = ", ".join(name for name, _ in instances)
        raise ValueError(f"{module_spec} has multiple Model instances ({names}); specify :<name>")

    for preferred in (stem, "model"):
        if preferred and hasattr(module, preferred):
            candidate = getattr(module, preferred)
            if callable(candidate) and _can_call_without_args(candidate):
                value = candidate()
                if isinstance(value, Model):
                    return value

    annotated = [
        (name, val)
        for name, val in vars(module).items()
        if not name.startswith("_")
        and inspect.isfunction(val)
        and val.__module__ == module.__name__
        and _can_call_without_args(val)
        and _returns_model_annotation(val)
    ]
    if len(annotated) == 1:
        return _resolve_target_object(annotated[0][1], f"{module_spec}:{annotated[0][0]}")

    candidates = [
        name
        for name, val in vars(module).items()
        if not name.startswith("_")
        and inspect.isfunction(val)
        and val.__module__ == module.__name__
        and _can_call_without_args(val)
    ]
    hint = f" (candidates: {', '.join(candidates)})" if candidates else ""
    raise ValueError(f"could not auto-detect a unique Model factory in {module_spec}; specify :<attr>{hint}")


def _format_report_summary(report: dict, *, export_allowed: bool | None = None) -> str:
    checks = report["checks"]
    adopted = [c for c in checks if c.get("adopted", True)]
    alternatives = [c for c in checks if not c.get("adopted", True)]
    counts = Counter(c["status"] for c in adopted)
    lines = [
        f"adopted checks: {counts['pass']} pass, {counts['fail']} fail, {counts['not_evaluated']} not_evaluated"
        + ("" if export_allowed is None else f" | export_allowed={str(export_allowed).lower()}"),
    ]
    if alternatives:
        alt_counts = Counter(c["status"] for c in alternatives)
        lines.append(
            f"alternative plans: {alt_counts['pass']} pass, {alt_counts['fail']} fail, "
            f"{alt_counts['not_evaluated']} not_evaluated"
        )
    required = set(report.get("required", ()))
    blocking = [
        c for c in adopted
        if c["status"] == "fail" or (c["rule"] in required and c["status"] != "pass")
    ]
    for item in blocking:
        loc_count = len(item.get("locations", ()))
        loc_note = f" [{loc_count} location(s)]" if loc_count else ""
        lines.append(f"  [{item['status']}] {item['rule']} {item['target']}: {item['message']}{loc_note}")
    return "\n".join(lines)


def _cmd_preflight(args: argparse.Namespace) -> int:
    model = load_model(args.target)
    report = model.preflight()
    failed = any(c.get("adopted", True) and c["status"] == "fail" for c in report["checks"])
    if args.json:
        print(json.dumps({"preflight_passed": not failed, "report": report}, indent=2, ensure_ascii=False))
    else:
        print(_format_report_summary(report))
        print("note: preflight validates IR and feature_thickness only; run 'typedsolid check' for full geometry/DFM/FEM checks.")
    return 1 if failed else 0


def _stderr_progress(quiet: bool) -> Any:
    if quiet:
        return None

    def report(stage: str) -> None:
        print(f"[typedsolid] {stage}", file=sys.stderr)

    return report


def _cmd_check(args: argparse.Namespace) -> int:
    model = load_model(args.target)
    from .cadquery import build

    result = build(model, cache_dir=args.cache_dir, progress=_stderr_progress(args.quiet or args.json))
    allowed = result.export_allowed
    if args.json:
        payload = {
            "export_allowed": allowed,
            "report": result.report,
            "fields": [
                {"case": f["case"], "quantity": f["quantity"], "part": f["part"], "unit": f["unit"]}
                for f in result.fields
            ],
        }
        print(json.dumps(payload, indent=2, ensure_ascii=False))
    else:
        print(_format_report_summary(result.report, export_allowed=allowed))
    return 0 if allowed else 1


def _cmd_export(args: argparse.Namespace) -> int:
    model = load_model(args.target)
    from .cadquery import export

    try:
        manifest = export(
            model,
            args.output,
            timeout_s=args.timeout_s,
            cache_dir=args.cache_dir,
            progress=_stderr_progress(args.quiet or args.json),
            isolated=not args.no_isolated,
            figures=not args.no_figures,
        )
    except ValueError as error:
        text = str(error)
        if text.startswith("export blocked:"):
            notes = getattr(error, "__notes__", ())
            if args.json:
                raw_failures = text.removeprefix("export blocked:").strip()
                print(
                    json.dumps(
                        {"export_allowed": False, "failures": json.loads(raw_failures), "notes": list(notes)},
                        indent=2,
                        ensure_ascii=False,
                    )
                )
            else:
                print(text, file=sys.stderr)
                for note in notes:
                    print(note, file=sys.stderr)
            return 1
        raise

    if args.json:
        print(json.dumps(manifest, indent=2, ensure_ascii=False))
    else:
        print(_format_report_summary(manifest["report"], export_allowed=True))
        print(f"output: {args.output}")
        for filename in sorted(manifest["files_sha256"]):
            print(f"  {filename} ({manifest['files_sha256'][filename][:12]}...)")
    return 0


def _cmd_catalog(args: argparse.Namespace) -> int:
    if args.board_id is None:
        entries = [asdict(entry) for entry in BOARDS.values()]
        if args.json:
            print(json.dumps(entries, indent=2, ensure_ascii=False))
        else:
            for item in BOARDS.values():
                height = "-" if item.overall_height_mm is None else f"{item.overall_height_mm:g} mm"
                print(
                    f"{item.id:28s}  {item.length_mm:6.2f} x {item.width_mm:5.2f} mm  "
                    f"height={height:8s}  holes={len(item.mounting_holes)}  connectors={len(item.connectors)}  ({item.name})"
                )
        return 0

    entry = board(args.board_id)
    if args.json:
        print(json.dumps(asdict(entry), indent=2, ensure_ascii=False))
        return 0
    print(f"{entry.id}: {entry.name}")
    print(f"  outline: {entry.length_mm:g} x {entry.width_mm:g} mm")
    print(f"  pcb_thickness_mm: {entry.pcb_thickness_mm}")
    print(f"  overall_height_mm: {entry.overall_height_mm}")
    print(f"  mounting_holes ({len(entry.mounting_holes)}):")
    for idx, hole_item in enumerate(entry.mounting_holes):
        dia = "unspecified" if hole_item.diameter_mm is None else f"Ø{hole_item.diameter_mm:g} mm"
        print(f"    [{idx}] ({hole_item.center[0]:g}, {hole_item.center[1]:g}) mm, {dia}")
    print(f"  connectors ({len(entry.connectors)}):")
    for conn in entry.connectors:
        print(f"    {conn.id}: edge={conn.edge}, offset={conn.offset_mm:g} mm")
    print(f"  source: {entry.source.title} [{entry.source.revision}] ({entry.source.section})")
    print(f"  url: {entry.source.url}")
    return 0


def _cmd_cache(args: argparse.Namespace) -> int:
    removed = cache.clear(args.root)
    if args.json:
        print(json.dumps({"removed": removed, "root": str(args.root)}, indent=2, ensure_ascii=False))
    else:
        print(f"removed {removed} cache file(s)")
    return 0


def _cmd_lint(args: argparse.Namespace) -> int:
    issues = []
    module_part = args.target.partition(":")[0]
    py_path = Path(module_part)
    if py_path.is_file() and py_path.suffix.lower() == ".py":
        issues.extend(lint_python_source(py_path.read_text(encoding="utf-8"), str(py_path)))
    if not any(i.code == "TS000" for i in issues):
        try:
            model = load_model(args.target)
            issues.extend(lint_model(model))
        except Exception as err:
            from .lint import LintIssue

            issues.append(LintIssue("TS001", "error", args.target, str(err)))
    report = LintReport(args.target, tuple(issues))
    passed = report.ok(strict=args.strict)
    if args.json:
        print(json.dumps(report.to_dict(), indent=2, ensure_ascii=False))
    else:
        print(f"lint {args.target}: {report.error_count} error(s), {report.warning_count} warning(s)")
        for issue in report.issues:
            loc = f":{issue.line}" if issue.line is not None else ""
            print(f"  [{issue.severity}] {issue.code} {issue.target}{loc}: {issue.message}")
            if issue.hint:
                print(f"    hint: {issue.hint}")
    return 0 if passed else 1


def _cmd_schema(args: argparse.Namespace) -> int:
    text = json.dumps(ir_json_schema(), indent=2, ensure_ascii=False) + "\n"
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text, encoding="utf-8")
        print(f"wrote JSON Schema to {args.output}")
    else:
        sys.stdout.write(text)
    return 0


def _cmd_inspect(args: argparse.Namespace) -> int:
    model = load_model(args.target)
    raw = model.to_json()
    if args.ir:
        print(json.dumps(json.loads(raw), indent=2, ensure_ascii=False))
        return 0
    data = json.loads(raw)
    from .lint import _shape_aabb

    part_summaries = []
    for part, norm_part in zip(model.parts, data["parts"]):
        adds = [_shape_aabb(f.shape) for f in part.features if f.operation == "add"]
        low = [min(b[0][i] for b in adds) for i in range(3)]
        high = [max(b[1][i] for b in adds) for i in range(3)]
        dims = [round(high[i] - low[i], 6) for i in range(3)]
        part_summaries.append({
            "id": part.id,
            "add_features": sum(1 for f in part.features if f.operation == "add"),
            "cut_features": sum(1 for f in part.features if f.operation == "cut"),
            "aabb_min_mm": low,
            "aabb_max_mm": high,
            "size_mm": dims,
            "adopted_plan": norm_part["adopted"],
            "plans": [p["id"] for p in norm_part["manufacturing"]],
        })
    summary = {
        "schema_version": data["schema_version"],
        "units": data["units"],
        "parts": part_summaries,
        "keepouts": [k["id"] for k in data["keepouts"]],
        "sweeps": len(data.get("sweeps", ())),
        "assembly_steps": [s["id"] for s in data.get("assembly", {}).get("steps", ())],
        "fasteners": [f["id"] for f in data.get("fasteners", ())],
        "snap_fits": [s["id"] for s in data.get("snap_fits", ())],
        "connectors": [c["id"] for c in data.get("connectors", ())],
        "joints": [j["id"] for j in data.get("joints", ())],
        "strap_holes": [s["id"] for s in data.get("strap_holes", ())],
        "tolerances": [t["id"] for t in data.get("tolerances", ())],
        "structural_cases": [c["id"] for c in data.get("analyses", {}).get("structural", ())],
        "thermal_cases": [c["id"] for c in data.get("analyses", {}).get("thermal", ())],
        "modal_cases": [c["id"] for c in data.get("analyses", {}).get("modal", ())],
        "stability_cases": [c["id"] for c in data.get("analyses", {}).get("stability", ())],
        "voxel_mm": data["policy"]["voxel_mm"],
    }
    if args.json:
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    else:
        print(f"IR v{summary['schema_version']} ({summary['units']}), voxel_mm={summary['voxel_mm']}")
        for p in part_summaries:
            s = p["size_mm"]
            print(
                f"  part {p['id']}: {s[0]:g} x {s[1]:g} x {s[2]:g} mm "
                f"(+{p['add_features']} add, -{p['cut_features']} cut, plan={p['adopted_plan']})"
            )
        print(
            f"  keepouts={len(summary['keepouts'])}, sweeps={summary['sweeps']}, "
            f"fasteners={len(summary['fasteners'])}, connectors={len(summary['connectors'])}, "
            f"joints={len(summary['joints'])}, strap_holes={len(summary['strap_holes'])}, tolerances={len(summary['tolerances'])}, "
            f"structural={len(summary['structural_cases'])}, thermal={len(summary['thermal_cases'])}, "
            f"modal={len(summary['modal_cases'])}, stability={len(summary['stability_cases'])}"
        )
    return 0


def _cmd_orient(args: argparse.Namespace) -> int:
    from .orient import recommend_part_orientations

    model = load_model(args.target)
    part_ids = [args.part] if args.part is not None else [p.id for p in model.parts]
    advices = [recommend_part_orientations(model, pid, include_tilts=args.tilts) for pid in part_ids]
    if args.json:
        print(json.dumps([a.to_dict() for a in advices], indent=2, ensure_ascii=False))
        return 0
    for advice in advices:
        cur = advice.current_orientation
        rec = advice.recommended_orientation
        cur_txt = cur.up if cur.tilt_deg == 0.0 else f"{cur.up} (turn={cur.turn_deg:g}°, tilt={cur.tilt_deg:g}°)"
        rec_txt = rec.up if rec.tilt_deg == 0.0 else f"{rec.up} (turn={rec.turn_deg:g}°, tilt={rec.tilt_deg:g}°)"
        state = "CHANGE RECOMMENDED" if advice.needs_change else "OPTIMAL"
        print(f"part {advice.part} (plan {advice.adopted_plan}): current={cur_txt} -> recommended={rec_txt} [{state}]")
        for cand in advice.candidates[:5]:
            o = cand.orientation
            label = o.up if o.tilt_deg == 0.0 else f"{o.up}:turn{o.turn_deg:g}:tilt{o.tilt_deg:g}"
            status = "feasible" if cand.feasible else "infeasible"
            notes = f" ({'; '.join(cand.notes)})" if cand.notes else ""
            print(
                f"  [{status:10s}] {label:22s} unsupported={cand.unsupported_mm3:7.1f} mm³ "
                f"support={cand.support_volume_mm3:7.1f} mm³ (ratio={cand.support_ratio:.2f}) "
                f"trapped={cand.trapped_support_mm3:6.1f} mm³ bed={cand.bed_area_mm2:6.1f} mm² "
                f"height={cand.build_height_mm:5.1f} mm{notes}"
            )
        for tip in advice.geometry_suggestions:
            print(f"  suggestion: {tip}")
    return 0


def _cmd_view(args: argparse.Namespace) -> int:
    from .server import build_viewer_snapshot

    snap = build_viewer_snapshot(
        args.target,
        cache_dir=args.cache_dir,
        title=args.title,
        progress=_stderr_progress(args.quiet or args.json),
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(snap.html, encoding="utf-8")
    if args.json:
        print(
            json.dumps(
                {
                    "viewer": str(args.output),
                    "checks": len(snap.report["checks"]),
                    "lint_errors": snap.lint["errors"],
                    "lint_warnings": snap.lint["warnings"],
                },
                indent=2,
                ensure_ascii=False,
            )
        )
    else:
        print(f"wrote 3D viewer: {args.output}")
    return 0


def _cmd_serve(args: argparse.Namespace) -> int:
    from .server import serve_viewer

    serve_viewer(
        args.target,
        host=args.host,
        port=args.port,
        cache_dir=args.cache_dir,
        watch=args.watch,
        on_log=lambda msg: print(f"[typedsolid] {msg}", file=sys.stderr),
    )
    return 0


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="typedsolid", description="TypedSolid 検証・出力・部品catalog CLI")
    sub = parser.add_subparsers(dest="command", required=True)

    p_pre = sub.add_parser("preflight", help="CadQueryを使わずにIR検証と最小feature寸法だけを検査する")
    p_pre.add_argument("target", help="model.json または path/to/file.py[:factory] または module[:factory]")
    p_pre.add_argument("--json", action="store_true", help="結果をJSONで出力する")
    p_pre.set_defaults(handler=_cmd_preflight)

    p_lint = sub.add_parser("lint", help="CadQueryを使わずにAST規約・共面cut・量子化・出典・検査設定を高速静的検査する")
    p_lint.add_argument("target", help="model.json または path/to/file.py[:factory] または module[:factory]")
    p_lint.add_argument("--strict", action="store_true", help="warningが存在する場合も終了コード1とする")
    p_lint.add_argument("--json", action="store_true", help="結果をJSONで出力する")
    p_lint.set_defaults(handler=_cmd_lint)

    p_ins = sub.add_parser("inspect", help="CadQueryを使わずに部品寸法・feature構成または正規化IR JSONを表示する")
    p_ins.add_argument("target", help="model.json または path/to/file.py[:factory] または module[:factory]")
    p_ins.add_argument("--ir", action="store_true", help="正規化済みのIR v15 JSON全文を出力する")
    p_ins.add_argument("--json", action="store_true", help="構造要約をJSONで出力する")
    p_ins.set_defaults(handler=_cmd_inspect)

    p_ori = sub.add_parser("orient", help="CadQueryを使わずに製造姿勢のシミュレーション比較と形状修正提案を表示する")
    p_ori.add_argument("target", help="model.json または path/to/file.py[:factory] または module[:factory]")
    p_ori.add_argument("--part", help="評価する部品id (省略時は全部品)")
    p_ori.add_argument("--tilts", action="store_true", help="45°傾斜姿勢も候補に含めて評価する")
    p_ori.add_argument("--json", action="store_true", help="結果をJSONで出力する")
    p_ori.set_defaults(handler=_cmd_orient)

    p_sch = sub.add_parser("schema", help="IR v15のJSON Schema (Draft 2020-12) を出力する (CadQuery不要)")
    p_sch.add_argument("-o", "--output", type=Path, help="出力先ファイル (省略時は標準出力)")
    p_sch.set_defaults(handler=_cmd_schema)

    p_chk = sub.add_parser("check", help="B-Rep・組立・製造法別voxel・FEM解析の全検査を実行する (ファイル出力なし)")
    p_chk.add_argument("target", help="model.json または path/to/file.py[:factory] または module[:factory]")
    p_chk.add_argument("--cache-dir", type=Path, help="部品単位の生成cacheを置くdirectory")
    p_chk.add_argument("--json", action="store_true", help="結果をJSONで出力する")
    p_chk.add_argument("--quiet", action="store_true", help="進行状況の表示を抑止する")
    p_chk.set_defaults(handler=_cmd_check)

    p_view = sub.add_parser("view", help="検査の合否にかかわらず単体の3D Web Viewer HTMLを生成する (モデルまたはSTL/STEP)")
    p_view.add_argument("target", help="model.json、path/to/file.py[:factory]、または .stl/.step")
    p_view.add_argument("-o", "--output", type=Path, default=Path(".work/viewer.html"), help="書き出すHTMLのpath")
    p_view.add_argument("--cache-dir", type=Path, help="部品単位の生成cacheを置くdirectory")
    p_view.add_argument("--title", help="viewerの題名")
    p_view.add_argument("--json", action="store_true", help="結果をJSONで出力する")
    p_view.add_argument("--quiet", action="store_true", help="進行状況の表示を抑止する")
    p_view.set_defaults(handler=_cmd_view)

    p_srv = sub.add_parser("serve", help="ローカルHTTPサーバで3D Web Viewer GUIを配信する (--watchで保存時に自動再build)")
    p_srv.add_argument("target", help="model.json、path/to/file.py[:factory]、または .stl/.step")
    p_srv.add_argument("--host", default="127.0.0.1", help="待受アドレス (既定: 127.0.0.1)")
    p_srv.add_argument("--port", type=int, default=8765, help="待受ポート (既定: 8765、0で自動割当)")
    p_srv.add_argument("--watch", action="store_true", help="対象ファイルの変更を監視し自動で再build・自動更新する")
    p_srv.add_argument("--cache-dir", type=Path, help="部品単位の生成cacheを置くdirectory")
    p_srv.set_defaults(handler=_cmd_serve)

    p_exp = sub.add_parser("export", help="全検査を実行し、合格した場合のみ新規directoryへSTL/STEP/図表/reportを出力する")
    p_exp.add_argument("target", help="model.json または path/to/file.py[:factory] または module[:factory]")
    p_exp.add_argument("-o", "--output", type=Path, required=True, help="新規作成する出力先directory")
    p_exp.add_argument("--cache-dir", type=Path, help="部品単位の生成cacheを置くdirectory")
    p_exp.add_argument("--timeout-s", type=float, default=600.0, help="隔離子processの制限時間 (秒)")
    p_exp.add_argument("--no-figures", action="store_true", help="断面図・投影図・3D viewerの生成を省く")
    p_exp.add_argument("--no-isolated", action="store_true", help="子processに隔離せず同一processで実行する")
    p_exp.add_argument("--json", action="store_true", help="manifestまたは拒否理由をJSONで出力する")
    p_exp.add_argument("--quiet", action="store_true", help="進行状況の表示を抑止する")
    p_exp.set_defaults(handler=_cmd_export)

    p_cat = sub.add_parser("catalog", help="登録済み基板の一覧または寸法・出典を表示する (CadQuery不要)")
    p_cat.add_argument("board_id", nargs="?", help="詳細を表示する基板id (省略時は一覧)")
    p_cat.add_argument("--json", action="store_true", help="結果をJSONで出力する")
    p_cat.set_defaults(handler=_cmd_catalog)

    p_cache = sub.add_parser("cache", help="部品単位の生成cacheを管理する (CadQuery不要)")
    cache_sub = p_cache.add_subparsers(dest="cache_command", required=True)
    p_clear = cache_sub.add_parser("clear", help="cache項目を削除する")
    p_clear.add_argument("root", type=Path, help="cacheのroot directory")
    p_clear.add_argument("--json", action="store_true", help="結果をJSONで出力する")
    p_clear.set_defaults(handler=_cmd_cache)

    sub.add_parser("external", help="外部のSTL/STEPファイルに最終形状のruleを適用する (typedsolid.externalへ委譲)")
    return parser


def main(argv: list[str] | None = None) -> int:
    tokens = list(sys.argv[1:] if argv is None else argv)
    if tokens and tokens[0] == "external":
        from . import external

        return external.main(tokens[1:])

    parser = _build_parser()
    args = parser.parse_args(tokens)
    try:
        return int(args.handler(args))
    except (FileNotFoundError, FileExistsError, KeyError, AttributeError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        for note in getattr(error, "__notes__", ()):
            print(note, file=sys.stderr)
        return 2
