"""Linter、JSON Schema、inspect/view CLI、およびローカルLive-Watch Web Viewerサーバの検証。"""

import contextlib
from dataclasses import replace
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import urllib.request

from typedsolid import (
    Box, Fdm, Feature, ManufacturingPlan, Material, Model, Part, PlugSource, Policy, connector_opening, hole,
    ir_json_schema, lint_model, lint_python_source, round_edge,
)
from typedsolid.cli import main
from typedsolid.server import ViewerWatchServer


class LinterAndSchemaTests(unittest.TestCase):
    def test_py_typed_marker_is_present(self):
        import typedsolid

        marker = Path(typedsolid.__file__).resolve().parent / "py.typed"
        self.assertTrue(marker.is_file())

    def test_json_schema_covers_ir_v17_chamfer_rotation_and_hook_features(self):
        schema = ir_json_schema()
        self.assertEqual(schema["$schema"], "https://json-schema.org/draft/2020-12/schema")
        self.assertEqual(schema["properties"]["schema_version"]["maximum"], 17)
        self.assertFalse(schema["additionalProperties"])
        defs = schema["$defs"]
        self.assertIn("ChamferShape", defs)
        self.assertIn("Rotation", defs)
        self.assertIn("hook_features", defs["SnapFit"]["properties"])
        self.assertIn("ModalCase", defs)
        self.assertIn("StabilityCase", defs)
        self.assertIn("Joint", defs)
        self.assertIn("StrapHole", defs)
        self.assertIn("ToleranceFit", defs)
        self.assertEqual(len(defs["Rule"]["enum"]), 33)

    def test_ast_linter_catches_topology_selectors_and_import_side_effects(self):
        bad_code = (
            "import cadquery as cq\n"
            "from typedsolid.cadquery import export\n"
            "part = cq.Workplane('XY').box(10, 10, 10).edges('|Z').fillet(1.0)\n"
            "export(model, '.work/out')\n"
        )
        issues = lint_python_source(bad_code, "bad_model.py")
        codes = {i.code for i in issues}
        self.assertIn("TS012", codes)
        self.assertIn("TS011", codes)
        syntax_issues = lint_python_source("def broken(:\n", "broken.py")
        self.assertEqual([i.code for i in syntax_issues], ["TS000"])

    def test_semantic_linter_detects_each_authoring_hazard(self):
        # TS002(薄feature), TS003(共面穴), TS004(空振りcut), TS005(孤立add), TS006(重複),
        # TS007(粗格子), TS008(placeholder出典), TS009(required strength), TS010(造形板底面round_edge)
        plan = ManufacturingPlan("fdm", Fdm(min_wall_mm=1.2), "TODO: measure printer")
        mat = Material("m", "PLA", "TBD")
        conn = connector_opening(
            "usb", "p", "minus_y", (10.0, 5.0), (6.0, 3.0),
            plug_span=(1.0, 8.0), wall_span=(-1.0, 3.0), clearance_mm=0.5,
            source=PlugSource("other", "FIXME"),
        )
        part = Part(
            "p",
            (
                Feature("body", Box((0.0, 0.0, 0.0), (20.0, 20.0, 10.0)), "base"),
                Feature("body_dup", Box((0.0, 0.0, 0.0), (20.0, 20.0, 10.0)), "base"),
                Feature("floating", Box((40.0, 40.0, 0.0), (45.0, 45.0, 0.5)), " generic" if False else "generic"),
                hole("coplanar_bore", "z", (10.0, 10.0), 3.0, (0.0, 10.5)),
                Feature("missed_cut", Box((80.0, 80.0, 0.0), (85.0, 85.0, 5.0)), operation="cut"),
                round_edge("bed_round", "y", (0.0, 0.0), 2.0, (-0.5, 20.5), ("plus_x", "plus_z")),
                conn.feature,
            ),
            material="m",
            manufacturing=(plan,),
        )
        policy = Policy(min_feature_mm=1.0, voxel_mm=1.0, required=(*Policy().required, "strength"))
        model = Model((part,), sweeps=(conn.sweep,), materials=(mat,), connectors=(conn.connector,), policy=policy)
        codes = {i.code for i in lint_model(model)}
        for expected in ("TS002", "TS003", "TS004", "TS005", "TS006", "TS007", "TS008", "TS009", "TS010"):
            self.assertIn(expected, codes, f"missing {expected} in {codes}")

    def test_uno_r4_enclosure_passes_strict_lint_with_zero_warnings(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = main(["lint", "examples/uno_r4_enclosure.py", "--strict", "--json"])
        self.assertEqual(code, 0, out.getvalue())
        payload = json.loads(out.getvalue())
        self.assertEqual((payload["errors"], payload["warnings"]), (0, 0))

    def test_lint_inspect_and_schema_do_not_import_cadquery(self):
        script = (
            "import sys; from typedsolid.cli import main; "
            "assert main(['lint', 'examples/uno_r4_enclosure.py', '--strict', '--json']) == 0; "
            "assert main(['inspect', 'examples/uno_r4_enclosure.py', '--json']) == 0; "
            "assert main(['schema']) == 0; "
            "assert 'cadquery' not in sys.modules"
        )
        proc = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False)
        self.assertEqual(proc.returncode, 0, proc.stderr)


class ViewerCliAndServerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        Path(".work").mkdir(exist_ok=True)

    def test_view_cli_writes_viewer_even_when_model_fails_and_embeds_lint(self):
        with tempfile.TemporaryDirectory(dir=".work") as root:
            root_path = Path(root)
            bad_json = root_path / "wip.json"
            plan = ManufacturingPlan("fdm", Fdm(), "TODO")
            # floating 部品で single_solid が fail し、さらに TS005/TS008 warning を持つ途中モデル。
            wip = Model((
                Part(
                    "wip",
                    (
                        Feature("a", Box((0.0, 0.0, 0.0), (10.0, 10.0, 5.0))),
                        Feature("b", Box((20.0, 0.0, 0.0), (30.0, 10.0, 5.0))),
                    ),
                    manufacturing=(plan,),
                ),
            ))
            bad_json.write_text(wip.to_json(), encoding="utf-8")
            viewer_path = root_path / "wip_viewer.html"
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                code = main(["view", str(bad_json), "-o", str(viewer_path), "--json"])
            self.assertEqual(code, 0)
            self.assertTrue(viewer_path.is_file())
            html = viewer_path.read_text(encoding="utf-8")
            self.assertIn("TS005", html)
            self.assertIn("TS008", html)

    def test_live_watch_server_serves_endpoints_and_rebuilds_on_edit(self):
        with tempfile.TemporaryDirectory(dir=".work") as root:
            json_path = Path(root) / "live.json"
            first = Model((Part("box", (Feature("b", Box((0.0, 0.0, 0.0), (10.0, 10.0, 4.0))),)),))
            json_path.write_text(first.to_json(), encoding="utf-8")

            with ViewerWatchServer(str(json_path), host="127.0.0.1", port=0, watch=False) as server:
                with urllib.request.urlopen(server.url, timeout=5) as resp:
                    html = resp.read().decode("utf-8")
                self.assertIn('"live_reload":true', html)

                with urllib.request.urlopen(f"{server.url}__typedsolid_status", timeout=5) as resp:
                    status1 = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(status1["revision"], 1)
                self.assertIsNone(status1["error"])

                with urllib.request.urlopen(f"{server.url}api/report.json", timeout=5) as resp:
                    report = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(any(c["rule"] == "single_solid" for c in report["checks"]))

                with urllib.request.urlopen(f"{server.url}api/lint.json", timeout=5) as resp:
                    lint_data = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(lint_data["ok"])

                # モデルを更新して rebuild() を呼ぶと revision が進み HTML が更新される。
                second = replace(first, parts=(Part("box_v2", (Feature("b", Box((0.0, 0.0, 0.0), (12.0, 10.0, 4.0))),)),))
                json_path.write_text(second.to_json(), encoding="utf-8")
                server.rebuild()

                with urllib.request.urlopen(f"{server.url}__typedsolid_status", timeout=5) as resp:
                    status2 = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(status2["revision"], 2)
                with urllib.request.urlopen(server.url, timeout=5) as resp:
                    html2 = resp.read().decode("utf-8")
                self.assertIn("box_v2", html2)

                # 不正なJSONを保存してもサーバは落ちず、直前の正常HTMLを保ったまま error を返す。
                json_path.write_text("{broken json", encoding="utf-8")
                server.rebuild()
                with urllib.request.urlopen(f"{server.url}__typedsolid_status", timeout=5) as resp:
                    status3 = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(status3["revision"], 2)
                self.assertIsNotNone(status3["error"])


if __name__ == "__main__":
    unittest.main()
