"""統合CLI (preflight、check、export、catalog、cache、external) の検証。"""

import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from examples.board_tray import board_tray
from typedsolid import Box, Feature, Model, Part, Policy
from typedsolid.cli import load_model, main


class CliTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        Path(".work").mkdir(exist_ok=True)

    def _run_cli(self, *argv: str) -> tuple[int, str, str]:
        out = io.StringIO()
        err = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = main(list(argv))
        return code, out.getvalue(), err.getvalue()

    def test_preflight_and_catalog_do_not_import_cadquery(self):
        """軽量コマンド (preflight, catalog, cache) がcadqueryを読み込まずに完了することを確かめる。"""
        script = (
            "import sys; from typedsolid.cli import main; "
            "assert main(['catalog', '--json']) == 0; "
            "assert main(['preflight', 'examples/uno_r4_enclosure.py', '--json']) == 0; "
            "assert 'cadquery' not in sys.modules"
        )
        proc = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, check=False)
        self.assertEqual(proc.returncode, 0, proc.stderr)

    def test_load_model_supports_py_stem_annotated_attr_and_json(self):
        self.assertEqual(load_model("examples/board_tray.py").to_json(), board_tray().to_json())
        self.assertEqual(load_model("examples/board_tray.py:board_tray").to_json(), board_tray().to_json())
        self.assertTrue(load_model("examples/bracket_analysis.py").to_json())

        with tempfile.TemporaryDirectory(dir=".work") as root:
            json_path = Path(root) / "tray.json"
            json_path.write_text(board_tray().to_json(), encoding="utf-8")
            self.assertEqual(load_model(str(json_path)).to_json(), board_tray().to_json())

    def test_catalog_list_and_single_board_and_unknown_board(self):
        code, out, _ = self._run_cli("catalog", "arduino_uno_r4_wifi", "--json")
        self.assertEqual(code, 0)
        data = json.loads(out)
        self.assertEqual(data["id"], "arduino_uno_r4_wifi")
        self.assertEqual(data["length_mm"], 68.58)

        code, _, err = self._run_cli("catalog", "nonexistent_board")
        self.assertEqual(code, 2)
        self.assertIn("error:", err)

    def test_preflight_pass_and_fail_exit_codes(self):
        code, out, _ = self._run_cli("preflight", "examples/board_tray.py", "--json")
        self.assertEqual(code, 0)
        self.assertTrue(json.loads(out)["preflight_passed"])

        with tempfile.TemporaryDirectory(dir=".work") as root:
            thin_json = Path(root) / "thin.json"
            thin_model = Model((Part("p", (Feature("f", Box((0.0, 0.0, 0.0), (10.0, 10.0, 0.4))),)),), policy=Policy(min_feature_mm=1.2))
            thin_json.write_text(thin_model.to_json(), encoding="utf-8")
            code, out, _ = self._run_cli("preflight", str(thin_json), "--json")
            self.assertEqual(code, 1)
            self.assertFalse(json.loads(out)["preflight_passed"])

    def test_check_export_external_and_cache_clear_round_trip(self):
        with tempfile.TemporaryDirectory(dir=".work") as root:
            root_path = Path(root)
            cache_dir = root_path / "cache"
            out_dir = root_path / "tray_out"

            code, out, _ = self._run_cli("check", "examples/board_tray.py", "--cache-dir", str(cache_dir), "--json")
            self.assertEqual(code, 0, out)
            self.assertTrue(json.loads(out)["export_allowed"])

            code, out, err = self._run_cli(
                "export", "examples/board_tray.py", "-o", str(out_dir),
                "--cache-dir", str(cache_dir), "--no-isolated", "--no-figures", "--json",
            )
            self.assertEqual(code, 0, err)
            manifest = json.loads(out)
            self.assertIn("board_tray.stl", manifest["files_sha256"])

            # 書き出した model.json をそのまま再入力として check できること。
            code, out, _ = self._run_cli("check", str(out_dir / "model.json"), "--quiet", "--json")
            self.assertEqual(code, 0)
            self.assertTrue(json.loads(out)["export_allowed"])

            # external サブコマンドへ委譲して、出力した STL を検査できること。
            code, out, err = self._run_cli("external", str(out_dir / "board_tray.stl"), "--json")
            self.assertEqual(code, 0, err)
            ext_checks = json.loads(out)
            self.assertTrue(all(c["status"] == "pass" for c in ext_checks), ext_checks)

            # 欠陥モデルの export は code 1 で拒否し、.rejected を残し STL を書かないこと。
            bad_json = root_path / "bad.json"
            bad_model = Model((Part("p", (Feature("f", Box((0.0, 0.0, 0.0), (10.0, 10.0, 0.4))),)),))
            bad_json.write_text(bad_model.to_json(), encoding="utf-8")
            bad_out = root_path / "bad_out"
            code, out, _ = self._run_cli("export", str(bad_json), "-o", str(bad_out), "--no-isolated", "--no-figures", "--json")
            self.assertEqual(code, 1)
            self.assertFalse(json.loads(out)["export_allowed"])
            self.assertFalse(bad_out.exists())
            self.assertTrue((root_path / "bad_out.rejected" / "report.json").is_file())

            code, out, _ = self._run_cli("cache", "clear", str(cache_dir), "--json")
            self.assertEqual(code, 0)
            self.assertGreater(json.loads(out)["removed"], 0)


if __name__ == "__main__":
    unittest.main()
