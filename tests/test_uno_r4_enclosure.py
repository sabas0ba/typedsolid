"""Arduino UNO R4 WiFi 薄肉2部品筐体作例の回帰検査。"""

import unittest

from examples.uno_r4_enclosure import uno_r4_enclosure
from typedsolid.cadquery import build


class UnoR4EnclosureTests(unittest.TestCase):
    def test_adopted_plan_passes_all_rules_including_thin_wall_thermal_and_counterbores(self):
        result = build(uno_r4_enclosure())
        self.assertTrue(result.export_allowed, [c for c in result.report["checks"] if c["status"] == "fail"])

        checks = result.report["checks"]
        heat = next(c for c in checks if c["target"] == "uno_heat/temperature")
        self.assertEqual(heat["status"], "pass", heat["message"])
        self.assertIn("thin walls as one-element-thick plates in", heat["message"])

        # 座ぐり付き蓋ネジ4本すべてで頭ポケット込みのthrough検査が評価・合格していること。
        for corner in ("fl", "fr", "bl", "br"):
            through = next(c for c in checks if c["target"] == f"lid_{corner}/through")
            self.assertEqual(through["status"], "pass", through["message"])
            self.assertIn("head pocket", through["message"])

        # 正立の比較用蓋案 (fdm_upright) は天板下面に支えが無く support_free に落ちる。
        upright_support = next(
            c for c in checks if c.get("plan") == "fdm_upright" and c["rule"] == "support_free"
        )
        self.assertEqual(upright_support["status"], "fail")


if __name__ == "__main__":
    unittest.main()
