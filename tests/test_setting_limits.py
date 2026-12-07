"""Confere a tabela C++ de limites com a cópia usada pelo painel."""

from pathlib import Path
import re
import unittest

from pendulum_bench.settings import SETTING_LIMITS, WIRE_SETTINGS_FIELDS


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "src/config/bench_settings.cpp"


class SettingLimitsTests(unittest.TestCase):
    def test_cpp_table_matches_panel_limits_and_order(self):
        text = SOURCE.read_text(encoding="utf-8")
        table = re.search(
            r"std::array<SettingLimit, 48> limits = \{\{(.*?)\n\s*\}\};",
            text,
            re.S,
        )
        self.assertIsNotNone(table)
        entries = re.findall(
            r"\{\s*(-?\d+)\s*,\s*(-?\d+)\s*\}\s*,\s*//\s*([a-z0-9_]+)",
            table.group(1),
        )
        self.assertEqual(len(entries), 48)
        cpp = {name: (int(minimum), int(maximum)) for minimum, maximum, name in entries}
        self.assertEqual(list(cpp), list(WIRE_SETTINGS_FIELDS))
        self.assertEqual(cpp, SETTING_LIMITS)


if __name__ == "__main__":
    unittest.main()
