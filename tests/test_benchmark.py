"""Executa o benchmark em escala reduzida para garantir que ele é reproduzível."""

import importlib.util
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "benchmark_bench.py"


def load_benchmark():
    spec = importlib.util.spec_from_file_location("benchmark_bench", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class BenchmarkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_benchmark()

    def test_small_run_reports_serial_and_curve_metrics(self):
        result = self.module.run_benchmark(frames=300, points=300, iterations=1)
        serial = result["read_serial"]
        self.assertEqual(serial["frames"], 300)
        self.assertGreater(serial["no_csv"]["best_frames_s"], 0)
        self.assertGreater(serial["csv"]["best_frames_s"], 0)
        curves = result["curves"]
        self.assertEqual(curves["points"], 300)
        for key in ("six_individual", "six_combined", "two_visible"):
            self.assertGreater(curves[key]["best_ms"], 0)
        self.assertIn(curves["implementation"], ("gui", "plot_data"))


if __name__ == "__main__":
    unittest.main()
