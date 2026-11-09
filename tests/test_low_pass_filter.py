"""Valida a resposta dos filtros a sinais de teste."""

from pathlib import Path
import subprocess
import tempfile
import unittest


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class LowPassFilterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.directory.cleanup)
        cls.executable = Path(cls.directory.name) / "low_pass_filter"
        subprocess.run([
            "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{PROJECT_ROOT / 'src'}",
            str(PROJECT_ROOT / "tests/test_low_pass_filter.cpp"),
            str(PROJECT_ROOT / "src/filters/low_pass_filter.cpp"),
            "-o", str(cls.executable),
        ], check=True, capture_output=True, text=True)

    def run_case(self, case):
        result = subprocess.run([str(self.executable), case], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_iir_butterworth_frequency_response(self):
        self.run_case("iir")

    def test_book_example_frequency_response(self):
        self.run_case("book")

    def test_fir_cutoff_linear_phase_and_finite_response(self):
        self.run_case("fir")

    def test_invalid_configuration_preserves_running_filter(self):
        self.run_case("validation")

    def test_constant_input_reset_and_nonfinite_samples(self):
        self.run_case("dc")

    def test_supported_orders_and_iir_stability(self):
        self.run_case("stability")

    def test_unconfigured_filter_and_copy_without_allocation(self):
        self.run_case("unconfigured")


if __name__ == "__main__":
    unittest.main()
