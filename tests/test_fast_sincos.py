"""Valida a tabela de seno/cosseno do laço do FOC."""

from pathlib import Path
import subprocess
import tempfile
import unittest


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class FastSinCosTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.directory.cleanup)
        cls.executable = Path(cls.directory.name) / "fast_sincos"
        subprocess.run([
            "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{PROJECT_ROOT / 'src'}", f"-I{PROJECT_ROOT / 'include'}",
            str(PROJECT_ROOT / "tests/test_fast_sincos.cpp"),
            "-o", str(cls.executable),
        ], check=True, capture_output=True, text=True)

    def test_precision_exact_quadrants_and_nan(self):
        result = subprocess.run([str(self.executable)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
