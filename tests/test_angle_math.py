"""Executa os testes de wrap de ângulo e diferença circular do firmware."""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class AngleMathTests(unittest.TestCase):
    def test_wrap_angle_and_angle_difference_edge_cases(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
            executable = folder / "angle_math"
            subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                f"-I{folder}", f"-I{ROOT / 'tests/fakes'}", f"-I{ROOT / 'src'}", f"-I{ROOT / 'include'}",
                str(ROOT / "tests/test_angle_math.cpp"), "-o", str(executable),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
