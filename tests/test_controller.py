"""Executa o estimador e LQR reais com amostras sintéticas."""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class LqrControllerTests(unittest.TestCase):
    def test_state_torque_limits_and_latched_faults(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
            executable = folder / "controller"
            subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                f"-I{folder}", f"-I{ROOT / 'tests/fakes'}", f"-I{ROOT / 'src'}", f"-I{ROOT / 'include'}",
                str(ROOT / "tests/test_controller.cpp"), str(ROOT / "src/control/LqrController.cpp"),
                str(ROOT / "src/filters/low_pass_filter.cpp"),
                str(ROOT / "src/config/bench_settings.cpp"), "-o", str(executable),
                str(ROOT / "src/config/encoder_settings.cpp"),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
