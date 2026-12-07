"""Executa a calibração do encoder real com amostras sintéticas."""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class EncoderCalibrationTests(unittest.TestCase):
    def test_curve_center_offset_coverage_residual_cancel_and_application(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
            executable = folder / "calibration"
            compiled = subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                f"-I{folder}", f"-I{ROOT / 'tests/fakes'}", f"-I{ROOT / 'src'}", f"-I{ROOT / 'include'}",
                str(ROOT / "tests/test_encoder_calibration.cpp"),
                str(ROOT / "src/encoders/encoder_calibration.cpp"),
                str(ROOT / "src/filters/low_pass_filter.cpp"),
                str(ROOT / "src/config/bench_settings.cpp"), "-o", str(executable),
                str(ROOT / "src/config/encoder_settings.cpp"),
            ], check=False, capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
