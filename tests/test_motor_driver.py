"""Verifica o driver real com PWM, ADC e rotor simulados."""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADERS = (
    "esp_err.h", "esp_timer.h", "esp_rom_sys.h", "sdkconfig.h",
    "driver/gpio.h", "driver/ledc.h", "esp_adc/adc_cali.h",
    "esp_adc/adc_oneshot.h", "esp_adc/adc_continuous.h", "esp_adc/adc_cali_scheme.h",
    "driver/i2c_master.h",
)


class MotorDriverTests(unittest.TestCase):
    def test_offsets_pole_identification_current_limits_stop_and_faults(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for name in HEADERS:
                header = folder / name
                header.parent.mkdir(parents=True, exist_ok=True)
                header.write_text('#include "motor_hal.h"\n')
            executable = folder / "motor"
            compiled = subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                f"-I{folder}", f"-I{ROOT / 'tests/fakes'}", f"-I{ROOT / 'src'}",
                str(ROOT / "tests/test_motor_driver.cpp"), str(ROOT / "src/motor/MotorDriver.cpp"),
                str(ROOT / "src/encoders/AS5600_driver.cpp"),
                str(ROOT / "src/filters/low_pass_filter.cpp"), "-o", str(executable),
            ], check=False, capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            for mode in ("ANALOG", "I2C"):
                with self.subTest(read_mode=mode):
                    result = subprocess.run([str(executable), mode], capture_output=True, text=True)
                    self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
