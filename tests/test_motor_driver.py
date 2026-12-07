"""Verifica FOC e captura autônoma com PWM, ADC e encoders simulados."""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
HEADERS = (
    "esp_err.h", "esp_rom_sys.h", "sdkconfig.h",
    "driver/gpio.h", "driver/ledc.h", "esp_adc/adc_cali.h",
    "esp_adc/adc_oneshot.h", "esp_adc/adc_continuous.h", "esp_adc/adc_cali_scheme.h",
    "driver/i2c_master.h",
)
CONTROL_HEADERS = ("driver/uart.h", "freertos/FreeRTOS.h", "freertos/queue.h", "freertos/task.h")


class MotorDriverTests(unittest.TestCase):
    def test_offsets_pole_identification_current_limits_stop_and_faults(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for name in HEADERS:
                header = folder / name
                header.parent.mkdir(parents=True, exist_ok=True)
                header.write_text('#include "motor_hal.h"\n')
            for name in CONTROL_HEADERS:
                header = folder / name
                header.parent.mkdir(parents=True, exist_ok=True)
                header.write_text('#include "bench_link_hal.h"\n')
            for name in ("esp_timer.h", "esp_task_wdt.h"):
                (folder / name).write_text('#include "control_task_hal.h"\n')
            executable = folder / "motor"
            compiled = subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                "-DTEST_AUTONOMOUS_LQR",
                f"-I{folder}", f"-I{ROOT / 'tests/fakes'}", f"-I{ROOT / 'src'}", f"-I{ROOT / 'include'}",
                str(ROOT / "tests/test_motor_driver.cpp"),
                str(ROOT / "src/control/MotorController.cpp"), str(ROOT / "src/motor/MotorDriver.cpp"),
                str(ROOT / "src/control/LqrController.cpp"),
                str(ROOT / "src/control/control_loop.cpp"),
                str(ROOT / "src/telemetry/burst_capture.cpp"),
                str(ROOT / "src/motor/MotorCalibration.cpp"),
                str(ROOT / "src/encoders/AS5600_driver.cpp"),
                str(ROOT / "src/filters/low_pass_filter.cpp"),
                str(ROOT / "src/config/bench_settings.cpp"),
                str(ROOT / "src/config/encoder_settings.cpp"), "-o", str(executable),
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
