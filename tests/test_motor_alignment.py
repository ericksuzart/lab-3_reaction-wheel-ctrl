"""Persistência do alinhamento e estado da ponte depois de uma falha."""

from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from dataclasses import replace

from pendulum_bench.gui import BenchWindow
from pendulum_bench.control import ControlStatus, MotorDriveDiagnostic
from pendulum_bench.settings import BenchSettings


class MotorAlignmentTests(unittest.TestCase):
    def run_cpp_test(self, source_name):
        root = Path(__file__).resolve().parents[1]
        headers = ("esp_err.h", "esp_timer.h", "esp_rom_sys.h", "sdkconfig.h",
                   "driver/gpio.h", "driver/ledc.h", "esp_adc/adc_cali.h",
                   "esp_adc/adc_oneshot.h", "esp_adc/adc_continuous.h",
                   "esp_adc/adc_cali_scheme.h", "driver/i2c_master.h")
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for name in headers:
                header = folder / name
                header.parent.mkdir(parents=True, exist_ok=True)
                header.write_text('#include "motor_hal.h"\n')
            executable = folder / "alignment"
            compiled = subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                f"-I{folder}", f"-I{root / 'tests/fakes'}", f"-I{root / 'src'}", f"-I{root / 'include'}",
                str(root / "tests" / source_name),
                str(root / "src/control/MotorController.cpp"), str(root / "src/motor/MotorDriver.cpp"),
                str(root / "src/motor/MotorCalibration.cpp"),
                str(root / "src/encoders/AS5600_driver.cpp"),
                str(root / "src/filters/low_pass_filter.cpp"),
                str(root / "src/config/bench_settings.cpp"),
                str(root / "src/config/encoder_settings.cpp"), "-o", str(executable),
            ], capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_restore_offsets_settings_changes_corrupt_records_and_fault_recovery(self):
        self.run_cpp_test("test_motor_alignment.cpp")

    def test_continuous_sensor_mode_without_watchdog_in_both_acquisition_modes(self):
        self.run_cpp_test("test_sensor_continuous_mode.cpp")

    def test_adc_spike_retries_require_fresh_valid_conversions_and_remain_bounded(self):
        self.run_cpp_test("test_sensor_adc_retry.cpp")

    def test_fault_snapshot_does_not_show_motor_as_still_armed(self):
        window = BenchWindow(SimpleNamespace())
        window.motor_drive_diagnostic = MotorDriveDiagnostic(
            10000, 1, 1, 1462, 804, 804, 3000, 0, 9000, 0, 0, 0, 1)
        window.control_status = ControlStatus(20000, 0, 0, 0, 1, 7, 264,
                                               0, 0, 0, 0, 0, 0, 0, 0)
        self.assertFalse(window.motor_powered)
        self.assertFalse(window.motor_armed)
        self.assertEqual(window.motor_state_text(), "motor desabilitado")
        self.assertIn("limpar a falha", window.arm_block_reason())

    def test_lqr_explains_the_angle_limit_without_blocking_motor_arming(self):
        window = BenchWindow(SimpleNamespace())
        window.active_settings = BenchSettings()
        window.control_status = ControlStatus(20000, 0, 0, 1, 1, 0, 0,
                                               -1480000, 0, 0, 0, 0, 0, 0, 0)
        self.assertIsNone(window.arm_block_reason())
        self.assertIn("Leve a haste perto da vertical", window.lqr_block_reason())
        window.control_status = replace(window.control_status, pendulum_angle_urad=50000)
        self.assertIsNone(window.lqr_block_reason())


if __name__ == "__main__":
    unittest.main()
