"""Executa NVSManager e AS5600_driver com respostas simuladas do ESP-IDF."""

from pathlib import Path
import subprocess
import tempfile
import unittest


PROJECT_ROOT = Path(__file__).resolve().parents[1]
SDK_HEADERS = (
    "esp_err.h", "driver/uart.h", "freertos/task.h", "nvs.h", "nvs_flash.h", "esp_timer.h",
    "driver/i2c_master.h", "esp_adc/adc_cali.h", "esp_adc/adc_oneshot.h",
    "esp_adc/adc_cali_scheme.h", "freertos/FreeRTOS.h", "freertos/queue.h",
)


class FirmwareServicesTests(unittest.TestCase):
    def test_persistence_errors_output_modes_and_calibrated_readings(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            # Os nomes de include do SDK apontam para a única interface simulada.
            for name in SDK_HEADERS:
                header = root / name
                header.parent.mkdir(parents=True, exist_ok=True)
                header.write_text('#include "esp_idf.h"\n', encoding="utf-8")
            (root / "esp_log.h").write_text("#define ESP_LOGW(...) ((void)0)\n")
            (root / "driver/uart.h").write_text('using uart_port_t = int;\n')
            (root / "freertos/task.h").write_text('using TaskHandle_t = void *;\n')
            executable = root / "firmware_services"
            compiled = subprocess.run([
                "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                f"-I{root}", f"-I{PROJECT_ROOT / 'tests/fakes'}",
                f"-I{PROJECT_ROOT / 'src'}", f"-I{PROJECT_ROOT / 'include'}",
                str(PROJECT_ROOT / "tests/test_firmware_services.cpp"),
                str(PROJECT_ROOT / "src/storage/NVSManager.cpp"),
                str(PROJECT_ROOT / "src/storage/firmware_storage.cpp"),
                str(PROJECT_ROOT / "src/encoders/AS5600_driver.cpp"),
                str(PROJECT_ROOT / "src/filters/low_pass_filter.cpp"),
                str(PROJECT_ROOT / "src/config/bench_settings.cpp"),
                str(PROJECT_ROOT / "src/config/encoder_settings.cpp"),
                "-o", str(executable),
            ], check=False, capture_output=True, text=True)
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            result = subprocess.run([str(executable)], capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
