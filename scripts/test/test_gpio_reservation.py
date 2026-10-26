"""Verifica que as configurações do projeto não permitem usar GPIO0."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import kconfiglib


PROJECT_ROOT = Path(__file__).resolve().parents[2]


class GpioReservationTests(unittest.TestCase):
    def setUp(self):
        self.workspace = tempfile.TemporaryDirectory()
        self.addCleanup(self.workspace.cleanup)
        temporary_root = Path(self.workspace.name)
        kconfig_path = temporary_root / "Kconfig"
        kconfig_path.write_text(
            'config IDF_TARGET_ESP32\n    bool\n    default y\n'
            'config IDF_TARGET_ESP32S3\n    bool\n    default n\n'
            f'source "{PROJECT_ROOT / "components/mks_dual_foc_v32/Kconfig.projbuild"}"\n'
            f'source "{PROJECT_ROOT / "src/Kconfig.projbuild"}"\n',
            encoding="utf-8",
        )
        self.configuration = kconfiglib.Kconfig(str(kconfig_path), warn=False)
        # O PlatformIO instala seu CMake fora do PATH padrão do devcontainer.
        self.cmake_executable = shutil.which("cmake") or str(
            Path.home() / ".platformio/packages/tool-cmake/bin/cmake"
        )
        self.gpio_symbols = [
            symbol
            for symbol in self.configuration.unique_defined_syms
            if symbol.name.endswith("_GPIO")
        ]
        self.cmake_path = temporary_root / "test_build.cmake"
        self.cmake_path.write_text(
            'cmake_minimum_required(VERSION 3.16)\n'
            'function(idf_component_register)\nendfunction()\n'
            f'include("{PROJECT_ROOT / "src/CMakeLists.txt"}")\n',
            encoding="utf-8",
        )

    def test_kconfig_rejects_gpio_zero_for_every_assignment(self):
        self.assertTrue(self.gpio_symbols)
        for symbol in self.gpio_symbols:
            with self.subTest(symbol=symbol.name):
                self.assertNotEqual(symbol.str_value, "0")
                symbol.set_value("0")
                # Kconfig ignora valores fora da faixa e mantém o default permitido.
                self.assertNotEqual(symbol.str_value, "0")
                symbol.unset_value()

    def test_project_kconfig_contains_only_hardware_assignments(self):
        names = {symbol.name for symbol in self.configuration.unique_defined_syms
                 if any(Path(node.filename).resolve() == PROJECT_ROOT / "src/Kconfig.projbuild"
                        for node in symbol.nodes)}
        self.assertEqual(names, {"BLINK_GPIO", "ENCODER1_ADC_GPIO", "ENCODER2_ADC_GPIO"})
        board_kconfig = PROJECT_ROOT / "components/mks_dual_foc_v32/Kconfig.projbuild"
        board_names = {symbol.name for symbol in self.configuration.unique_defined_syms
                       if any(Path(node.filename).resolve() == board_kconfig
                              for node in symbol.nodes)}
        self.assertTrue(board_names)
        current_polarities = {"M0_CURRENT_A_INVERTED", "M0_CURRENT_B_INVERTED"}
        self.assertEqual({name for name in board_names
                          if not name.endswith("_GPIO") and name != "GPIO_RANGE_MAX"},
                         current_polarities)
        self.assertEqual(self.configuration.syms["M0_CURRENT_A_INVERTED"].str_value, "n")
        self.assertEqual(self.configuration.syms["M0_CURRENT_B_INVERTED"].str_value, "n")

    def test_build_accepts_defaults_and_rejects_each_gpio_zero(self):
        gpio_values = {symbol.name: symbol.str_value for symbol in self.gpio_symbols}
        # O console é definido pelo ESP-IDF e também pode remapear a UART para GPIO0.
        gpio_values.update(ESP_CONSOLE_UART_TX_GPIO="1", ESP_CONSOLE_UART_RX_GPIO="3")
        definitions = [f"-DCONFIG_{name}={value}" for name, value in gpio_values.items()]
        command = [self.cmake_executable, *definitions, "-P", str(self.cmake_path)]
        default_build = subprocess.run(command, capture_output=True, text=True, check=False)
        self.assertEqual(default_build.returncode, 0, default_build.stderr)
        for index, name in enumerate(gpio_values):
            with self.subTest(symbol=name):
                invalid_definitions = definitions.copy()
                invalid_definitions[index] = f"-DCONFIG_{name}=0"
                rejected_build = subprocess.run(
                    [self.cmake_executable, *invalid_definitions, "-P", str(self.cmake_path)],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertNotEqual(rejected_build.returncode, 0)
                self.assertIn(f"CONFIG_{name}", rejected_build.stderr)
                self.assertIn("GPIO0 reservado", rejected_build.stderr)


if __name__ == "__main__":
    unittest.main()
