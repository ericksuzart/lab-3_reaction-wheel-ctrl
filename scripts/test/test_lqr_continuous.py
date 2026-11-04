"""Operação sem prazo máximo, causa da parada e aviso após confirmação de ENABLE."""

from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest

import dearpygui.dearpygui as dpg

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from pendulum_bench.control import ControlStatus
from pendulum_bench.gui import BenchWindow
from pendulum_bench.settings import BenchSettings, SettingsReply


class ContinuousControllerTests(unittest.TestCase):
    def test_no_duration_limit_and_first_stop_fault_survives_later_sensor_errors(self):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'esp_err.h').write_text('#include "esp_idf.h"\n')
            program = folder / 'continuous'
            subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                f'-I{folder}', f'-I{root / "tests/fakes"}', f'-I{root / "src"}',
                str(root / 'scripts/test/test_lqr_continuous.cpp'),
                str(root / 'src/control/Controller.cpp'), str(root / 'src/filters/low_pass_filter.cpp'),
                '-o', str(program)], check=True, capture_output=True, text=True)
            result = subprocess.run([str(program)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)


class ContinuousGuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        dpg.create_context()
        dpg.configure_app(manual_callback_management=True)
        dpg.create_viewport(width=1180, height=880, vsync=False)
        dpg.setup_dearpygui()
        dpg.show_viewport()

    @classmethod
    def tearDownClass(cls):
        dpg.destroy_context()

    def setUp(self):
        self.bench = BenchWindow(SimpleNamespace(window=10, csv=None))
        self.bench.build()
        dpg.set_primary_window('bench', True)
        self.bench.connected = True
        self.bench.receive_settings(BenchSettings(), True)
        self.state = ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

    def tearDown(self):
        dpg.delete_item('bench')
        dpg.delete_item('bench_handlers')

    def test_fault_replaces_success_banner_even_before_first_enabled_telemetry(self):
        self.bench.request_id, self.bench.request_action = 4, 'ENABLE'
        self.bench.messages.put(('reply', SettingsReply('ENABLE', 4, 'OK', BenchSettings())))
        self.bench.update()
        self.assertIn('LQR habilitado', dpg.get_value('command_status'))
        self.bench.messages.put(('control', replace(self.state, fault=1)))
        self.bench.update()
        self.assertIn('LQR interrompido: amostra inválida', dpg.get_value('command_status'))

    def test_observed_stop_updates_banner_with_actual_fault(self):
        self.bench.messages.put(('control', replace(self.state, enabled=1)))
        self.bench.update()
        self.bench.messages.put(('control', replace(self.state, time_us=20000, fault=6)))
        self.bench.update()
        self.assertIn('LQR interrompido', dpg.get_value('command_status'))
        self.assertNotIn('LQR habilitado', dpg.get_value('command_status'))


if __name__ == '__main__':
    unittest.main()
