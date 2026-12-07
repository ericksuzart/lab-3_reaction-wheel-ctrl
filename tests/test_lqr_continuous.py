"""Operação sem prazo máximo, causa da parada e aviso após confirmação de ENABLE."""

from dataclasses import replace
from pathlib import Path
import subprocess
import tempfile
import time
from types import SimpleNamespace
import unittest

import dearpygui.dearpygui as dpg

from pendulum_bench.control import ControlStatus
from pendulum_bench.gui import BenchWindow
from pendulum_bench.settings import BenchSettings, SettingsReply
from pendulum_bench.session import BenchSession, CONNECTION_CONNECTED


class ContinuousLqrControllerTests(unittest.TestCase):
    def test_no_duration_limit_and_first_stop_fault_survives_later_sensor_errors(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'esp_err.h').write_text('#include "esp_idf.h"\n')
            program = folder / 'continuous'
            subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror',
                f'-I{folder}', f'-I{root / "tests/fakes"}', f'-I{root / "src"}', f'-I{root / "include"}',
                str(root / 'tests/test_lqr_continuous.cpp'),
                str(root / 'src/control/LqrController.cpp'), str(root / 'src/filters/low_pass_filter.cpp'),
                str(root / 'src/config/bench_settings.cpp'),
                str(root / 'src/config/encoder_settings.cpp'),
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
        self.session = BenchSession()
        self.bench = BenchWindow(SimpleNamespace(window=10, csv=None), session=self.session)
        self.bench.build()
        dpg.set_primary_window('bench', True)
        self.session._state = replace(self.session.state, connection=CONNECTION_CONNECTED,
                                      active_settings=BenchSettings(), settings_generation=1)
        self.bench.update()
        self.state = ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)

    def tearDown(self):
        self.bench.twin_panel.close()
        dpg.delete_item('bench')
        dpg.delete_item('bench_handlers')

    def test_fault_replaces_success_banner_even_before_first_enabled_telemetry(self):
        request_id = self.session.send_request('ENABLE')
        self.session._publish('reply', SettingsReply('ENABLE', request_id, 'OK', BenchSettings()), time.monotonic())
        self.bench.update()
        self.assertIn('Controle ativado', dpg.get_value('command_status'))
        self.session._publish('control', replace(self.state, fault=1), time.monotonic())
        self.bench.update()
        self.assertIn('Controle interrompido: amostra inválida', dpg.get_value('command_status'))

    def test_observed_stop_updates_banner_with_actual_fault(self):
        self.session._publish('control', replace(self.state, enabled=1), time.monotonic())
        self.bench.update()
        self.session._publish('control', replace(self.state, time_us=20000, fault=6), time.monotonic())
        self.bench.update()
        self.assertIn('Controle interrompido', dpg.get_value('command_status'))
        self.assertNotIn('Controle ativado', dpg.get_value('command_status'))


if __name__ == '__main__':
    unittest.main()
