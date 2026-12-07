"""Painel do gêmeo: modos, direção, cancelamento e limites."""

import ast
from dataclasses import replace
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest

import dearpygui.dearpygui as dpg

from pendulum_bench import TelemetrySample
from pendulum_bench.settings import BenchSettings
from pendulum_bench.twin import FrameBuilder, TwinReplay
from pendulum_bench.twin_panel import MODE_LIVE, MODE_REPLAY, TwinPanel, _join_note


ROOT = Path(__file__).resolve().parents[1]
TWIN_MODULES = (
    ROOT / "pendulum_bench/twin.py",
    ROOT / "pendulum_bench/twin_panel.py",
    ROOT / "pendulum_bench/twin_view.py",
)


def make_settings(**overrides):
    params = dict(torque_constant_unm_a=125737, motor_resistance_mohm=11278,
                  motor_voltage_limit_mv=6928, current_limit_ma=2000,
                  torque_limit_unm=75000, control_period_us=5000,
                  pendulum_limit_mdeg=15000, pendulum_zero_mdeg=32321)
    params.update(overrides)
    return replace(BenchSettings(), **params)


def telemetry_sample(time_us, angle_rad=.01):
    return TelemetrySample(
        sequence=1, sample_sequence=1, time_us=time_us, read_mode="ANALOG",
        pendulum_time_us=time_us - 100, pendulum_angle_rad=angle_rad,
        pendulum_valid=True, pendulum_error=0, pendulum_voltage_mv=900,
        motor_time_us=time_us - 200, motor_angle_rad=.02, motor_valid=True,
        motor_error=0, motor_voltage_mv=300, pendulum_missed_periods=0,
        motor_missed_periods=0)


def measured_frames(times=(0, 5000, 10000)):
    builder = FrameBuilder(direction=1)
    return tuple(builder.build(time_us=time, pendulum_angle_rad=.01,
                               wheel_angle_rad=0.0, pendulum_speed_rad_s=0.0,
                               wheel_speed_relative_rad_s=0.0)
                 for time in times)


class TwinPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        dpg.create_context()
        dpg.create_viewport(width=1280, height=800, vsync=False)
        dpg.setup_dearpygui()
        dpg.show_viewport()
        root = dpg.add_window(label="test-root")
        dpg.push_container_stack(root)
        cls.panel = TwinPanel()
        cls.panel.build()
        dpg.pop_container_stack()

    @classmethod
    def tearDownClass(cls):
        cls.panel.close()
        dpg.destroy_context()

    def setUp(self):
        panel = self.panel
        panel.cancel()
        panel.recording = None
        panel.replay = None
        panel.settings = None
        panel.mode = MODE_LIVE
        dpg.set_value("twin_mode", MODE_LIVE)
        panel.reset_live()
        dpg.set_value("twin_notice", "")

    def test_modes_show_only_their_controls(self):
        panel = self.panel
        for mode in (MODE_LIVE, MODE_REPLAY):
            with self.subTest(mode=mode):
                dpg.set_value("twin_mode", mode)
                panel.change_mode()
                self.assertEqual(panel.mode, mode)
                self.assertEqual(
                    dpg.get_item_configuration("twin_replay_controls")["show"],
                    mode == MODE_REPLAY)
                notice = dpg.get_value("twin_notice")
                if mode == MODE_LIVE:
                    # Ao vivo não há aviso fixo: a linha só aparece com problema.
                    self.assertEqual(notice.strip(), "")
                else:
                    self.assertIn("nenhum comando é enviado à placa", notice)

    def test_cancel_discards_pending_result(self):
        panel = self.panel
        gate = threading.Event()
        panel._submit("teste", gate.wait, 2)
        self.assertIsNotNone(panel.future)
        self.assertTrue(dpg.get_item_configuration("twin_cancel")["enabled"])
        panel.cancel()
        self.assertIsNone(panel.future)
        self.assertIsNone(panel.job)
        self.assertIn("descartado", dpg.get_value("twin_notice"))
        self.assertFalse(dpg.get_item_configuration("twin_cancel")["enabled"])
        gate.set()
        panel.update(0.0, SimpleNamespace(active_settings=None, connected=False))
        self.assertIn("descartado", dpg.get_value("twin_notice"))

    def test_view_direction_follows_the_active_lqr_angle_gain(self):
        panel = self.panel
        panel.reset_live()
        frame = FrameBuilder(direction=1).build(
            time_us=1000, pendulum_angle_rad=.2, wheel_angle_rad=.3,
            pendulum_speed_rad_s=.1, wheel_speed_relative_rad_s=2)
        panel.live_frame = frame
        panel.live_received_s = .04
        panel.last_update_s = None
        panel.last_draw_s = 0.0
        panel.update(.05, SimpleNamespace(
            active_settings=make_settings(lqr_angle_gain_micro=-1), connected=True))
        self.assertAlmostEqual(panel.view.marker_model_angle_rad, .5)
        # Ganho zero equivale ao sentido −1 em LqrController::absolute_wheel_speed.
        panel.last_draw_s = 0.0
        panel.update(.10, SimpleNamespace(
            active_settings=make_settings(lqr_angle_gain_micro=0), connected=True))
        self.assertAlmostEqual(panel.view.marker_model_angle_rad, -.1)

    def test_reset_live_clears_drawing_and_status(self):
        panel = self.panel
        panel.reset_live()
        panel.view.update(measured_frames()[0], direction=1)
        self.assertTrue(dpg.get_value(panel.view.status_tag))
        panel.reset_live()
        self.assertIsNone(panel.live_frame)
        self.assertIsNone(panel.live_received_s)
        self.assertEqual(dpg.get_value(panel.view.status_tag), "")

    def test_live_notice_stays_empty_while_telemetry_is_current(self):
        panel = self.panel
        panel.reset_live()
        record = SimpleNamespace(active_settings=None, control_status=None,
                                 balance_status=None,
                                 sample=telemetry_sample(1000))
        panel.feed(record, 10.0)
        panel.update(10.02, SimpleNamespace(active_settings=None, connected=True))
        # Sem problema a relatar, a linha do aviso fica vazia (só o espaço que
        # reserva a altura) e o status mostra só as grandezas do ensaio.
        self.assertEqual(dpg.get_value("twin_notice").strip(), "")
        self.assertIn("θ:", panel.view.status_text)
        self.assertNotIn("qualidade", panel.view.status_text)
        panel.update(30.0, SimpleNamespace(active_settings=None, connected=True))
        self.assertIn("Telemetria antiga", dpg.get_value("twin_notice"))

    def test_live_view_draws_wheel_marker_without_known_direction(self):
        panel = self.panel
        panel.reset_live()
        frame = FrameBuilder().build(
            time_us=1000, pendulum_angle_rad=.2, wheel_angle_rad=.3,
            pendulum_speed_rad_s=.1, wheel_speed_relative_rad_s=2)
        panel.live_frame = frame
        panel.live_received_s = 0.04
        panel.last_update_s = None
        panel.last_draw_s = 0.0
        panel.update(0.05, SimpleNamespace(active_settings=None, connected=True))
        view = panel.view
        self.assertIsNotNone(view.marker_angle_rad)
        self.assertAlmostEqual(view.marker_model_angle_rad, .5)
        self.assertAlmostEqual(view.marker_angle_rad, -.5)
        self.assertEqual(view.rotation_screen_sign, -1)
        self.assertNotIn("sentido", view.status_text)
        self.assertNotIn("marcador", view.status_text)

    def test_live_status_text_is_throttled_while_drawing_continues(self):
        panel = self.panel
        panel.reset_live()
        panel.mode = MODE_LIVE
        frame_a = FrameBuilder().build(
            time_us=1000, pendulum_angle_rad=.1, wheel_angle_rad=.2,
            wheel_speed_relative_rad_s=1)
        frame_b = replace(frame_a, pendulum_angle_rad=.3)
        panel.last_update_s = None
        panel.last_draw_s = 0.0
        panel.live_frame = frame_a
        panel.live_received_s = 9.99
        panel.update(10.0, SimpleNamespace(active_settings=None, connected=True))
        view = panel.view
        self.assertEqual(view.status_updates, 1)
        marker_a = view.marker_endpoint
        panel.live_frame = frame_b
        panel.live_received_s = 10.04
        panel.update(10.05, SimpleNamespace(active_settings=None, connected=True))
        self.assertNotEqual(view.marker_endpoint, marker_a)  # desenho continua
        self.assertEqual(view.status_updates, 1)             # texto limitado a 4 Hz
        panel.live_received_s = 10.29
        panel.update(10.30, SimpleNamespace(active_settings=None, connected=True))
        self.assertEqual(view.status_updates, 2)

    def test_replay_from_frames_uses_the_same_clock(self):
        replay = TwinReplay.from_frames(measured_frames())
        self.assertIsNone(replay.direction)
        self.assertEqual(replay.step().time_us, 0)
        replay.play()
        self.assertEqual(replay.advance(.011).time_us, 10000)

    def test_error_note_join_helper(self):
        self.assertEqual(_join_note("", "telemetria antiga"), "telemetria antiga")
        self.assertEqual(_join_note("falha", "antiga"), "falha; antiga")
        self.assertEqual(_join_note("", ""), "")

    def test_offline_modules_have_no_command_path(self):
        forbidden = ("serial", "session", "stream", "queue")
        for path in TWIN_MODULES:
            tree = ast.parse(path.read_text(encoding="utf-8"))
            imported = []
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    imported.extend(alias.name for alias in node.names)
                elif isinstance(node, ast.ImportFrom):
                    imported.append(node.module or "")
            offenders = [name for name in imported
                         if any(part in name for part in forbidden)]
            self.assertFalse(offenders, f"{path.name}: {offenders}")
            source = path.read_text(encoding="utf-8")
            self.assertNotIn("send_request", source)
            self.assertNotIn("BenchSession", source)
        self.assertFalse(hasattr(self.panel, "session"))
        self.assertFalse(hasattr(self.panel, "send_request"))


if __name__ == "__main__":
    unittest.main()
