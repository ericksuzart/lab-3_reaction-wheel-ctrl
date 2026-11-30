"""Painel do gêmeo: modos, cancelamento, precedência, rejeições e limites."""

import ast
from dataclasses import replace
import math
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest

import dearpygui.dearpygui as dpg

from pendulum_bench import TelemetrySample
from pendulum_bench.control import ControlStatus
from pendulum_bench.model import PlantModel
from pendulum_bench.recording import Recording, RecordingEvent
from pendulum_bench.settings import BenchSettings
from pendulum_bench.twin import (
    FrameBuilder, FrameSources, TrajectoryComparison, TrajectoryError,
    TrajectorySegment, TwinReplay, SOURCE_ESTIMATED, SOURCE_MEASURED,
)
from pendulum_bench.twin_panel import (
    DEFAULT_COMPARISON_HORIZON_S, MODE_LIVE, MODE_REPLAY, MODE_SIMULATION,
    TwinPanel, _curve_source, _error_curve, _join_note,
)


ROOT = Path(__file__).resolve().parents[1]
TWIN_MODULES = (
    ROOT / "pendulum_bench/twin.py",
    ROOT / "pendulum_bench/twin_panel.py",
    ROOT / "pendulum_bench/twin_view.py",
)


def make_plant(**overrides):
    params = dict(pendulum_inertia_kg_m2=.005, wheel_inertia_kg_m2=.001,
                  gravity_torque_nm=.3, wheel_damping_nm_s=.0004, direction=1)
    params.update(overrides)
    return PlantModel.from_measurements(**params)


def make_settings(**overrides):
    params = dict(torque_constant_unm_a=125737, motor_resistance_mohm=11278,
                  motor_voltage_limit_mv=6928, current_limit_ma=2000,
                  torque_limit_unm=75000, control_period_us=5000,
                  pendulum_limit_mdeg=15000, pendulum_zero_mdeg=32321)
    params.update(overrides)
    return replace(BenchSettings(), **params)


def control_event(time_us, torque_unm=1000, target_current_ma=200):
    value = ControlStatus(time_us, 1, 0, 1, 1, 0, 0, 20000, 0, 0,
                          torque_unm, target_current_ma, 0, 0, 0)
    return RecordingEvent(time_us, "control", value)


def make_recording(settings=None, events=(), missing_fields=(), telemetry=(),
                   controls=(), balances=()):
    return Recording(path=Path("trial.json"), format="json", settings=settings,
                     telemetry=tuple(telemetry), controls=tuple(controls),
                     balances=tuple(balances), events=tuple(events),
                     invalid_frames=0, settings_missing_fields=tuple(missing_fields))


def telemetry_sample(time_us, angle_rad=.01):
    return TelemetrySample(
        sequence=1, sample_sequence=1, time_us=time_us, read_mode="ANALOG",
        pendulum_time_us=time_us - 100, pendulum_angle_rad=angle_rad,
        pendulum_valid=True, pendulum_error=0, pendulum_voltage_mv=900,
        motor_time_us=time_us - 200, motor_angle_rad=.02, motor_valid=True,
        motor_error=0, motor_voltage_mv=300, pendulum_missed_periods=0,
        motor_missed_periods=0)


def measured_frames(plant, times=(0, 5000, 10000)):
    builder = FrameBuilder(plant)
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
        panel.plant = None
        panel.model_path = None
        panel.recording = None
        panel.replay = None
        panel.simulation = None
        panel.simulation_replay = None
        panel.settings = None
        panel.mode = MODE_LIVE
        dpg.set_value("twin_use_stops", False)
        dpg.set_value("twin_comparison_horizon", DEFAULT_COMPARISON_HORIZON_S)
        dpg.set_value("twin_mode", MODE_LIVE)
        panel._clear_comparison()
        panel.reset_live()
        dpg.set_value("twin_notice", "")

    def test_modes_show_only_their_controls(self):
        panel = self.panel
        for mode in (MODE_LIVE, MODE_REPLAY, MODE_SIMULATION):
            with self.subTest(mode=mode):
                dpg.set_value("twin_mode", mode)
                panel.change_mode()
                self.assertEqual(panel.mode, mode)
                self.assertEqual(
                    dpg.get_item_configuration("twin_replay_controls")["show"],
                    mode == MODE_REPLAY)
                self.assertEqual(
                    dpg.get_item_configuration("twin_simulation_controls")["show"],
                    mode == MODE_SIMULATION)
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

    def test_simulation_limits_prefer_recording_and_require_fields(self):
        panel = self.panel
        panel.plant = make_plant()
        panel.settings = make_settings(control_period_us=6000)
        panel.recording = None
        settings, actuator, stops = panel._simulation_inputs()
        self.assertEqual(settings.control_period_us, 6000)
        self.assertEqual(actuator.torque_constant_nm_a, .125737)
        self.assertIsNone(stops)

        panel.recording = make_recording(settings=make_settings(control_period_us=7000))
        settings, _, _ = panel._simulation_inputs()
        self.assertEqual(settings.control_period_us, 7000)

        dpg.set_value("twin_use_stops", True)
        _, _, stops = panel._simulation_inputs()
        self.assertAlmostEqual(stops[0], math.radians(-90))
        self.assertAlmostEqual(stops[1], math.radians(90))
        dpg.set_value("twin_use_stops", False)

        panel.recording = make_recording(settings=make_settings(),
                                         missing_fields=("pendulum_limit_mdeg",))
        with self.assertRaisesRegex(ValueError, "parâmetros necessários"):
            panel._simulation_inputs()

        panel.recording = None
        panel.plant = None
        with self.assertRaisesRegex(ValueError, "modelo identificado"):
            panel._simulation_inputs()

    def test_compare_rejects_incompatible_inputs_without_submitting(self):
        panel = self.panel
        compatible = make_settings()
        frames = measured_frames(make_plant())
        replay = TwinReplay.from_frames(frames)
        observations = []

        panel.plant = make_plant(geometric_zero_mdeg=1000)
        panel.settings = compatible
        panel.recording = make_recording(
            settings=replace(compatible, pendulum_zero_mdeg=2000),
            events=(control_event(0),))
        panel.replay = replay
        panel.compare()
        observations.append(("zero", dpg.get_value("twin_notice")))

        panel.plant = make_plant()
        panel.recording = make_recording(settings=compatible,
                                         events=(control_event(0),))
        panel.replay = TwinReplay.from_frames((frames[1], frames[0]))
        panel.compare()
        observations.append(("reinício", dpg.get_value("twin_notice")))

        panel.replay = replay
        panel.recording = make_recording(settings=compatible)
        panel.compare()
        observations.append(("torque", dpg.get_value("twin_notice")))

        panel.recording = make_recording(settings=compatible,
                                         events=(control_event(0),))
        dpg.set_value("twin_comparison_horizon", 0.05)
        panel.compare()
        observations.append(("horizonte", dpg.get_value("twin_notice")))

        panel.replay = None
        dpg.set_value("twin_comparison_horizon", DEFAULT_COMPARISON_HORIZON_S)
        panel.compare()
        observations.append(("registro", dpg.get_value("twin_notice")))

        notices = dict(observations)
        self.assertIn("Zero geométrico", notices["zero"])
        self.assertIn("sem reinícios", notices["reinício"])
        self.assertIn("torque comandado", notices["torque"])
        self.assertIn("entre 0,1 e 10", notices["horizonte"])
        self.assertIn("Abra um registro", notices["registro"])
        self.assertIsNone(panel.future)

    def test_comparison_status_shows_coverage_origin_and_open_loop(self):
        panel = self.panel
        plant = make_plant()
        measured = measured_frames(plant)
        simulated = measured_frames(plant)
        comparison = TrajectoryComparison(
            segments=(TrajectorySegment(0, 5000, 2, .1, .1, .1),
                      TrajectorySegment(10000, 10000, 1, .2, .2, .2)),
            compared_samples=3, invalid_samples=1, stale_samples=2, gaps=1,
            resets=0, out_of_range_samples=4, rmse_rad=.1, max_abs_rad=.2,
            bias_rad=.05,
            errors=(TrajectoryError(0, .1, 0), TrajectoryError(5000, .1, 5000),
                    TrajectoryError(10000, .2, 10000)))
        panel.plant = plant
        panel._adopt_result("comparação",
                            (simulated, comparison, measured, SOURCE_ESTIMATED))
        status = dpg.get_value("twin_comparison_status")
        for token in ("Malha aberta", "limite LQR não aplicado",
                      "3 amostras comparadas", "1 inválidas", "2 antigas",
                      "1 lacunas", "0 reinícios", "4 fora da simulação",
                      "2 segmento(s)", "estimado (quadros de controle)",
                      "RMSE", "erro máximo", "viés"):
            with self.subTest(token=token):
                self.assertIn(token, status)
        label = dpg.get_item_configuration("twin_measured_curve")["label"]
        self.assertEqual(label, "Estimado (quadros de controle)")
        error_times = dpg.get_value("twin_error_curve")[0]
        error_values = dpg.get_value("twin_error_curve")[1]
        self.assertEqual(len(error_times), 4)
        self.assertTrue(math.isnan(error_values[2]))

    def test_error_curve_and_note_join_helpers(self):
        comparison = TrajectoryComparison(
            segments=(TrajectorySegment(0, 1000, 2, 0.0, 0.0, 0.0),
                      TrajectorySegment(5000, 5000, 1, 0.0, 0.0, 0.0)),
            compared_samples=3, invalid_samples=0, stale_samples=0, gaps=1,
            resets=0, out_of_range_samples=0, rmse_rad=0.0, max_abs_rad=0.0,
            bias_rad=0.0,
            errors=(TrajectoryError(0, .1, 0), TrajectoryError(1000, .1, 1000),
                    TrajectoryError(5000, .2, 5000)))
        times, errors = _error_curve(comparison)
        self.assertEqual(times, [0.0, .001, .005, .005])
        self.assertAlmostEqual(errors[0], .1)
        self.assertAlmostEqual(errors[1], .1)
        self.assertTrue(math.isnan(errors[2]))
        self.assertAlmostEqual(errors[3], .2)
        self.assertEqual(_join_note("", "telemetria antiga"), "telemetria antiga")
        self.assertEqual(_join_note("falha", "antiga"), "falha; antiga")
        self.assertEqual(_join_note("", ""), "")

    def test_curve_source_uses_the_dominant_frame_origin(self):
        plant = make_plant()
        measured = measured_frames(plant)
        estimated = tuple(replace(frame, sources=FrameSources(
            angle=SOURCE_ESTIMATED, speed=SOURCE_ESTIMATED)) for frame in measured)
        self.assertEqual(_curve_source(measured), SOURCE_MEASURED)
        self.assertEqual(_curve_source(estimated), SOURCE_ESTIMATED)
        mixed = (measured[0],) + estimated
        self.assertEqual(_curve_source(mixed), SOURCE_ESTIMATED)

    def test_reset_live_clears_drawing_and_status(self):
        panel = self.panel
        panel.plant = make_plant()
        panel.reset_live()
        panel.view.update(measured_frames(panel.plant)[0], direction=1)
        self.assertTrue(dpg.get_value(panel.view.status_tag))
        panel.reset_live()
        self.assertIsNone(panel.live_frame)
        self.assertIsNone(panel.live_received_s)
        self.assertEqual(dpg.get_value(panel.view.status_tag), "")

    def test_live_notice_stays_empty_while_telemetry_is_current(self):
        panel = self.panel
        panel.plant = make_plant()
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

    def test_live_view_draws_wheel_marker_without_model(self):
        panel = self.panel
        panel.plant = None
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
        panel.plant = None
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
