"""Valida controles Dear PyGui, confirmação serial e registro CSV."""

import csv
from dataclasses import replace
import io
import math
from queue import Queue
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import dearpygui.dearpygui as dpg
import serial

from pendulum_bench import StreamStats, bench_theme
from pendulum_bench.control import (CalibrationStatus, ControlStatus, MotorResult,
                                   MotorDiagnostic, MotorDriveDiagnostic)
from pendulum_bench.control import CurrentSenseDiagnostic, InductanceDiagnostic
from pendulum_bench.settings import (
    BenchSettings,
    SETTING_LIMITS,
    SettingsReply,
    calibration_command,
    minimum_fir_order,
    settings_command,
    validate_settings,
)
from pendulum_bench.discovery import PortResult
from pendulum_bench.diagnostics import SystemDiagnostic
from pendulum_bench.gui import (APP_TITLE, DRIVER_SETTINGS, LQR_SETTINGS, BenchWindow,
                                link_error_text)
from pendulum_bench.agent_bridge import DEFAULT_AGENT_HOST, AgentError, call as bridge_call
from pendulum_bench.lqr_calibration import CANCEL_LQR_CALIBRATION, START_LQR_CALIBRATION
from pendulum_bench.session import BenchSession, LqrCalibrationUpdate, StreamStatsSnapshot
from serial_fixtures import read_serial
from pendulum_bench.protocol import COMMAND, SET_COMMAND, MSG_COMMAND, FrameDecoder
from pendulum_bench.twin_panel import MODE_LIVE, MODE_REPLAY
from pendulum_bench.motion import (MotorCommand, MotionStatus, motor_command, dial_point,
                                   dial_angle, dial_target_position)
from serial_fixtures import (
    parse_line,
    parse_diagnostic,
    parse_settings_reply,
    settings_values,
    binary_sample,
    telemetry_frame,
    settings_frame,
)


LINE = "T,1,1,1,11000,ANALOG,10500,1.000000,1,0,525,10000,2.000000,1,0,1050,0,0"


class CommandProtocolTests(unittest.TestCase):
    def test_command_and_reply_are_versioned_and_identified(self):
        defaults = BenchSettings()
        values = settings_values(defaults)
        self.assertTrue(values.startswith("ANALOG,5000,10000,400000,20,8,20,1100,330,2970,0,0,330,2970,0,0,1,5,0,1,12000,10,"))
        self.assertEqual(len(values.split(",")), 111)
        self.assertEqual(FrameDecoder().feed(settings_command(42, "GET"))[0][0], MSG_COMMAND)
        self.assertEqual(COMMAND.unpack(FrameDecoder().feed(settings_command(43, "SAVE"))[0][1])[:2], (43, 2))
        self.assertEqual(
            SET_COMMAND.unpack(FrameDecoder().feed(settings_command(44, "SET", defaults))[0][1])[:3], (44, 1, 0)
        )
        self.assertEqual(parse_settings_reply(f"A,6,GET,42,OK,{values}\r\n"), SettingsReply("GET", 42, "OK", defaults))
        self.assertEqual(parse_settings_reply("A,6,SET,43,BUSY"), SettingsReply("SET", 43, "BUSY"))
        self.assertEqual(parse_settings_reply(f"S,6,CONFIG,{values}"), SettingsReply("STATUS", None, "OK", defaults))
        for line in (
            "A,1,GET,42,OK," + values,
            "A,2,GET,42,OK," + values,
            "A,3,GET,42,OK," + values,
            "A,4,GET,42,OK," + values,
            "A,6,GET,-1,OK," + values,
            "A,6,GET,4294967296,ERROR",
            "A,6,SET,1,OK,PWM",
            "A,6,SET,1,no",
            "A,6,SAVE,1,ERROR,extra",
            "A,6,GET," + "1" * 5000 + ",ERROR",
        ):
            self.assertIsNone(parse_settings_reply(line))
        for action, settings in (("MODE", None), ("SET", None), ("GET", defaults)):
            with self.assertRaises(ValueError):
                settings_command(1, action, settings)

    def test_all_numeric_ranges_and_cross_field_calibration_are_validated(self):
        defaults = BenchSettings()
        for name, (lower, upper) in SETTING_LIMITS.items():
            for value in (lower - 1, upper + 1):
                with self.subTest(name=name, value=value), self.assertRaises(ValueError):
                    validate_settings(replace(defaults, **{name: value}))
        for name in ("motor", "pendulum"):
            with self.assertRaises(ValueError):
                validate_settings(replace(defaults, **{f"{name}_min_mv": 1000, f"{name}_max_mv": 1000}))
        with self.assertRaises(ValueError):
            validate_settings(replace(defaults, read_mode="PWM"))

    def test_filter_order_cutoff_and_both_sample_rates_are_validated(self):
        # O IIR vai da 1ª à 3ª ordem; o FIR vai de 2 a 64.
        for order in range(1, 4):
            validate_settings(replace(BenchSettings(), filter_order=order))
        validate_settings(replace(BenchSettings(), filter_type=1, filter_order=16))
        with self.assertRaisesRegex(ValueError, "IIR: escolha uma ordem entre 1 e 3"):
            validate_settings(replace(BenchSettings(), filter_order=4))
        for changed in (
            {"filter_type": 1, "filter_order": 1},
            {"filter_type": 1, "filter_order": 4},
            {"motor_filter_cutoff_hz": 100},
            {"pendulum_filter_cutoff_hz": 50},
            {"motor_period_us": 25000},
        ):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                validate_settings(replace(BenchSettings(), **changed))
        # I2C no firmware permanece direto; o filtro só é validado para ANALOG.
        validate_settings(replace(BenchSettings(), read_mode="I2C", motor_period_us=1000000))

    def test_cutoffs_use_only_their_own_encoder_sample_rates(self):
        # Motor acima do Nyquist da haste é válido quando a haste usa outro corte.
        validate_settings(replace(BenchSettings(), motor_filter_cutoff_hz=80, pendulum_filter_cutoff_hz=10))
        validate_settings(replace(BenchSettings(), motor_period_us=1000, motor_filter_cutoff_hz=140))
        with self.assertRaisesRegex(ValueError, "motor"):
            validate_settings(replace(BenchSettings(), motor_filter_cutoff_hz=140))
        with self.assertRaisesRegex(ValueError, "haste"):
            validate_settings(replace(BenchSettings(), motor_filter_cutoff_hz=80, pendulum_filter_cutoff_hz=50))
        # FIR realizável no motor não basta para aceitar um corte insuficiente na haste.
        with self.assertRaisesRegex(ValueError, "na haste"):
            validate_settings(replace(BenchSettings(), filter_type=1, filter_order=16, pendulum_filter_cutoff_hz=1))

    def test_reader_sends_commands_without_incoming_frames_and_separates_replies_from_csv(self):
        connection = serial.serial_for_url("loop://", timeout=0.02)
        pending, commands, messages = Queue(), Queue(), Queue()
        stop = threading.Event()
        output = io.StringIO()
        worker = threading.Thread(
            target=read_serial, args=(connection, pending, stop, csv.writer(output), commands, messages)
        )
        worker.start()
        try:
            # O loop ecoa comandos; só respostas e medições chegam aos consumidores.
            commands.put(settings_command(42, "GET"))
            deadline = time.monotonic() + 2
            while not commands.empty() and time.monotonic() < deadline:
                stop.wait(0.01)
            self.assertTrue(commands.empty())
            reply = settings_frame(f"A,6,GET,42,OK,{settings_values(BenchSettings())}")
            connection.write(reply[:25])
            connection.write(reply[25:] + telemetry_frame(LINE))
            self.assertEqual(messages.get(timeout=2), ("reply", SettingsReply("GET", 42, "OK", BenchSettings())))
            sample, stats = pending.get(timeout=2)
            self.assertEqual(sample, binary_sample(parse_line(LINE)))
            self.assertEqual(stats.received_frames, 1)
            self.assertEqual(len(list(csv.reader(io.StringIO(output.getvalue())))), 1)
        finally:
            stop.set()
            worker.join(timeout=2)
            connection.close()
        self.assertFalse(worker.is_alive())


class GuiTests(unittest.TestCase):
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
        dpg.set_primary_window("bench", True)
        self.draw()
        self.first = parse_line(LINE)
        self.inject(("connected", "COM3"))
        self.receive(self.first)
        self.assertEqual(self.next_command(), settings_command(1, "GET"))
        self.inject(("reply", SettingsReply("GET", 1, "OK", BenchSettings())))
        self.draw()

    def tearDown(self):
        self.bench.twin_panel.close()
        dpg.delete_item("bench")
        dpg.delete_item("bench_handlers")

    def test_theme_switches_between_light_and_dark_and_updates_items(self):
        self.assertEqual(dpg.get_item_configuration("bench")["label"], "bench")
        self.assertIn("bench", APP_TITLE)
        self.bench.apply_theme("light")
        self.assertEqual(bench_theme.current_name(), "light")
        light = list(bench_theme.PALETTES["light"]["SECONDARY"])
        configuration = dpg.get_item_configuration("save_hint")
        self.assertEqual(list(self.bench._rgb(configuration["color"])), light)
        self.assertEqual(configuration["color"][3], 1.0)
        self.bench.apply_theme("dark")
        self.assertEqual(bench_theme.current_name(), "dark")
        dark = list(bench_theme.PALETTES["dark"]["SECONDARY"])
        color = self.bench._rgb(dpg.get_item_configuration("save_hint")["color"])
        self.assertEqual(list(color), dark)
        self.bench.apply_theme(bench_theme.detect_system_theme())
        self.assertIn("bench", dpg.get_item_configuration("bench")["label"])

    def test_poll_system_theme_switches_automatically(self):
        with patch.object(bench_theme, "detect_system_theme", return_value="dark"):
            self.bench.last_theme_check_s = 0.0
            self.bench.poll_system_theme(10.0)
        self.assertEqual(bench_theme.current_name(), "dark")
        with patch.object(bench_theme, "detect_system_theme", return_value="light"):
            self.bench.poll_system_theme(20.0)
        self.assertEqual(bench_theme.current_name(), "light")
        self.bench.apply_theme(bench_theme.detect_system_theme())

    def test_config_tab_owns_settings_in_three_named_sections(self):
        labels = {tag: dpg.get_item_configuration(tag)["label"]
                  for tag in ("monitor_tab", "config_tab", "diagnostics_tab")}
        self.assertEqual(labels, {
            "monitor_tab": "Bancada",
            "config_tab": "Configuração e calibração",
            "diagnostics_tab": "Diagnóstico",
        })
        self.assertEqual(len(dpg.get_item_children("bench_tabs", 1)), 3)
        for tag in ("encoders_tab", "motor_tab", "lqr_tab"):
            self.assertFalse(dpg.does_item_exist(tag), tag)
        sections = {
            "config_sensors_section": "Sensores e calibração",
            "motor_section": "Motor e operação",
            "lqr_section": "Equilíbrio LQR",
        }
        for tag, label in sections.items():
            self.assertEqual(dpg.get_item_configuration(tag)["label"], label)
            self.assertEqual(dpg.get_item_parent(tag), "config_content")
        for tag in ("acquisition_section", "encoders_section"):
            self.assertFalse(dpg.does_item_exist(tag), tag)

        def owning_tab(tag):
            item = dpg.get_item_parent(tag)
            while dpg.get_item_type(item) != "mvAppItemType::mvTab":
                item = dpg.get_item_parent(item)
            return item

        for tag in ("arm_control", "measure_rl", "test_drive", "motor_test_status",
                    "setting_current_kp_milli", "setting_torque_constant_unm_a",
                    "enable_control", "control_status", "setting_lqr_angle_gain_micro",
                    "setting_command_timeout_ms", "mode", "setting_motor_period_us",
                    "pendulum_calibrate", "motion_start", "setting_search"):
            self.assertEqual(owning_tab(tag), "config_tab", tag)
        fields = DRIVER_SETTINGS + LQR_SETTINGS
        self.assertEqual(len(fields), len(set(fields)))
        self.assertFalse(set(DRIVER_SETTINGS) & set(LQR_SETTINGS))

    def test_editing_visible_fields_preserves_adc_curve(self):
        settings = replace(BenchSettings(), motor_adc_correction_mv=(10,) * 31)
        self.confirm_settings(settings, True)
        self.assertEqual(self.bench.read_settings_form(), settings)
        dpg.set_value("setting_motor_min_mv", 0.340)
        self.assertEqual(self.bench.read_settings_form().motor_adc_correction_mv,
                         settings.motor_adc_correction_mv)
        self.assertIn("32 faixas", dpg.get_value("motor_adc_correction_status"))

    def test_board_buttons_sit_in_the_global_toolbar_outside_the_tabs(self):
        for tag in ("apply_settings", "save_settings", "get_settings"):
            self.assertEqual(dpg.get_item_parent(tag), "board_toolbar")
        self.assertEqual(dpg.get_item_parent("board_toolbar"), "top_bar_left")
        self.assertEqual(dpg.get_item_parent("top_bar_left"), "top_bar_row")
        self.assertEqual(dpg.get_item_parent("top_bar_row"), "top_bar_table")
        self.assertEqual(dpg.get_item_parent("top_bar_table"), "top_bar")
        self.assertEqual(dpg.get_item_parent("top_bar"), "bench")
        self.assertEqual(dpg.get_item_parent("config_tab"), "bench_tabs")
        self.assertTrue(dpg.is_item_visible("board_toolbar"))
        self.assertFalse(dpg.get_item_configuration("reconnect")["enabled"])

    def test_plot_axes_curve_toggles_and_nested_headers_are_configured(self):
        for name, label in (("pendulum", "Ângulo (rad)"), ("motor", "Velocidade (rad/s)")):
            self.assertEqual(dpg.get_item_configuration(f"{name}_y")["label"], label)
            # A faixa de curvas é a única indicação de cor; não há legenda
            # dentro do gráfico.
            self.assertFalse(dpg.does_item_exist(f"{name}_legend"), name)
            for suffix in ("raw_curve", "curve", "i2c_curve"):
                self.assertEqual(dpg.get_item_parent(f"{name}_show_{suffix}"), f"{name}_curves")
            self.assertFalse(dpg.get_value(f"{name}_show_raw_curve"))
            self.assertTrue(dpg.get_value(f"{name}_show_curve"))
            self.assertTrue(dpg.get_value(f"{name}_show_i2c_curve"))
        self.assertFalse(dpg.does_item_exist("help_button"))
        nested = ("filter_panel", "rate_filter_panel", "settings_panel",
                  "manual_gains_panel", "motor_diagnostics_panel",
                  "motor_identified_panel", "motor_drive_settings_panel",
                  "balance_adaptation_panel", "lqr_calibration_panel",
                  "center_stops_panel", "lqr_gains_panel")
        for tag in nested:
            self.assertEqual(dpg.get_item_configuration(tag)["indent"], 18, tag)
        for tag in ("config_sensors_section", "motor_section", "lqr_section"):
            self.assertEqual(dpg.get_item_configuration(tag)["indent"], -1, tag)
        # O conteúdo também acompanha o nível da tag, não só o cabeçalho.
        for tag in ("setting_motor_supply_mv", "supply_hint", "mode",
                    "setting_motor_period_us", "calibration_hint",
                    "setting_filter_type", "balance_status",
                    "motor_driver_diagnostic", "motor_parameters_hint",
                    "plot_options_hint"):
            self.assertEqual(dpg.get_item_configuration(tag)["indent"], 18, tag)

    def test_diagnostics_show_system_and_motor_measurements(self):
        system = SystemDiagnostic(10000, 9, 15, 15, 200000, 180000, 3072, 1500, 1024,
                                  420, 880, 170, 250)
        pulse = InductanceDiagnostic(10000, 1, 4, 8, 0, 100, 108, -2000, 150000, 930000)
        current = CurrentSenseDiagnostic(10000, 1, 1700, 1675, 1650, 1650)
        self.inject(("system_diagnostic", system))
        self.inject(("inductance", pulse))
        self.inject(("current_sense", current))
        self.draw()
        readings = {
            "system_diagnostic": ("queda de tensão (brownout)", "controle 3072",
                                  "Trabalho da task de controle 420 µs (máx. 880)",
                                  "FOC 170 µs (máx. 250)"),
            "inductance": ("corrente estabilizada", "108 µs", "0.1500 A"),
            "current_sense": ("1700 / 1675 mV", "offsets 1650 / 1650 mV"),
        }
        for tag, expected in readings.items():
            with self.subTest(widget=tag):
                text = dpg.get_value(tag)
                for fragment in expected:
                    self.assertIn(fragment, text)

    def test_driver_fault_requires_stop_instead_of_offering_rejected_tests(self):
        diagnostic = MotorDiagnostic(10000, 8, 2, 0x103, 3000, 0, 500, 30000, 1,
                                     270000, -160000, -110000, 250000)
        self.inject(("motor_diagnostic", diagnostic))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("calibrate_motor")["enabled"])
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertTrue(dpg.get_item_configuration("stop_motor")["enabled"])
        self.assertIn("Use Parar motor", dpg.get_value("motor_driver_diagnostic"))
        self.inject(("motor_diagnostic", replace(diagnostic, fault=0, error=0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("calibrate_motor")["enabled"])

    def test_motor_results_require_explicit_apply_and_save_and_stop_bypasses_pending(self):
        result = MotorResult(10000, 10, 100, 0, 7, 5300, 1200, 1300, 140000, 102300)
        status = ControlStatus(10000, 0, 0, 1, 1, 0, 0, -1000, 2000, 3000, 0, 0, 0, 0, 0)
        self.inject(("control", status))
        self.inject(("motor", result))
        self.draw()
        self.assertIn("ensaio concluído", dpg.get_value("motor_test_status"))
        self.assertTrue(dpg.get_item_configuration("enable_control")["enabled"])
        before = self.bench.active_settings
        self.bench.adopt_motor_result()
        self.assertEqual(dpg.get_value("setting_motor_pole_pairs"), 7)
        self.assertAlmostEqual(dpg.get_value("setting_torque_constant_unm_a"), 0.1023, places=6)
        self.assertEqual(self.bench.active_settings, before)
        self.assertTrue(self.commands_empty())
        self.bench.apply_settings()
        wanted = self.bench.read_settings_form()
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.assertEqual(self.bench.active_settings, before)
        self.assertTrue(self.bench.send_request("DISABLE"))
        self.assertEqual(self.next_command(), settings_command(3, "DISABLE"))
        self.inject(("reply", SettingsReply("DISABLE", 3, "OK", before)))
        self.draw()
        self.assertIn("Motor parado", dpg.get_value("command_status"))

    def test_saved_motor_parameters_require_alignment_before_kv(self):
        saved = replace(self.bench.active_settings, motor_pole_pairs=7, motor_resistance_mohm=11278)
        self.confirm_settings(saved, True)
        status = ControlStatus(10000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        self.inject(("control", status))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertFalse(self.bench.send_request("MEASURE_KV"))
        self.assertTrue(self.commands_empty())
        self.assertIn("Identificar polos e alinhar", dpg.get_value("command_status"))
        self.assertIn("parâmetros salvos", dpg.get_value("motor_test_hint"))
        self.inject(("control", replace(status, time_us=20000, calibrated=1)))
        self.inject(("motor", MotorResult(20000, 5, 100, 0, 7, 11278, 1739, 1162, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertTrue(self.bench.send_request("MEASURE_KV"))
        self.assertEqual(self.next_command(), settings_command(2, "MEASURE_KV"))

    def test_finished_test_copies_measured_values_to_the_form(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor", MotorResult(10000, 9, 50, 0, 7, 11278, 0, 0, 0, 0)))
        self.draw()
        self.assertEqual(dpg.get_value("setting_motor_kv_milli"), 0)
        self.inject(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 138230, 103630)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_kv_milli"), 138.23, places=2)
        self.assertAlmostEqual(dpg.get_value("setting_torque_constant_unm_a"), 0.10363, places=5)
        self.assertAlmostEqual(dpg.get_value("setting_motor_resistance_mohm"), 11.278, places=3)
        self.assertIn("copiados", dpg.get_value("command_status"))
        # Copiar não aplica: a placa continua com o conjunto anterior e nada foi salvo.
        self.assertTrue(self.commands_empty())
        self.assertEqual(self.bench.active_settings.motor_kv_milli, 0)

    def test_kv_requires_resistance_but_rl_does_not(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("measure_rl")["enabled"])
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertFalse(self.bench.send_request("MEASURE_KV"))
        self.assertIn("resistência", dpg.get_value("command_status"))
        self.inject(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("measure_kv")["enabled"])

    def test_manual_motor_commands_require_alignment_and_confirm_serial_request(self):
        self.assertFalse(self.bench.send_motion())
        self.assertTrue(self.commands_empty())
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.confirm_settings(settings, True)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("motion_start")["enabled"])
        dpg.set_value("motion_mode", "Velocidade")
        dpg.set_value("motion_speed", 5.0)
        dpg.set_value("motion_direction", "Horário")
        dpg.set_value("motion_torque_limit", 0.002)
        self.assertTrue(self.bench.send_motion())
        command = MotorCommand(mode=2, speed_mrad_s=-5000, torque_limit_unm=2000)
        self.assertEqual(self.next_command(), motor_command(2, command, settings))
        self.inject(("reply", SettingsReply("MOTOR", 2, "OK", settings)))
        self.draw()
        self.assertIn("confirmado", dpg.get_value("command_status"))
        self.inject(("motion", MotionStatus(20000, 2, 0, -5000, 0, 2000,
                                                      10000, 1000, 0, 1000, -12500, -4900, -1500)))
        self.draw()
        self.assertIn("-5.000 rad/s", dpg.get_value("motion_status"))
        self.assertIn("manual: velocidade", dpg.get_value("control_status"))
        self.assertFalse(self.bench.motor_armed)
        self.assertTrue(self.bench.send_request("DISABLE"))
        self.assertEqual(self.next_command(), settings_command(3, "DISABLE"))

    def test_motor_dial_tracks_raw_angle_even_when_graph_is_paused_and_rejects_invalid_readings(self):
        self.bench.toggle_pause()
        point = replace(self.first, time_us=30000, motor_time_us=29500,
                        motor_raw_angle_rad=math.pi / 2, motor_angle_rad=1)
        self.receive(point)
        end = dpg.get_item_configuration("motor_dial_needle")["p2"]
        self.assertAlmostEqual(end[0], 62, places=3)
        self.assertAlmostEqual(end[1], 150, places=3)
        self.assertIn("90.0°", dpg.get_item_configuration("motor_dial_reading")["text"])
        self.receive(replace(point, time_us=40000, motor_time_us=39500, motor_valid=False, motor_error=259))
        self.assertFalse(dpg.get_item_configuration("motor_dial_needle")["show"])
        self.assertFalse(self.bench.set_dial_target(1))
        self.assertTrue(self.commands_empty())

    def test_motor_parameters_scroll_on_left_while_dial_stays_on_right(self):
        dpg.set_value("bench_tabs", dpg.get_alias_id("config_tab"))
        dpg.set_value("motor_section", True)
        self.draw()
        left = dpg.get_item_pos("motor_parameters_panel")
        right = dpg.get_item_pos("motor_dial_panel")
        self.assertGreater(right[0], left[0] + 300)
        self.assertEqual(dpg.get_item_parent("motion_mode"), "motor_parameters_panel")
        self.assertEqual(dpg.get_item_parent("motor_dial"), "motor_dial_panel")
        dpg.configure_item("motor_parameters_panel", height=300)
        self.draw()
        before = dpg.get_item_rect_min("motor_dial")
        dpg.set_y_scroll("motor_parameters_panel", 250)
        self.draw()
        self.assertGreater(dpg.get_y_scroll("motor_parameters_panel"), 0)
        self.assertEqual(dpg.get_item_rect_min("motor_dial"), before)
        self.assertTrue(dpg.get_item_configuration("stop_motor")["enabled"])

    def test_motor_dial_prepares_shortest_position_without_sending_and_mouse_drag_updates_target(self):
        point = replace(self.first, time_us=30000, motor_time_us=29500,
                        motor_raw_angle_rad=math.radians(359))
        self.receive(point)
        self.assertTrue(self.bench.set_dial_target(math.radians(1)))
        self.assertAlmostEqual(dpg.get_value("motion_position"), math.radians(2), places=6)
        self.assertEqual(dpg.get_value("motion_mode"), "Posição")
        self.assertTrue(self.commands_empty())
        for angle in (0, math.pi / 2, math.pi, 3 * math.pi / 2):
            x, y = dial_point(angle, 112)
            self.assertAlmostEqual(dial_angle(x, y), angle)
        self.assertAlmostEqual(dial_target_position(math.radians(1), math.radians(359), 20),
                               20 + math.radians(2))
        with patch("pendulum_bench.gui.dpg.is_item_visible", return_value=True), \
             patch("pendulum_bench.gui.dpg.is_item_hovered", return_value=True), \
             patch.object(self.bench, "motor_dial_mouse_position", return_value=(38, 150)):
            self.bench.begin_motor_dial_drag()
        self.assertTrue(self.bench.dial_dragging)
        self.assertAlmostEqual(self.bench.dial_target_angle_rad, math.pi / 2)
        with patch.object(self.bench, "motor_dial_mouse_position", return_value=(150, 262)):
            self.bench.drag_motor_dial()
        self.assertAlmostEqual(self.bench.dial_target_angle_rad, math.pi)
        self.bench.end_motor_dial_drag()
        self.assertFalse(self.bench.dial_dragging)
        self.assertTrue(self.commands_empty())

    def test_motor_dial_position_is_converted_to_active_origin_and_requires_apply(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.confirm_settings(settings, True)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motion", MotionStatus(20000, 3, 0, 0, 15000, 1000,
                                                      10000, 1000, 0, 1000, 12000, 0, 0)))
        self.receive(self.first)
        actual = self.bench.current_motor_angle()
        self.bench.set_dial_target((actual + 0.5) % math.tau)
        self.assertAlmostEqual(dpg.get_value("motion_position"), 12.5)
        self.assertTrue(self.commands_empty())
        self.assertTrue(self.bench.send_motion())
        command = MotorCommand(mode=3, position_mrad=12500, torque_limit_unm=10000)
        self.assertEqual(self.next_command(), motor_command(2, command, settings))

    def test_motor_dial_uses_matching_status_origin_when_angle_stream_is_newer(self):
        self.inject(("motor_drive", MotorDriveDiagnostic(
            20000, 1, 1, 1024, 1024, 1024, 0, 0, 19000, 0, 1000000, 0, 1)))
        self.inject(("motion", MotionStatus(20000, 3, 0, 0, 15000, 1000,
                                                      10000, 1000, 0, 1000, 12000, 0, 0)))
        self.receive(replace(self.first, time_us=30000, motor_time_us=29500, motor_raw_angle_rad=1.2))
        self.assertTrue(self.bench.set_dial_target(1.5))
        self.assertAlmostEqual(dpg.get_value("motion_position"), 12.5)
        self.assertTrue(self.commands_empty())

    def test_motor_dial_uses_driver_when_angle_telemetry_is_disabled_and_hides_stale_data(self):
        self.confirm_settings(replace(BenchSettings(), telemetry_enabled=0), True)
        self.inject(("motor_drive", MotorDriveDiagnostic(
            20000, 0, 0, 0, 0, 0, 0, 0, 19000, 0, 1570796, 0, 1)))
        self.draw()
        self.assertAlmostEqual(self.bench.current_motor_angle(), math.pi / 2, places=5)
        with patch("pendulum_bench.gui.time.monotonic", return_value=time.monotonic() + 1):
            self.bench.update_motor_dial()
            self.assertFalse(dpg.get_item_configuration("motor_dial_needle")["show"])
            self.assertFalse(self.bench.set_dial_target(1))

    def test_manual_motor_rejects_excessive_torque_and_nonfinite_targets(self):
        self.confirm_settings(replace(BenchSettings(), torque_constant_unm_a=100000), True)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        for tag, value in (("motion_torque_limit", 1.0), ("motion_position", math.nan)):
            dpg.set_value(tag, value)
            self.assertFalse(self.bench.send_motion())
            self.assertTrue(self.commands_empty())
            dpg.set_value(tag, 0.001 if tag == "motion_torque_limit" else 0)

    def test_only_global_stop_remains_and_cancels_a_pending_request(self):
        stops = [item for item in dpg.get_all_items()
                 if dpg.get_item_configuration(item).get("label", "").startswith("Parar motor")]
        self.assertEqual(len(stops), 1)
        self.assertEqual(dpg.get_item_parent("stop_motor"), "command_bar")
        self.assertEqual(dpg.get_item_parent("command_bar"), "top_bar_row")
        for tag in ("dial_stop", "motion_stop", "disable_control", "disable_control_lqr"):
            self.assertFalse(dpg.does_item_exist(tag))
        self.assertTrue(self.bench.send_request("CALIBRATE"))
        self.assertTrue(dpg.get_item_configuration("stop_motor")["enabled"])
        dpg.get_item_callback("stop_motor")()
        self.assertEqual(self.next_command(), settings_command(3, "DISABLE"))
        self.assertTrue(self.commands_empty())

    def test_screenshot_torque_error_is_specific_and_zero_velocity_is_explained(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.confirm_settings(settings, True)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertAlmostEqual(dpg.get_item_configuration("motion_torque_limit")["max_value"], 0.01)
        dpg.set_value("motion_mode", "Velocidade")
        dpg.set_value("motion_speed", 0)
        dpg.set_value("motion_torque_limit", 0.0284)
        self.bench.configure_motion_fields()
        self.assertIn("0.01000", dpg.get_value("motion_input_hint"))
        self.assertIn("0.02840", dpg.get_value("motion_input_hint"))
        self.assertFalse(dpg.get_item_configuration("motion_start")["enabled"])
        self.assertFalse(self.bench.send_motion())
        self.assertTrue(self.commands_empty())
        dpg.set_value("motion_torque_limit", 0.005)
        self.bench.configure_settings_buttons()
        self.assertIn("zero mantém o motor parado", dpg.get_value("motion_input_hint"))
        self.assertEqual(dpg.get_item_configuration("motion_start")["label"], "Manter velocidade zero")
        dpg.set_value("motion_speed", 1)
        dpg.set_value("motion_direction", "Horário")
        self.bench.configure_settings_buttons()
        self.assertTrue(dpg.get_item_configuration("motion_start")["enabled"])
        self.assertTrue(self.bench.send_motion())
        command = MotorCommand(mode=2, speed_mrad_s=-1000, torque_limit_unm=5000)
        self.assertEqual(self.next_command(), motor_command(2, command, settings))

    def test_torque_widget_follows_current_cap_without_changing_board_settings(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000,
                           torque_limit_unm=50000, current_limit_ma=200)
        self.confirm_settings(settings, True)
        self.assertAlmostEqual(dpg.get_item_configuration("motion_torque_limit")["max_value"], 0.02)
        dpg.set_value("motion_torque_limit", 0.019)
        reduced = replace(settings, current_limit_ma=100)
        self.confirm_settings(reduced, True)
        self.assertAlmostEqual(dpg.get_value("motion_torque_limit"), 0.01)
        self.assertEqual(self.bench.active_settings.torque_limit_unm, 50000)
        self.assertTrue(self.commands_empty())

    def test_manual_mode_ignores_hidden_target_fields(self):
        self.confirm_settings(replace(BenchSettings(), torque_constant_unm_a=100000), True)
        dpg.set_value("motion_mode", "Velocidade")
        dpg.set_value("motion_position", math.nan)
        dpg.set_value("motion_torque", math.inf)
        self.assertEqual(self.bench.read_motion_command().speed_mrad_s, 1000)

    def test_initial_manual_gains_include_integral_and_use_applied_torque_cap(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.confirm_settings(settings, True)
        dpg.set_value("motion_mode", "Velocidade")
        command = self.bench.read_motion_command()
        self.assertEqual((command.velocity_kp_micro, command.velocity_ki_micro,
                          command.position_kp_milli, command.torque_limit_unm), (20000, 2000, 8000, 10000))
        dpg.set_value("motion_torque_limit", 0.002)
        self.confirm_settings(settings, False)
        self.assertEqual(dpg.get_value("motion_torque_limit"), 0.002)

    def test_arm_button_powers_the_bridge_without_starting_the_lqr(self):
        self.confirm_settings(replace(BenchSettings(), motor_pole_pairs=7), True)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(
            10000, 0, 0, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.assertEqual(dpg.get_item_configuration("arm_control")["label"], "Armar com torque zero")
        self.assertTrue(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertTrue(dpg.get_item_configuration("enable_control")["enabled"])
        self.assertIn("motor desabilitado", dpg.get_value("control_status"))
        self.bench.send_request("ARM")
        self.assertEqual(self.next_command(), settings_command(2, "ARM"))
        self.inject(("reply", SettingsReply("ARM", 2, "OK", self.bench.active_settings)))
        self.draw()
        self.assertIn("Motor armado", dpg.get_value("command_status"))
        # Ponte ligada sem LQR: torque zero e controles de ensaio bloqueados.
        self.inject(("motor_drive", MotorDriveDiagnostic(
            20000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertIn("motor armado", dpg.get_value("control_status"))
        self.assertTrue(dpg.get_item_configuration("enable_control")["enabled"])
        for tag in ("calibrate_motor", "test_drive", "measure_rl", "measure_kv",
                    "apply_settings", "save_settings"):
            self.assertFalse(dpg.get_item_configuration(tag)["enabled"], tag)
        self.assertIn("desarme", dpg.get_value("motor_test_hint"))
        dpg.get_item_callback("stop_motor")()
        self.assertEqual(self.next_command(), settings_command(3, "DISABLE"))

    def test_arm_requires_alignment_and_explains_the_missing_step(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.bench.send_request("ARM")
        self.assertTrue(self.commands_empty())
        self.assertIn("Identificar polos", dpg.get_value("command_status"))

    def test_board_reset_clears_history_and_stale_armed_state(self):
        self.inject(("motor_drive", MotorDriveDiagnostic(
            10000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.receive(replace(self.first, sequence=2, time_us=30000, pendulum_time_us=29000))
        self.assertEqual(len(self.bench.history), 2)
        # Depois do reset o firmware inicia com EN baixo; não herdar a ponte anterior.
        first_after_reset = replace(self.first, sequence=0, time_us=1000,
                                    pendulum_time_us=500, motor_time_us=500)
        self.receive(first_after_reset)
        self.assertEqual(list(self.bench.history), [first_after_reset])
        self.assertIsNone(self.bench.motor_drive_diagnostic)
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertIn("ponte volta desligada", dpg.get_value("motor_drive_diagnostic"))

    def test_lqr_state_uses_the_stop_label_and_remains_separate_from_arming(self):
        self.inject(("control", ControlStatus(10000, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(
            10000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertIn("Controle ativado", dpg.get_value("control_status"))
        self.assertIn("Controle ativado", dpg.get_value("motor_test_hint"))
        dpg.get_item_callback("stop_motor")()
        self.assertEqual(self.next_command(), settings_command(2, "DISABLE"))

    def test_quick_buttons_mirror_control_states_and_send_commands(self):
        self.assertFalse(dpg.get_item_configuration("quick_arm")["enabled"])
        self.assertIn("Armar motor:", dpg.get_value("quick_hint"))
        for tag in ("quick_arm", "quick_enable"):
            self.assertEqual(dpg.get_item_parent(tag), "command_bar")
            self.assertTrue(dpg.is_item_visible(tag))
        self.confirm_settings(replace(BenchSettings(), motor_pole_pairs=7), True)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("quick_arm")["enabled"])
        self.assertTrue(dpg.get_item_configuration("quick_enable")["enabled"])
        self.assertEqual(dpg.get_item_configuration("quick_arm")["enabled"],
                         dpg.get_item_configuration("arm_control")["enabled"])
        self.assertEqual(dpg.get_item_configuration("quick_enable")["enabled"],
                         dpg.get_item_configuration("enable_control")["enabled"])
        dpg.get_item_callback("quick_arm")()
        self.assertEqual(self.next_command(), settings_command(2, "ARM"))
        self.inject(("reply", SettingsReply("ARM", 2, "OK", self.bench.active_settings)))
        self.draw()
        dpg.get_item_callback("quick_enable")()
        self.assertEqual(self.next_command(), settings_command(3, "ENABLE"))

    def _start_calibration_request(self):
        self.assertTrue(self.bench.send_request("CALIBRATE"))
        command = self.session._next_command()  # noqa: SLF001 - cenário sintético
        self.assertIsNotNone(command)
        self.session._publish("request_sent", command.request_id, time.monotonic())
        self.draw()
        self.inject(("reply", SettingsReply("CALIBRATE", command.request_id, "OK",
                                            self.bench.active_settings)))
        self.draw()
        self.assertTrue(self.bench.alignment_calibration_pending)

    def test_alignment_stage_5_never_saves_automatically(self):
        self._start_calibration_request()
        dpg.set_value("setting_motor_period_us", 7.5)
        self.inject(("motor", MotorResult(10000, 5, 100, 0, 7, 11278, 1739, 1162, 0, 0)))
        self.draw()
        self.assertFalse(self.bench.alignment_calibration_pending)
        self.assertTrue(self.commands_empty())  # nada de SET+SAVE automático
        self.assertIn("Gravar ajustes na placa", dpg.get_value("command_status"))

    def test_alignment_stage_14_and_other_tests_do_not_autosave(self):
        self._start_calibration_request()
        self.inject(("motor", MotorResult(10000, 14, 100, 0, 0, 11278, 1739, 1162, 0, 0)))
        self.draw()
        self.assertFalse(self.bench.alignment_calibration_pending)
        self.assertTrue(self.commands_empty())
        self._start_calibration_request()
        self.inject(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 138230, 103630)))
        self.draw()
        self.assertTrue(self.commands_empty())

    def test_drive_test_invalidates_alignment_immediately_and_explains_next_step(self):
        saved = replace(self.bench.active_settings, motor_resistance_mohm=11278)
        self.confirm_settings(saved, True)
        status = ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        self.inject(("control", status))
        self.draw()
        self.assertTrue(self.bench.send_request("TEST_DRIVE"))
        self.next_command()
        self.inject(("reply", SettingsReply("TEST_DRIVE", 2, "OK", saved)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertFalse(self.bench.control_status.calibrated)
        self.inject(("motor", MotorResult(20000, 14, 100, 0, 0, 11278, 1739, 1162, 0, 0)))
        # Mesmo uma cópia anterior do estado não libera KV após o teste sem encoder.
        self.inject(("control", status))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertIn("Refaça o alinhamento", dpg.get_value("command_status"))
        self.assertIn("testar sem encoder", dpg.get_value("motor_test_hint"))
        self.inject_sample(OSError("USB removida"))
        self.draw()
        self.assertIsNone(self.bench.control_status)
        self.assertIsNone(self.bench.motor_result)

    def test_running_motor_test_disables_start_buttons_but_keeps_stop(self):
        self.inject(("control", ControlStatus(10000, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("calibrate_motor")["enabled"])
        self.assertFalse(dpg.get_item_configuration("enable_control")["enabled"])
        self.assertTrue(dpg.get_item_configuration("stop_motor")["enabled"])

    def test_failed_motor_test_shows_cause_and_replaces_started_message(self):
        self.bench.finish_request("Identificação de polos iniciada; acompanhe o progresso.")
        diagnostic = MotorDiagnostic(10000, 8, 2, 0x103, 5200, 0, 500, 7500, 1,
                                     270000, -160000, -110000, 250000)
        self.inject(("motor_diagnostic", diagnostic))
        self.inject(("motor", MotorResult(10000, 11, 0, 0x103, 0, 0, 0, 0, 0, 0)))
        self.draw()
        text = dpg.get_value("motor_driver_diagnostic")
        self.assertIn("corrente de fase acima do limite", text)
        self.assertIn("pico 0.2700 A", text)
        self.assertIn("limite 0.2500 A", text)
        self.assertIn("Ensaio interrompido", dpg.get_value("command_status"))
        self.assertIs(self.bench.motor_diagnostic, diagnostic)
        self.bench.finish_request("Ajustes lidos da placa.")
        self.inject(("motor", MotorResult(20000, 11, 0, 0x103, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertEqual(dpg.get_value("command_status"), "Ajustes lidos da placa.")

    def test_bridge_snapshot_enables_separate_drive_test_and_is_visible(self):
        self.assertFalse(dpg.get_item_configuration("test_drive")["enabled"])
        # Ponte desligada é o estado que libera os ensaios; EN ligado indica armado.
        diagnostic = MotorDriveDiagnostic(10000, 0, 0, 1024, 1024, 1024, 0, 0,
                                          5000, 100000, 101000, 200000, 1)
        self.inject(("motor_drive", diagnostic))
        self.draw()
        self.assertIs(self.bench.motor_drive_diagnostic, diagnostic)
        self.assertIn("EN solicitado/lido 0/0", dpg.get_value("motor_drive_diagnostic"))
        self.assertTrue(dpg.get_item_configuration("test_drive")["enabled"])
        self.inject(("control", ControlStatus(10000, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("test_drive")["enabled"])
        self.inject(("motor", MotorResult(20000, 14, 100, 0, 7, 1000, 0, 0, 0, 0)))
        self.draw()
        self.assertIn("teste de acionamento concluído", dpg.get_value("motor_test_status"))
        self.assertFalse(dpg.get_item_configuration("adopt_motor_result")["enabled"])

    def test_phase_currents_are_visible_with_driver_stopped(self):
        diagnostic = MotorDiagnostic(10000, 0, 0, 0, 0, 0, 500, 30000, 1,
                                     100000, -50000, -50000, 250000)
        self.inject(("motor_diagnostic", diagnostic))
        self.draw()
        text = dpg.get_value("motor_driver_diagnostic")
        self.assertIn("sem falha registrada", text)
        self.assertIn("Correntes de fase A/B/C: 0.1000 / -0.0500 / -0.0500 A", text)

    def test_encoder_fault_shows_original_error_and_trigger_currents(self):
        diagnostic = MotorDiagnostic(10000, 22, 2, 0x108, 593, 4487, 476, 30000, 1,
                                     40000, -20000, -20000, 250000)
        self.inject(("motor_diagnostic", diagnostic))
        self.draw()
        text = dpg.get_value("motor_driver_diagnostic")
        self.assertIn("encoder: ADC saturado", text)
        self.assertIn("erro 0x108", text)
        self.assertIn("Correntes no disparo A/B/C", text)

    def test_old_firmware_generic_fault_requests_detailed_firmware(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 0, 1, 7, 0x103,
                                                         0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertIn("Atualize o firmware", dpg.get_value("motor_driver_diagnostic"))

    def test_diagnostics_report_magnet_status_and_clear_on_disconnect_or_mode_change(self):
        self.inject(("diagnostic", parse_diagnostic("D,1,MOTOR,10000,ANALOG,CONFIG_READ,259,-1,-1")))
        self.inject(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,ANALOG,OK,0,0,-1")))
        self.draw()
        self.assertIn("Falha ao ler CONF", dpg.get_value("motor_diagnostic"))
        self.assertIn("OUT FULL (esperado REDUCED)", dpg.get_value("pendulum_diagnostic"))
        self.confirm_settings(replace(BenchSettings(), read_mode="I2C"), True)
        self.assertIn("aguardando", dpg.get_value("motor_diagnostic"))
        self.inject(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,I2C,OK,0,0,48")))
        self.draw()
        self.assertIn("ímã fraco", dpg.get_value("pendulum_diagnostic"))
        self.inject_sample(OSError("desconectado"))
        self.draw()
        self.assertIn("aguardando", dpg.get_value("pendulum_diagnostic"))

    def test_diagnostics_remain_visible_when_graph_is_paused_and_telemetry_is_disabled(self):
        self.bench.toggle_pause()
        self.confirm_settings(replace(BenchSettings(), read_mode="I2C", telemetry_enabled=0), True)
        self.inject(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,I2C,OK,0,0,40")))
        self.draw()
        self.assertIn("ímã forte demais", dpg.get_value("pendulum_diagnostic"))

    def inject(self, event):
        kind, value = event
        if kind == "diagnostic":
            kind = "encoder_diagnostic"
        self.session._publish(kind, value, time.monotonic())

    def inject_sample(self, item):
        if isinstance(item, Exception):
            self.session._publish("error", item, time.monotonic())
        else:
            sample, stats = item
            snapshot = StreamStatsSnapshot(stats.received_frames, stats.missing_frames, stats.restarts)
            self.session._publish_sample(sample, snapshot, time.monotonic())

    def next_command(self):
        command = self.session._next_command()
        if command is None:
            raise AssertionError("Nenhum comando aguardando transmissão")
        self.session._publish("request_sent", command.request_id, time.monotonic())
        return command.packet

    def commands_empty(self):
        return not self.session._commands

    def confirm_settings(self, settings, show_form=True):
        self.session._publish("reply", SettingsReply("STATUS", None, "OK", settings), time.monotonic())
        self.draw()
        if show_form:
            self.bench.write_settings_form(settings)

    def draw(self):
        self.bench.last_plot_s = 0
        self.bench.update()
        for _ in range(3):
            dpg.render_dearpygui_frame()
            self.bench.after_render()

    def receive(self, sample):
        self.inject_sample((sample, StreamStats(received_frames=sample.sequence)))
        self.draw()

    def set_curve_visibility(self, name, suffix, visible):
        tag = f"{name}_show_{suffix}"
        dpg.set_value(tag, visible)
        dpg.get_item_callback(tag)(tag, visible, dpg.get_item_user_data(tag))

    @staticmethod
    def speed_between(angle_a, angle_b, time_a_us, time_b_us):
        """Velocidade da roda usada pelo plot: menor arco / intervalo."""
        delta = (angle_b - angle_a + math.pi) % math.tau - math.pi
        return delta / ((time_b_us - time_a_us) / 1e6)

    def assert_curve_equal(self, actual, expected):
        self.assertEqual(actual[0], expected[0])
        self.assertEqual(len(actual[1]), len(expected[1]))
        for got, want in zip(actual[1], expected[1]):
            if isinstance(want, float) and math.isnan(want):
                self.assertTrue(isinstance(got, float) and math.isnan(got))
            else:
                self.assertEqual(got, want)

    @staticmethod
    def calibration_status(encoder=0, mode=0, state=1, progress=40, coverage=120,
                           samples=500, error=0):
        return CalibrationStatus(10000, encoder, mode, state, progress, coverage, samples, error)

    def start_and_confirm_calibration(self, start, encoder, mode):
        start()
        request_id = self.session.state.pending_request.request_id
        self.assertEqual(self.next_command(),
                         calibration_command(request_id, encoder, mode, 1))
        self.inject(("reply", SettingsReply("CALIBRATION", request_id, "OK", None)))
        self.draw()
        self.assertTrue(self.bench.calibration_busy)
        return request_id

    def test_encoder_calibration_buttons_send_only_the_firmware_request(self):
        cases = (
            ("motor_calibrate", self.bench.start_motor_spin_calibration, 0, 0),
            ("pendulum_calibrate", lambda: self.bench.start_calibration(None, None, "pendulum"), 1, 0),
            ("pendulum_calibrate_center", self.bench.start_center_adc_calibration, 1, 1),
        )
        for tag, start, encoder, mode in cases:
            with self.subTest(tag=tag):
                self.start_and_confirm_calibration(start, encoder, mode)
                self.assertIn("solicitada", dpg.get_value(
                    f"{'motor' if encoder == 0 else 'pendulum'}_calibration_status"))
                self.inject(("calibration_status", self.calibration_status(
                    encoder=encoder, mode=mode, state=3, progress=100, coverage=300)))
                self.draw()
                self.assertFalse(self.bench.calibration_busy)

    def test_encoder_calibration_applies_without_saving(self):
        # A calibração só aplica na RAM; a NVS muda exclusivamente no botão.
        self.start_and_confirm_calibration(
            lambda: self.bench.start_calibration(None, None, "pendulum"), 1, 0)
        calibrated = replace(BenchSettings(), pendulum_min_mv=358, pendulum_max_mv=2993,
                             balance_max_offset_mdeg=15000)
        self.inject(("reply", SettingsReply("STATUS", None, "OK", calibrated)))
        self.draw()
        self.inject(("calibration_status", self.calibration_status(
            encoder=1, mode=0, state=3, progress=100, coverage=180, samples=402)))
        self.draw()
        self.assertIsNone(self.session.state.saved_settings)
        self.assertTrue(self.commands_empty())  # nenhum SAVE automático
        self.assertIn("Use Gravar ajustes na placa para persistir",
                      dpg.get_value("pendulum_calibration_status"))
        self.assertIn("ainda não gravado", dpg.get_value("save_hint"))

    def test_early_finish_click_guides_without_aborting(self):
        self.start_and_confirm_calibration(
            lambda: self.bench.start_calibration(None, None, "pendulum"), 1, 0)
        self.inject(("calibration_status", self.calibration_status(
            encoder=1, mode=0, state=1, progress=90, coverage=150, samples=9000)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("pendulum_finish_calibration")["enabled"])
        dpg.get_item_callback("pendulum_finish_calibration")()
        self.assertTrue(self.commands_empty())
        self.assertIn("Faltam 10°", dpg.get_value("pendulum_calibration_status"))
        self.assertIn("continue varrendo", dpg.get_value("pendulum_calibration_status"))
        self.assertTrue(self.bench.calibration_busy)

    def test_finish_button_is_only_offered_for_the_full_curve(self):
        self.start_and_confirm_calibration(self.bench.start_center_adc_calibration, 1, 1)
        self.inject(("calibration_status", self.calibration_status(
            encoder=1, mode=1, state=1, progress=60, coverage=20, samples=600)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("pendulum_finish_calibration")["enabled"])

    def test_finish_calibration_button_closes_the_active_collection(self):
        # O anteparo limita o curso; o operador conclui sem esperar 180 graus.
        self.assertFalse(dpg.get_item_configuration("pendulum_finish_calibration")["enabled"])
        self.start_and_confirm_calibration(
            lambda: self.bench.start_calibration(None, None, "pendulum"), 1, 0)
        self.inject(("calibration_status", self.calibration_status(
            encoder=1, mode=0, state=1, progress=99, coverage=166, samples=16128)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("pendulum_finish_calibration")["enabled"])
        self.assertFalse(dpg.get_item_configuration("motor_finish_calibration")["enabled"])
        dpg.get_item_callback("pendulum_finish_calibration")()
        request_id = self.session.state.pending_request.request_id
        self.assertEqual(self.next_command(), calibration_command(request_id, 1, 0, 2))
        self.inject(("reply", SettingsReply("CALIBRATION", request_id, "OK", None)))
        self.draw()
        self.assertIn("Conclusão solicitada", dpg.get_value("pendulum_calibration_status"))
        self.inject(("calibration_status", self.calibration_status(
            encoder=1, mode=0, state=3, progress=100, coverage=166, samples=16128)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("pendulum_finish_calibration")["enabled"])

    def test_board_status_drives_progress_result_and_cancel_command(self):
        self.start_and_confirm_calibration(self.bench.start_motor_spin_calibration, 0, 0)
        self.inject(("calibration_status", self.calibration_status()))
        self.draw()
        text = dpg.get_value("motor_calibration_status")
        self.assertIn("Coletando", text)
        self.assertIn("40%", text)
        self.assertIn("120°", text)
        self.assertIn("500 amostras", text)
        self.assertTrue(dpg.get_item_configuration("motor_cancel_calibration")["enabled"])
        self.assertFalse(dpg.get_item_configuration("apply_settings")["enabled"])
        self.assertIn("Aguarde a calibração", dpg.get_value("toolbar_hint"))

        self.inject(("calibration_status", self.calibration_status(
            state=3, progress=100, coverage=320, samples=900)))
        self.draw()
        self.assertFalse(self.bench.calibration_busy)
        self.assertIn("aplicada", dpg.get_value("motor_calibration_status"))

        self.bench.start_motor_spin_calibration()
        request_id = self.session.state.pending_request.request_id
        self.next_command()
        self.inject(("reply", SettingsReply("CALIBRATION", request_id, "OK", None)))
        self.draw()
        self.inject(("calibration_status", self.calibration_status(state=1)))
        self.draw()
        dpg.get_item_callback("motor_cancel_calibration")()
        cancel_id = self.session.state.pending_request.request_id
        self.assertEqual(self.next_command(), calibration_command(cancel_id, 0, 0, 0))
        self.assertIn("Cancelamento solicitado", dpg.get_value("motor_calibration_status"))
        self.inject(("calibration_status", self.calibration_status(state=0)))
        self.draw()
        self.assertFalse(self.bench.calibration_busy)
        self.assertIn("cancelada", dpg.get_value("motor_calibration_status"))

    def test_calibration_progress_does_not_accumulate_samples_or_send_settings(self):
        self.start_and_confirm_calibration(self.bench.start_motor_spin_calibration, 0, 0)
        self.inject(("calibration_status", self.calibration_status()))
        self.draw()
        before = len(self.bench.history)
        for index in range(5):
            self.inject_sample((replace(self.first, sequence=index + 2,
                                        time_us=20000 + index * 5000,
                                        pendulum_time_us=19500 + index * 5000,
                                        motor_time_us=19800 + index * 5000),
                                StreamStats(received_frames=index + 2)))
        self.draw()
        self.assertEqual(len(self.bench.history), before + 5)
        self.assertTrue(self.commands_empty())
        self.assertEqual(self.bench.calibration_status, self.calibration_status())

    def test_calibration_rejects_powered_motor_and_noni2c_curve(self):
        self.inject(("control", ControlStatus(10000, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(
            10000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.bench.start_calibration(None, None, "pendulum")
        self.assertIn("Desarme o motor", dpg.get_value("pendulum_calibration_status"))
        self.assertTrue(self.commands_empty())

        self.inject(("motor_drive", MotorDriveDiagnostic(
            20000, 0, 0, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.confirm_settings(replace(BenchSettings(), read_mode="I2C"), True)
        self.bench.start_calibration(None, None, "pendulum")
        self.assertIn("Aplique a leitura analógica", dpg.get_value("pendulum_calibration_status"))
        self.assertTrue(self.commands_empty())

    def test_calibration_failure_reply_and_disconnect_clear_the_routine(self):
        self.bench.start_motor_spin_calibration()
        request_id = self.session.state.pending_request.request_id
        self.next_command()
        self.inject(("reply", SettingsReply("CALIBRATION", request_id, "ERROR", None)))
        self.draw()
        self.assertFalse(self.bench.calibration_busy)
        self.assertIn("não iniciada", dpg.get_value("motor_calibration_status"))

        self.bench.start_motor_spin_calibration()
        request_id = self.session.state.pending_request.request_id
        self.next_command()
        self.inject(("reply", SettingsReply("CALIBRATION", request_id, "OK", None)))
        self.draw()
        self.inject(("calibration_status", self.calibration_status()))
        self.draw()
        self.inject_sample(OSError("USB removida"))
        self.draw()
        self.assertFalse(self.bench.calibration_busy)
        self.assertIn("interrompida", dpg.get_value("motor_calibration_status"))

    def test_curve_toggles_are_independent_refit_y_and_restore_recorded_history(self):
        dpg.set_y_scroll("monitor_content", dpg.get_y_scroll_max("monitor_content"))
        self.draw()
        self.draw()
        self.bench.history.clear()
        first = replace(self.first, time_us=30000, motor_time_us=29500,
                        motor_angle_rad=2.0, motor_raw_angle_rad=2.1,
                        motor_i2c_time_us=29800, motor_i2c_angle_rad=1.0,
                        motor_i2c_valid=True, motor_i2c_error=0, motor_i2c_magnet_status=0x20)
        second = replace(first, sequence=3, time_us=35000, motor_time_us=34500,
                         motor_angle_rad=2.2, motor_raw_angle_rad=2.3,
                         motor_i2c_time_us=34800, motor_i2c_angle_rad=1.1)
        self.receive(first)
        self.receive(second)
        filtered_speed = self.speed_between(2.0, 2.2, 29500, 34500)
        i2c_speed = self.speed_between(1.0, 1.1, 29800, 34800)
        self.assertAlmostEqual(dpg.get_value("motor_curve")[1][-1], filtered_speed)
        self.assertAlmostEqual(dpg.get_value("motor_i2c_curve")[1][-1], i2c_speed)
        self.set_curve_visibility("motor", "i2c_curve", False)
        self.draw()
        self.assertFalse(dpg.is_item_shown("motor_i2c_curve"))
        self.assertTrue(dpg.is_item_shown("pendulum_i2c_curve"))
        self.assertGreater(dpg.get_axis_limits("motor_y")[0], i2c_speed + 0.05)
        self.assertEqual(len(self.bench.history), 2)
        self.assertTrue(self.commands_empty())
        self.set_curve_visibility("motor", "i2c_curve", True)
        self.draw()
        self.assertTrue(dpg.is_item_shown("motor_i2c_curve"))
        self.assertAlmostEqual(dpg.get_value("motor_i2c_curve")[1][-1], i2c_speed)
        self.assertLess(dpg.get_axis_limits("motor_y")[0], i2c_speed)

    def test_all_curves_can_be_hidden_and_pause_keeps_points_frozen_when_toggled(self):
        self.bench.history.clear()
        first = replace(self.first, time_us=30000, motor_time_us=29500, motor_angle_rad=2.0,
                        motor_raw_angle_rad=2.1, motor_i2c_time_us=29800,
                        motor_i2c_angle_rad=1.0, motor_i2c_valid=True,
                        motor_i2c_error=0, motor_i2c_magnet_status=0x20)
        second = replace(first, sequence=3, time_us=35000, motor_time_us=34500,
                         motor_angle_rad=2.2, motor_raw_angle_rad=2.3,
                         motor_i2c_time_us=34800, motor_i2c_angle_rad=1.1)
        self.receive(first)
        self.receive(second)
        limits = dpg.get_axis_limits("motor_y")
        before = dpg.get_value("motor_curve")
        self.bench.toggle_pause()
        for suffix in ("raw_curve", "curve", "i2c_curve"):
            self.set_curve_visibility("motor", suffix, False)
        third = replace(second, sequence=4, time_us=40000, motor_time_us=39500,
                        motor_angle_rad=2.6, motor_raw_angle_rad=2.7,
                        motor_i2c_time_us=39800, motor_i2c_angle_rad=1.3)
        self.receive(third)
        self.assert_curve_equal(dpg.get_value("motor_curve"), before)
        self.assertEqual(dpg.get_axis_limits("motor_y"), limits)
        self.set_curve_visibility("motor", "curve", True)
        self.draw()
        self.assert_curve_equal(dpg.get_value("motor_curve"), before)
        self.bench.toggle_pause()
        self.draw()
        self.assertAlmostEqual(dpg.get_value("motor_curve")[1][-1],
                               self.speed_between(2.2, 2.6, 34500, 39500))
        for suffix in ("raw_curve", "curve", "i2c_curve"):
            self.set_curve_visibility("motor", suffix, False)
        limits = dpg.get_axis_limits("motor_y")
        self.draw()
        self.assertEqual(dpg.get_axis_limits("motor_y"), limits)

    def test_enabling_a_curve_refits_manual_y_to_include_its_readings(self):
        self.bench.history.clear()
        first = replace(self.first, time_us=30000, motor_time_us=29500,
                        motor_angle_rad=2.0, motor_raw_angle_rad=2.0,
                        motor_i2c_time_us=29800, motor_i2c_angle_rad=1.0,
                        motor_i2c_valid=True, motor_i2c_error=0,
                        motor_i2c_magnet_status=0x20)
        second = replace(first, sequence=3, time_us=35000, motor_time_us=34500,
                         motor_angle_rad=2.2, motor_i2c_time_us=34800,
                         motor_i2c_angle_rad=1.3)
        self.receive(first)
        self.receive(second)
        i2c_speed = self.speed_between(1.0, 1.3, 29800, 34800)
        self.set_curve_visibility("motor", "i2c_curve", False)
        self.draw()
        dpg.set_value("y_min", 39.0)
        dpg.set_value("y_max", 41.0)
        self.bench.apply_y_range()
        self.draw()
        self.assertFalse(dpg.get_value("motor_auto_y"))
        self.assertAlmostEqual(dpg.get_axis_limits("motor_y")[0], 39.0)
        # Marcar a curva precisa mostrar a leitura guardada e ampliar o eixo
        # manual, sem religar o auto-fit.
        self.set_curve_visibility("motor", "i2c_curve", True)
        self.draw()
        lower, upper = dpg.get_axis_limits("motor_y")
        self.assertLess(lower, i2c_speed)
        self.assertGreater(upper, i2c_speed)
        self.assertAlmostEqual(dpg.get_value("motor_i2c_curve")[1][-1], i2c_speed)
        self.assertFalse(dpg.get_value("motor_auto_y"))
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], 39.0)
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], 41.0)

    def test_enabling_a_curve_while_paused_keeps_the_frozen_window(self):
        self.bench.history.clear()
        first = replace(self.first, time_us=30000, motor_time_us=29500,
                        motor_angle_rad=2.0, motor_i2c_time_us=29800,
                        motor_i2c_angle_rad=1.0, motor_i2c_valid=True,
                        motor_i2c_error=0, motor_i2c_magnet_status=0x20)
        second = replace(first, sequence=3, time_us=35000, motor_time_us=34500,
                         motor_angle_rad=2.1, motor_i2c_time_us=34800,
                         motor_i2c_angle_rad=1.1)
        self.receive(first)
        self.receive(second)
        self.set_curve_visibility("motor", "i2c_curve", False)
        self.draw()
        self.bench.toggle_pause()
        later = replace(second, sequence=4, time_us=40000, motor_time_us=39500,
                        motor_angle_rad=2.2, motor_i2c_time_us=39800,
                        motor_i2c_angle_rad=1.4)
        self.receive(later)
        # A amostra recebida durante a pausa não pode entrar na curva que foi
        # habilitada agora: a janela está congelada no instante da pausa.
        self.set_curve_visibility("motor", "i2c_curve", True)
        times, _speeds = dpg.get_value("motor_i2c_curve")
        self.assertEqual(len(times), 2)
        self.assertAlmostEqual(times[-1], 0.0348)
        self.bench.toggle_pause()
        self.draw()
        self.assertAlmostEqual(dpg.get_value("motor_i2c_curve")[0][-1], 0.0398)

    def test_pause_freezes_all_encoder_curves_and_keeps_consuming_samples(self):
        self.bench.history.clear()
        self.set_curve_visibility("pendulum", "raw_curve", True)
        self.set_curve_visibility("motor", "raw_curve", True)
        point = replace(
            self.first,
            sequence=2,
            time_us=30000,
            pendulum_time_us=29500,
            motor_time_us=29500,
            pendulum_angle_rad=1.1,
            pendulum_raw_angle_rad=1.2,
            motor_angle_rad=2.1,
            motor_raw_angle_rad=2.3,
            pendulum_i2c_time_us=29700,
            pendulum_i2c_angle_rad=1.15,
            pendulum_i2c_valid=True,
            pendulum_i2c_error=0,
            motor_i2c_time_us=29800,
            motor_i2c_angle_rad=2.15,
            motor_i2c_valid=True,
            motor_i2c_error=0,
        )
        later = replace(
            point,
            sequence=3,
            time_us=35000,
            pendulum_time_us=34500,
            motor_time_us=34500,
            pendulum_angle_rad=1.5,
            pendulum_raw_angle_rad=1.4,
            motor_angle_rad=2.5,
            motor_raw_angle_rad=2.5,
            pendulum_i2c_time_us=34700,
            pendulum_i2c_angle_rad=1.4,
            motor_i2c_time_us=34800,
            motor_i2c_angle_rad=2.45,
        )
        self.receive(point)
        self.receive(later)
        self.assertEqual(dpg.get_value("pendulum_curve")[1], [1.1, 1.5])
        self.assertEqual(dpg.get_value("pendulum_raw_curve")[1], [1.2, 1.4])
        self.assertEqual(dpg.get_value("pendulum_i2c_curve")[1], [1.15, 1.4])
        self.assertTrue(math.isnan(dpg.get_value("motor_curve")[1][0]))
        self.assertAlmostEqual(dpg.get_value("motor_curve")[1][-1],
                               self.speed_between(2.1, 2.5, 29500, 34500))
        self.assertTrue(math.isnan(dpg.get_value("motor_raw_curve")[1][0]))
        self.assertAlmostEqual(dpg.get_value("motor_raw_curve")[1][-1],
                               self.speed_between(2.3, 2.5, 29500, 34500))
        self.assertTrue(math.isnan(dpg.get_value("motor_i2c_curve")[1][0]))
        self.assertAlmostEqual(dpg.get_value("motor_i2c_curve")[1][-1],
                               self.speed_between(2.15, 2.45, 29800, 34800))
        for name in ("pendulum", "motor"):
            self.assertNotEqual(dpg.get_item_theme(f"{name}_curve"),
                                dpg.get_item_theme(f"{name}_raw_curve"))
            self.assertNotEqual(dpg.get_item_theme(f"{name}_curve"),
                                dpg.get_item_theme(f"{name}_i2c_curve"))
            self.assertIn("rad", dpg.get_value(f"{name}_i2c_state"))
        before = {
            tag: dpg.get_value(tag)
            for name in ("pendulum", "motor") for tag in (f"{name}_curve", f"{name}_raw_curve", f"{name}_i2c_curve")
        }
        self.bench.toggle_pause()
        final = replace(later, sequence=4, time_us=40000,
                        pendulum_time_us=39500, motor_time_us=39500,
                        pendulum_angle_rad=1.6, pendulum_raw_angle_rad=1.5,
                        motor_angle_rad=2.6, motor_raw_angle_rad=2.7,
                        pendulum_i2c_time_us=39700, pendulum_i2c_angle_rad=1.45,
                        motor_i2c_time_us=39800, motor_i2c_angle_rad=2.55)
        self.receive(final)
        self.assertEqual(list(self.bench.history), [point, later, final])
        self.assertFalse(self.session._samples)
        for tag, data in before.items():
            with self.subTest(curve=tag):
                self.assert_curve_equal(dpg.get_value(tag), data)
        self.bench.toggle_pause()
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_curve")[1][-1], 1.6)
        self.assertEqual(dpg.get_value("pendulum_i2c_curve")[1][-1], 1.45)
        self.assertAlmostEqual(dpg.get_value("motor_curve")[1][-1],
                               self.speed_between(2.5, 2.6, 34500, 39500))
        self.assertAlmostEqual(dpg.get_value("motor_i2c_curve")[1][-1],
                               self.speed_between(2.45, 2.55, 34800, 39800))

    def test_invalid_i2c_breaks_only_the_green_curve(self):
        self.bench.history.clear()
        first = replace(self.first, time_us=30000, motor_time_us=29500,
                        motor_angle_rad=2.0, motor_i2c_time_us=29800,
                        motor_i2c_angle_rad=1.0, motor_i2c_valid=True,
                        motor_i2c_error=0, motor_i2c_magnet_status=0x20)
        second = replace(first, sequence=3, time_us=35000, motor_time_us=34500,
                         motor_angle_rad=2.1, motor_i2c_time_us=34800,
                         motor_i2c_valid=False, motor_i2c_error=264)
        self.receive(first)
        self.receive(second)
        self.assertAlmostEqual(dpg.get_value("motor_curve")[1][-1],
                               self.speed_between(2.0, 2.1, 29500, 34500))
        self.assertTrue(math.isnan(dpg.get_value("motor_i2c_curve")[1][-1]))
        self.assertEqual(dpg.get_value("motor_state"), "Leitura válida")
        self.assertIn("0x108", dpg.get_value("motor_i2c_state"))

    def test_weak_magnet_keeps_green_curve_with_warning_and_adc_valid(self):
        point = replace(self.first, time_us=30000, pendulum_time_us=29000,
                        pendulum_i2c_time_us=29200, pendulum_i2c_angle_rad=1.15,
                        pendulum_i2c_valid=True, pendulum_i2c_error=0, pendulum_i2c_magnet_status=0x33)
        self.receive(point)
        self.assertEqual(dpg.get_value("pendulum_i2c_curve")[1][-1], 1.15)
        self.assertEqual(dpg.get_value("pendulum_state"), "Leitura válida")
        self.assertIn("aviso: ímã fraco", dpg.get_value("pendulum_i2c_state"))
        color = dpg.get_item_configuration("pendulum_i2c_state")["color"][:3]
        self.assertEqual([round(channel * 255) for channel in color],
                         list(bench_theme.WARNING))
        self.receive(replace(point, time_us=40000, read_mode="I2C", pendulum_angle_rad=1.15))
        self.assertIn("Leitura com aviso", dpg.get_value("pendulum_state"))

    def test_both_auto_y_axes_follow_data_and_freeze_on_pause(self):
        self.bench.history.clear()
        self.set_curve_visibility("motor", "raw_curve", True)
        self.draw()
        self.assertTrue(dpg.get_value("pendulum_auto_y"))
        self.assertTrue(dpg.get_value("motor_auto_y"))
        point = replace(self.first, time_us=30000, pendulum_time_us=29500,
                        pendulum_angle_rad=0.4, pendulum_raw_angle_rad=0.4,
                        motor_time_us=29500, motor_angle_rad=2.0,
                        motor_raw_angle_rad=2.1, motor_i2c_time_us=29800,
                        motor_i2c_angle_rad=1.0, motor_i2c_valid=True,
                        motor_i2c_error=0, motor_i2c_magnet_status=0x20)
        later = replace(point, sequence=3, time_us=35000, pendulum_time_us=34500,
                        pendulum_angle_rad=0.9, pendulum_raw_angle_rad=0.9,
                        motor_time_us=34500, motor_angle_rad=2.3,
                        motor_raw_angle_rad=2.5, motor_i2c_time_us=34800,
                        motor_i2c_angle_rad=1.2)
        self.receive(point)
        self.receive(later)
        pendulum_limits = dpg.get_axis_limits("pendulum_y")
        self.assertAlmostEqual(pendulum_limits[0], 0.4, places=5)
        self.assertAlmostEqual(pendulum_limits[1], 0.9, places=5)
        lower, upper = dpg.get_axis_limits("motor_y")
        expected = (self.speed_between(2.0, 2.3, 29500, 34500),
                    self.speed_between(2.1, 2.5, 29500, 34500),
                    self.speed_between(1.0, 1.2, 29800, 34800))
        for speed in expected:
            self.assertLess(lower, speed)
            self.assertGreater(upper, speed)
        self.bench.toggle_pause()
        frozen = (dpg.get_axis_limits("pendulum_y"), dpg.get_axis_limits("motor_y"))
        final = replace(later, sequence=4, time_us=40000, pendulum_time_us=39500,
                        pendulum_angle_rad=-0.6, pendulum_raw_angle_rad=-0.6,
                        motor_time_us=39500, motor_angle_rad=3.0,
                        motor_raw_angle_rad=3.2, motor_i2c_time_us=39800,
                        motor_i2c_angle_rad=1.8)
        self.receive(final)
        self.assertEqual((dpg.get_axis_limits("pendulum_y"), dpg.get_axis_limits("motor_y")), frozen)
        self.bench.toggle_pause()
        self.draw()
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], -0.6, places=5)
        self.assertGreater(dpg.get_axis_limits("motor_y")[1], upper)

    def test_auto_y_ignores_invalid_i2c_and_can_be_disabled_for_manual_zoom(self):
        self.bench.history.clear()
        point = replace(self.first, time_us=30000, motor_time_us=29500,
                        motor_angle_rad=2.0, motor_raw_angle_rad=2.0,
                        motor_i2c_time_us=29800, motor_i2c_angle_rad=5.0,
                        motor_i2c_error=264)
        later = replace(point, sequence=3, time_us=35000, motor_time_us=34500,
                        motor_angle_rad=2.2)
        self.receive(point)
        self.receive(later)
        filtered_speed = self.speed_between(2.0, 2.2, 29500, 34500)
        self.assertTrue(math.isnan(dpg.get_value("motor_i2c_curve")[1][-1]))
        self.assertLess(dpg.get_axis_limits("motor_y")[1], 2 * filtered_speed)
        with patch("pendulum_bench.gui.dpg.is_item_hovered", side_effect=lambda tag: tag == "motor_plot"):
            self.bench.manual_view()
        self.draw()
        self.assertFalse(dpg.get_value("motor_auto_y"))
        self.assertFalse(dpg.get_value("follow"))
        self.assertFalse(dpg.get_item_configuration("motor_y")["auto_fit"])
        self.assertTrue(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        frozen = dpg.get_axis_limits("motor_y")
        self.receive(replace(later, sequence=4, time_us=40000, motor_time_us=39500,
                             motor_angle_rad=2.8))
        self.assertEqual(dpg.get_axis_limits("motor_y"), frozen)

    def test_y_auto_fit_checkboxes_toggle_native_fit(self):
        for name in ("pendulum", "motor"):
            self.assertTrue(dpg.get_value(f"{name}_auto_y"))
            self.assertTrue(dpg.get_item_configuration(f"{name}_y")["auto_fit"])
        dpg.set_value("pendulum_auto_y", False)
        self.bench.change_y_scale()
        self.draw()
        frozen = dpg.get_axis_limits("pendulum_y")
        self.assertFalse(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        self.assertTrue(dpg.get_item_configuration("motor_y")["auto_fit"])
        self.receive(replace(self.first, sequence=2, time_us=30000, pendulum_time_us=29000,
                             pendulum_angle_rad=2.5, pendulum_raw_angle_rad=2.5))
        self.assertEqual(dpg.get_axis_limits("pendulum_y"), frozen)
        dpg.set_value("pendulum_auto_y", True)
        self.bench.change_y_scale()
        self.draw()
        self.assertTrue(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], 1.0, places=5)
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], 2.5, places=5)
        self.receive(replace(self.first, sequence=4, time_us=40000, pendulum_time_us=39000,
                             pendulum_angle_rad=3.0, pendulum_raw_angle_rad=3.0))
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], 3.0, places=5)

    def test_follow_window_and_double_click_restore_suspended_auto_y_only(self):
        self.bench.history.clear()
        self.assertFalse(dpg.is_item_shown("pendulum_raw_curve"))
        self.assertFalse(dpg.is_item_shown("motor_raw_curve"))
        for name in ("pendulum", "motor"):
            self.assertTrue(dpg.get_item_configuration(f"{name}_y")["range_fit"])
        # Cliques simples não têm handler mouse_down ligado a manual_view.
        handler_types = [dpg.get_item_type(item)
                         for item in dpg.get_item_children("bench_handlers", 1) or ()]
        self.assertNotIn("mvAppItemType::mvMouseDownHandler", handler_types)
        point = replace(self.first, time_us=10_000_000, pendulum_time_us=9_999_500,
                        pendulum_angle_rad=0.0, pendulum_raw_angle_rad=0.0,
                        pendulum_i2c_time_us=9_990_000, pendulum_i2c_angle_rad=0.0,
                        pendulum_i2c_valid=True, pendulum_i2c_error=0)
        self.receive(point)
        # Interação manual no gráfico desliga auto_y sem prender limites em axes_to_release.
        with patch("pendulum_bench.gui.dpg.is_item_hovered",
                   side_effect=lambda tag: tag == "pendulum_plot"):
            self.bench.manual_view()
        self.assertNotIn("pendulum_y", self.bench.axes_to_release)
        self.draw()
        self.assertFalse(dpg.get_value("pendulum_auto_y"))
        self.assertFalse(dpg.get_value("follow"))
        self.receive(replace(point, sequence=3, time_us=10_100_000,
                             pendulum_time_us=10_099_500, pendulum_angle_rad=-0.05,
                             pendulum_raw_angle_rad=-0.05, pendulum_i2c_time_us=10_090_000,
                             pendulum_i2c_angle_rad=-0.05))
        # Voltar a seguir o tempo religa o Y automático suspenso pela interação.
        dpg.set_value("follow", True)
        self.bench.change_follow()
        self.draw()
        self.assertTrue(dpg.get_value("pendulum_auto_y"))
        self.assertTrue(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], -0.05, places=5)
        # Alterar a janela também restaura o Y automático suspenso.
        with patch("pendulum_bench.gui.dpg.is_item_hovered",
                   side_effect=lambda tag: tag == "pendulum_plot"):
            self.bench.manual_view()
        self.draw()
        self.assertFalse(dpg.get_value("pendulum_auto_y"))
        dpg.set_value("window_s", 3.0)
        self.bench.change_window()
        self.draw()
        self.assertTrue(dpg.get_value("pendulum_auto_y"))
        self.assertTrue(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        # Duplo clique sobre o gráfico também religa o Y automático.
        with patch("pendulum_bench.gui.dpg.is_item_hovered",
                   side_effect=lambda tag: tag == "pendulum_plot"):
            self.bench.manual_view()
            self.draw()
            self.assertFalse(dpg.get_value("pendulum_auto_y"))
            self.bench.refit_hovered_plot()
        self.draw()
        self.assertTrue(dpg.get_value("pendulum_auto_y"))
        self.assertTrue(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        # Faixa manual explícita em Escala e zoom é preservada ao mudar janela ou Seguir tempo.
        dpg.set_value("y_min", -0.2)
        dpg.set_value("y_max", 0.2)
        self.bench.apply_y_range()
        self.draw()
        dpg.set_value("window_s", 5.0)
        self.bench.change_window()
        self.draw()
        self.assertFalse(dpg.get_value("pendulum_auto_y"))
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], -0.2, places=5)
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], 0.2, places=5)

    def test_toggle_curve_with_numeric_sender_refits_manual_y_and_range_fit_ignores_offscreen_i2c(self):
        self.bench.history.clear()
        dpg.set_value("window_s", 3.0)
        self.bench.change_window()
        # Referência I2C em cache com carimbo anterior ao início da janela [7, 10]
        # não deve puxar o eixo Y automático para fora da faixa visível.
        first = replace(self.first, time_us=7_010_000, pendulum_time_us=7_009_500,
                        pendulum_angle_rad=-0.04, pendulum_raw_angle_rad=-0.04,
                        pendulum_i2c_time_us=6_950_000, pendulum_i2c_angle_rad=1.5,
                        pendulum_i2c_valid=True, pendulum_i2c_error=0)
        second = replace(first, sequence=3, time_us=10_000_000,
                         pendulum_time_us=9_999_500, pendulum_angle_rad=-0.03,
                         pendulum_raw_angle_rad=-0.08, pendulum_i2c_time_us=9_990_000,
                         pendulum_i2c_angle_rad=-0.035)
        self.receive(first)
        self.receive(second)
        lower, upper = dpg.get_axis_limits("pendulum_y")
        self.assertLess(upper, 0.0)
        self.assertAlmostEqual(lower, -0.04, places=5)
        # Com Y manual, marcar Antes usando o ID numérico de sender ainda reajusta Y.
        dpg.set_value("y_min", -0.02)
        dpg.set_value("y_max", 0.01)
        self.bench.apply_y_range()
        self.draw()
        sender_id = dpg.get_alias_id("pendulum_show_raw_curve")
        dpg.set_value("pendulum_show_raw_curve", True)
        self.bench.toggle_curve(sender_id, True, "pendulum_raw_curve")
        self.draw()
        lower, upper = dpg.get_axis_limits("pendulum_y")
        self.assertLess(lower, -0.08)
        self.assertGreater(upper, -0.03)

    def test_curves_keep_only_visible_points_when_history_is_long(self):
        old = replace(self.first, time_us=1000000, motor_time_us=1000000, pendulum_time_us=1000000)
        latest = replace(self.first, time_us=20000000, motor_time_us=20000000, pendulum_time_us=20000000)
        self.bench.history.extend((old, latest))
        self.set_curve_visibility("motor", "raw_curve", True)
        self.receive(replace(latest, sequence=3))
        self.assertEqual(dpg.get_value("motor_curve")[0], [20.0])
        self.assertEqual(dpg.get_value("motor_raw_curve")[0], [20.0])

    def test_tabs_keep_receiving_and_preserve_edits_until_confirmation(self):
        dpg.set_value("bench_tabs", dpg.get_alias_id("config_tab"))
        dpg.set_value("mode", "I2C")
        dpg.set_value("setting_motor_period_us", 7.5)
        self.receive(replace(self.first, sequence=2, time_us=30000, pendulum_time_us=29000, pendulum_angle_rad=1.5))
        self.assertEqual(len(self.bench.history), 2)
        self.assertEqual(dpg.get_value("pendulum_reading"), "1.500 rad")
        self.assertEqual(dpg.get_value("active_mode"),
                         "Leitura: analógica · IIR ordem 1 · motor 20 Hz · haste 10 Hz "
                         "· 12 V · 5/10 ms")
        self.assertAlmostEqual(dpg.get_value("setting_motor_period_us"), 7.5)
        self.bench.apply_settings()
        wanted = replace(BenchSettings(), read_mode="I2C", motor_period_us=7500)
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.inject(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        dpg.set_value("bench_tabs", dpg.get_alias_id("diagnostics_tab"))
        self.receive(
            replace(
                self.first, read_mode="I2C", sequence=3, time_us=40000, pendulum_time_us=39000, pendulum_angle_rad=2.5
            )
        )
        self.assertIn("I2C", dpg.get_value("sample_status"))
        dpg.set_value("bench_tabs", dpg.get_alias_id("monitor_tab"))
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_curve")[1], [2.5])
        self.assertIn("Leitura: I2C · sem filtro", dpg.get_value("active_mode"))

    def test_filter_selection_confirms_automatic_fir_order_and_delay(self):
        dpg.set_value("setting_filter_type", "FIR · Hamming")
        self.bench.change_filter_type()
        # Com FIR a ordem é derivada dos cortes e dos intervalos; o campo fica
        # só de leitura e a dica informa coeficientes e atraso.
        order = dpg.get_value("setting_filter_order")
        self.assertFalse(dpg.get_item_configuration("setting_filter_order")["enabled"])
        self.assertEqual(order, max(minimum_fir_order(20 * 5000 / 1e6),
                                    minimum_fir_order(10 * 10000 / 1e6)))
        self.assertIn(f"ordem {order} ({order + 1} coeficientes)",
                      dpg.get_value("filter_hint"))
        self.assertIn(f"motor {order * 5 / 2:g} ms", dpg.get_value("filter_hint"))
        self.assertIn(f"haste {order * 10 / 2:g} ms", dpg.get_value("filter_hint"))
        # Uma ordem menor que a mínima é recusada pela validação do firmware.
        dpg.set_value("setting_filter_order", 4)
        self.bench.update_filter_hint()
        self.assertIn("não atinge", dpg.get_value("filter_validation"))
        self.bench.apply_settings()
        self.assertTrue(self.commands_empty())
        dpg.set_value("setting_filter_order", order)
        self.bench.apply_settings()
        wanted = replace(BenchSettings(), filter_type=1, filter_order=order)
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.assertIn("IIR ordem 1", dpg.get_value("active_mode"))
        self.inject(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertIn(f"FIR ordem {order}", dpg.get_value("active_mode"))
        self.assertEqual(dpg.get_value("setting_filter_order"), order)
        self.bench.save_settings()
        self.assertEqual(self.next_command(), settings_command(3, "SAVE"))
        self.inject(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.active_settings.filter_order, order)

    def test_no_filter_option_is_accepted_and_reported(self):
        dpg.set_value("setting_filter_type", "Sem filtro")
        self.bench.change_filter_type()
        config = dpg.get_item_configuration("setting_filter_order")
        self.assertEqual((config["min_value"], config["max_value"]), (1, 64))
        self.assertIn("Sem filtro", dpg.get_value("filter_hint"))
        wanted = replace(BenchSettings(), filter_type=2, filter_order=1)
        self.bench.apply_settings()
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.assertIn("IIR ordem 1", dpg.get_value("active_mode"))
        self.inject(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertIn("sem filtro analógico", dpg.get_value("active_mode"))
        with self.assertRaises(ValueError):
            validate_settings(replace(BenchSettings(), filter_type=3))

    def test_filter_order_widget_limits_follow_filter_type(self):
        # IIR do 1º ao 3º grau; FIR sem ordem livre, com o mínimo que atinge os
        # cortes.
        config = dpg.get_item_configuration("setting_filter_order")
        self.assertEqual((config["min_value"], config["max_value"]), (1, 3))
        self.assertTrue(config["enabled"])
        self.assertIn("1ª a 3ª ordem", dpg.get_value("filter_hint"))
        dpg.set_value("setting_filter_type", "FIR · Hamming")
        self.bench.change_filter_type()
        config = dpg.get_item_configuration("setting_filter_order")
        self.assertEqual((config["min_value"], config["max_value"]), (2, 64))
        self.assertFalse(config["enabled"])
        self.assertGreaterEqual(dpg.get_value("setting_filter_order"), 2)
        dpg.set_value("setting_filter_type", "IIR · Butterworth")
        self.bench.change_filter_type()
        config = dpg.get_item_configuration("setting_filter_order")
        self.assertEqual((config["min_value"], config["max_value"]), (1, 3))
        self.assertEqual(dpg.get_value("setting_filter_order"), 1)

    def test_legacy_iir_order_from_the_board_is_shown_without_clamping(self):
        # Uma placa com ordem acima de 3 continua sendo mostrada como está:
        # o formulário não pode mentir sobre o que a placa executa. Reenviar
        # essa ordem, porém, é recusado pela validação atual.
        legacy = replace(BenchSettings(), filter_order=10)
        self.bench.write_settings_form(legacy)
        self.assertEqual(dpg.get_value("setting_filter_order"), 10)
        self.bench.apply_settings()
        self.assertTrue(self.commands_empty())
        self.assertIn("Ajustes inválidos", dpg.get_value("command_status"))

    def test_form_converts_readable_units_without_changing_protocol_precision(self):
        wanted = replace(
            BenchSettings(),
            motor_period_us=7501,
            pendulum_period_us=12002,
            motor_min_mv=331,
            motor_max_mv=2969,
            motor_zero_mdeg=12345,
            pendulum_zero_mdeg=359999,
            motor_reverse=1,
            i2c_hz=123456,
            adc_vref_mv=1099,
            motor_supply_mv=23751,
        )
        self.bench.write_settings_form(wanted)
        self.assertAlmostEqual(dpg.get_value("setting_motor_min_mv"), 0.331, places=6)
        self.assertAlmostEqual(dpg.get_value("setting_motor_zero_mdeg"), 12.345, places=5)
        self.assertAlmostEqual(dpg.get_value("setting_motor_supply_mv"), 23.751, places=5)
        self.assertEqual(self.bench.read_settings_form(), wanted)
        dpg.set_value("setting_motor_zero_mdeg", math.nan)
        self.bench.apply_settings()
        self.assertTrue(self.commands_empty())
        self.assertIn("valor finito", dpg.get_value("command_status"))

    def test_distinct_cutoffs_are_confirmed_saved_and_restored_separately(self):
        dpg.set_value("setting_motor_filter_cutoff_hz", 80)
        dpg.set_value("setting_pendulum_filter_cutoff_hz", 12)
        self.bench.update_filter_hint()
        self.assertIn("válido", dpg.get_value("filter_validation"))
        wanted = replace(BenchSettings(), motor_filter_cutoff_hz=80, pendulum_filter_cutoff_hz=12)
        self.bench.apply_settings()
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.assertIn("motor 20 Hz", dpg.get_value("active_mode"))
        self.inject(("reply", parse_settings_reply(f"A,6,SET,2,OK,{settings_values(wanted)}")))
        self.draw()
        self.assertIn("motor 80 Hz · haste 12 Hz", dpg.get_value("active_mode"))
        self.bench.save_settings()
        self.assertEqual(self.next_command(), settings_command(3, "SAVE"))
        self.inject(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        dpg.set_value("setting_motor_filter_cutoff_hz", 10)
        dpg.set_value("setting_pendulum_filter_cutoff_hz", 50)
        self.bench.get_settings()
        self.assertEqual(self.next_command(), settings_command(4, "GET"))
        self.inject(("reply", SettingsReply("GET", 4, "OK", wanted)))
        self.draw()
        self.assertEqual(dpg.get_value("setting_motor_filter_cutoff_hz"), 80)
        self.assertEqual(dpg.get_value("setting_pendulum_filter_cutoff_hz"), 12)
        dpg.set_value("setting_pendulum_filter_cutoff_hz", 50)
        self.bench.update_filter_hint()
        self.assertIn("haste", dpg.get_value("filter_validation"))
        self.bench.apply_settings()
        self.assertTrue(self.commands_empty())

    def test_supply_voltage_is_applied_confirmed_saved_and_reloaded(self):
        self.assertEqual(dpg.get_value("setting_motor_supply_mv"), 12)
        dpg.set_value("setting_motor_supply_mv", 24)
        self.bench.apply_settings()
        wanted = replace(BenchSettings(), motor_supply_mv=24000)
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.assertEqual(self.bench.active_settings.motor_supply_mv, 12000)
        self.assertIn("12 V", dpg.get_value("active_mode"))
        reply = parse_settings_reply(f"A,6,SET,2,OK,{settings_values(wanted)}")
        self.inject(("reply", reply))
        self.draw()
        self.assertEqual(self.bench.active_settings.motor_supply_mv, 24000)
        self.assertIn("24 V", dpg.get_value("active_mode"))
        self.bench.save_settings()
        self.assertEqual(self.next_command(), settings_command(3, "SAVE"))
        self.inject(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        dpg.set_value("setting_motor_supply_mv", 12)
        self.bench.get_settings()
        self.assertEqual(self.next_command(), settings_command(4, "GET"))
        self.inject(("reply", SettingsReply("GET", 4, "OK", wanted)))
        self.draw()
        self.assertEqual(dpg.get_value("setting_motor_supply_mv"), 24)

    def test_monitor_shows_short_failure_and_diagnostics_keeps_registers(self):
        self.confirm_settings(replace(BenchSettings(), read_mode="I2C"), True)
        self.receive(replace(self.first, read_mode="I2C", pendulum_valid=False, pendulum_error=264))
        self.inject(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,I2C,MAGNET,264,0,16")))
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_reading"), "— rad")
        self.assertEqual(dpg.get_value("pendulum_state"), "Ímã não detectado")
        self.assertEqual(dpg.get_value("motor_reading"), "2.000 rad")
        self.assertIn("erro 0x108", dpg.get_value("pendulum_diagnostic"))
        self.assertIn("STATUS=0x10", dpg.get_value("pendulum_diagnostic"))
        self.bench.last_diagnostic_s = time.monotonic() - 4
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_state"), "Leitura inválida · veja Diagnóstico")
        self.assertIn("aguardando", dpg.get_value("pendulum_diagnostic"))

    def test_scales_zoom_and_follow_can_be_changed_without_new_telemetry(self):
        # Por padrão os dois gráficos usam auto-fit no Y, não a escala fixa ±π.
        self.assertTrue(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        self.assertTrue(dpg.get_item_configuration("motor_y")["auto_fit"])
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], 0.5, places=5)
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], 1.5, places=5)
        dpg.set_value("y_min", -1)
        dpg.set_value("y_max", 1)
        self.bench.apply_y_range()
        self.draw()
        limits = dpg.get_axis_limits("pendulum_y")
        self.assertAlmostEqual(limits[0], -1)
        self.assertAlmostEqual(limits[1], 1)
        self.assertFalse(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        self.assertFalse(dpg.get_item_configuration("motor_y")["auto_fit"])
        self.assertFalse(dpg.get_value("pendulum_auto_y"))
        self.assertFalse(dpg.get_value("motor_auto_y"))
        self.bench.zoom(None, None, 0.5)
        self.draw()
        self.assertFalse(dpg.get_value("follow"))
        zoomed = dpg.get_axis_limits("pendulum_y")
        self.assertAlmostEqual(zoomed[1] - zoomed[0], 1)
        self.assertFalse(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        self.bench.reset_view()
        self.draw()
        self.assertTrue(dpg.get_value("follow"))
        self.assertTrue(dpg.get_item_configuration("pendulum_y")["auto_fit"])
        self.assertTrue(dpg.get_item_configuration("motor_y")["auto_fit"])
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], 0.5, places=5)
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], 1.5, places=5)
        dpg.set_value("window_s", 20)
        self.bench.change_window()
        self.draw()
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_x")[1], 20)

    def test_pendulum_plot_has_degrees_y_axis_mirroring_radians(self):
        self.assertTrue(dpg.does_item_exist("pendulum_deg_y"))
        self.assertFalse(dpg.does_item_exist("motor_deg_y"))
        self.assertEqual(dpg.get_item_configuration("pendulum_deg_y")["label"], "Ângulo (°)")
        self.assertEqual(dpg.get_item_parent("pendulum_deg_y"), "pendulum_plot")
        # A escala manual em rad espelha no eixo em graus (com atraso de quadros).
        dpg.set_value("y_min", -1)
        dpg.set_value("y_max", 1)
        self.bench.apply_y_range()
        self.draw()
        self.draw()
        limits = dpg.get_axis_limits("pendulum_deg_y")
        self.assertAlmostEqual(limits[0], -math.degrees(1), places=4)
        self.assertAlmostEqual(limits[1], math.degrees(1), places=4)
        # Com auto-fit, o eixo em graus acompanha o eixo em rad.
        self.bench.reset_view()
        self.draw()
        self.receive(replace(self.first, sequence=2, time_us=30000, pendulum_time_us=29000,
                             pendulum_angle_rad=0.5, pendulum_raw_angle_rad=0.5))
        self.draw()
        self.draw()
        radians = dpg.get_axis_limits("pendulum_y")
        degrees = dpg.get_axis_limits("pendulum_deg_y")
        self.assertAlmostEqual(math.radians(degrees[0]), radians[0], delta=1e-3)
        self.assertAlmostEqual(math.radians(degrees[1]), radians[1], delta=1e-3)

    def test_set_applies_whole_snapshot_and_requires_matching_confirmation(self):
        dpg.set_value("mode", "I2C")
        dpg.set_value("setting_motor_period_us", 8)
        dpg.set_value("setting_motor_min_mv", 0.1)
        self.receive(replace(self.first, sequence=2, time_us=20000))
        self.assertEqual(dpg.get_value("mode"), "I2C")
        wanted = replace(BenchSettings(), read_mode="I2C", motor_period_us=8000, motor_min_mv=100)
        self.bench.apply_settings()
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.assertFalse(dpg.get_item_configuration("apply_settings")["enabled"])
        self.inject(("reply", SettingsReply("SET", 99, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.request_action, "SET")
        self.inject(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertIsNone(self.bench.request_action)
        self.assertEqual(self.bench.active_settings, wanted)
        self.assertIn("confirmados", dpg.get_value("command_status"))
        self.assertEqual(len(self.bench.history), 0)

    def test_timeout_busy_and_disconnect_keep_confirmed_settings(self):
        dpg.set_value("mode", "I2C")
        self.bench.apply_settings()
        self.next_command()
        self.session._state = replace(self.session.state, pending_request=replace(
            self.session.state.pending_request, deadline_s=0))
        self.draw()
        self.assertIn("Sem confirmação", dpg.get_value("command_status"))
        self.assertEqual(self.bench.active_settings, BenchSettings())
        self.bench.apply_settings()
        self.next_command()
        self.inject(("reply", SettingsReply("SET", 3, "BUSY")))
        self.draw()
        self.assertIn("ocupada", dpg.get_value("command_status"))
        self.inject_sample(OSError("USB removida"))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("apply_settings")["enabled"])
        self.assertIn("USB removida", dpg.get_value("command_status"))

    def test_set_confirmation_timeout_covers_output_configuration_and_i2c_reads(self):
        dpg.set_value("mode", "I2C")
        dpg.set_value("setting_i2c_timeout_ms", 1000)
        now_s = time.monotonic()
        self.bench.apply_settings()
        pending = self.session.state.pending_request
        self.assertIsNotNone(pending)
        self.assertGreaterEqual(pending.deadline_s, now_s + 11)

    def test_invalid_calibration_is_not_sent_and_save_applies_before_writing(self):
        dpg.set_value("setting_motor_min_mv", 3.3)
        self.bench.apply_settings()
        self.assertTrue(self.commands_empty())
        self.assertIn("inválidos", dpg.get_value("command_status"))
        dpg.set_value("setting_motor_min_mv", 0.1)
        wanted = replace(BenchSettings(), motor_min_mv=100)
        self.bench.save_settings()
        # Salvar aplica o formulário e só grava depois da confirmação.
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        self.inject(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertEqual(self.next_command(), settings_command(3, "SAVE"))
        self.inject(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.active_settings, wanted)
        self.assertIn("gravados", dpg.get_value("command_status"))

    def test_saving_measured_kv_applies_the_form_and_reload_keeps_it(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor", MotorResult(10000, 9, 50, 0, 7, 0, 0, 0, 0, 0)))
        self.draw()
        self.inject(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 138230, 103630)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_kv_milli"), 138.23, places=2)
        self.assertIn("KV", dpg.get_value("motor_parameters_hint"))
        saved = replace(BenchSettings(), motor_pole_pairs=7, motor_resistance_mohm=11278,
                        motor_inductance_d_uh=1739, motor_inductance_q_uh=1162,
                        motor_kv_milli=138230, torque_constant_unm_a=103630)
        self.bench.save_settings()
        self.assertEqual(self.next_command(), settings_command(2, "SET", saved))
        self.inject(("reply", SettingsReply("SET", 2, "OK", saved)))
        self.draw()
        self.assertEqual(self.next_command(), settings_command(3, "SAVE"))
        self.inject(("reply", SettingsReply("SAVE", 3, "OK", saved)))
        self.draw()
        self.assertIn("gravados", dpg.get_value("command_status"))
        self.inject(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 138230, 103630)))
        self.draw()
        self.assertIn("já estão", dpg.get_value("motor_parameters_hint"))
        # Recarregar da placa devolve o KV gravado.
        self.bench.get_settings()
        self.assertEqual(self.next_command(), settings_command(4, "GET"))
        self.inject(("reply", SettingsReply("GET", 4, "OK", saved)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_kv_milli"), 138.23, places=2)
        self.assertEqual(dpg.get_value("command_status"), "Ajustes lidos da placa.")

    def test_reload_reports_discarded_unapplied_changes(self):
        dpg.set_value("setting_motor_kv_milli", 120.0)
        self.bench.get_settings()
        self.next_command()
        self.inject(("reply", SettingsReply("GET", 2, "OK", BenchSettings())))
        self.draw()
        self.assertIn("descartadas", dpg.get_value("command_status"))
        self.assertEqual(dpg.get_value("setting_motor_kv_milli"), 0)

    def test_disabled_telemetry_still_accepts_settings_and_can_be_resumed(self):
        disabled = replace(BenchSettings(), telemetry_enabled=0)
        dpg.set_value("setting_telemetry_enabled", False)
        self.bench.apply_settings()
        self.next_command()
        self.inject(("reply", SettingsReply("SET", 2, "OK", disabled)))
        self.draw()
        self.assertIn("desativada", dpg.get_value("sample_status"))
        self.assertTrue(dpg.get_item_configuration("apply_settings")["enabled"])
        dpg.set_value("setting_telemetry_enabled", True)
        self.bench.apply_settings()
        self.assertEqual(self.next_command(), settings_command(3, "SET", BenchSettings()))

    def test_save_error_preserves_active_settings_and_allows_retry(self):
        self.bench.save_settings()
        self.next_command()
        self.inject(("reply", SettingsReply("SAVE", 2, "ERROR")))
        self.draw()
        self.assertEqual(self.bench.active_settings, BenchSettings())
        self.assertIn("rejeitou", dpg.get_value("command_status"))
        self.assertTrue(dpg.get_item_configuration("save_settings")["enabled"])

    def test_board_snapshot_replaces_defaults_but_periodic_status_preserves_edits(self):
        saved = replace(BenchSettings(), read_mode="I2C", motor_zero_mdeg=12500)
        self.inject(("reply", SettingsReply("STATUS", None, "OK", saved)))
        self.draw()
        self.assertEqual(dpg.get_value("mode"), "I2C")
        self.assertAlmostEqual(dpg.get_value("setting_motor_zero_mdeg"), 12.5)
        dpg.set_value("setting_motor_zero_mdeg", 13)
        self.inject(("reply", SettingsReply("STATUS", None, "OK", saved)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_zero_mdeg"), 13)
        self.assertTrue(self.commands_empty())

    def test_port_list_only_allows_connecting_compatible_firmware(self):
        self.bench.connected = False
        self.bench.show_ports([PortResult("COM4", "ESP32", "firmware"), PortResult("COM5", "Other", "empty")])
        groups = dpg.get_item_children("ports", 1)
        first_children = dpg.get_item_children(groups[0], 1)
        self.assertEqual(len(first_children), 2)
        self.assertEqual(len(dpg.get_item_children(groups[1], 1)), 1)
        button = first_children[1]
        callback = dpg.get_item_callback(button)
        callback(button, None, dpg.get_item_user_data(button))
        self.assertEqual(self.session._port, "COM4")

    def test_confirmation_while_paused_keeps_display_frozen_until_resume(self):
        before = dpg.get_value("pendulum_curve")
        self.bench.toggle_pause()
        dpg.set_value("mode", "I2C")
        self.bench.apply_settings()
        self.next_command()
        self.inject(("reply", SettingsReply("SET", 2, "OK", replace(BenchSettings(), read_mode="I2C"))))
        self.draw()
        self.receive(
            replace(self.first, read_mode="I2C", time_us=30000, pendulum_time_us=29500, pendulum_angle_rad=2.0)
        )
        self.assertEqual(dpg.get_value("pendulum_curve"), before)
        self.bench.toggle_pause()
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_curve")[1], [2.0])


    def test_twin_status_text_does_not_shift_layout(self):
        dpg.set_value("bench_tabs", "monitor_tab")
        self.draw()
        boxes = ("twin_status_box", "sensor_summary")
        watched = ("twin_notice", "pause", "pendulum_plot", "monitor_notice")
        heights = {tag: dpg.get_item_rect_size(tag)[1] for tag in boxes}
        positions = {tag: dpg.get_item_rect_min(tag)[1] for tag in watched}
        self.assertTrue(all(height > 0 for height in heights.values()), heights)
        for lines in (3, 6, 9):
            text = "\n".join(["linha de status com largura variavel " * 3] * lines)
            if lines == 9:
                text += "\nNota: telemetria antiga ou conexão encerrada"
            dpg.set_value(self.bench.twin_panel.view.status_tag, text)
            self.draw()
            self.assertEqual({tag: dpg.get_item_rect_size(tag)[1] for tag in boxes},
                             heights, lines)
            self.assertEqual({tag: dpg.get_item_rect_min(tag)[1] for tag in watched},
                             positions, lines)

    def test_live_layout_fits_and_prioritizes_the_pendulum_plot(self):
        sizes = (
            (1920, 1080, 640),
            (1366, 768, 750),
            (1366, 700, 750),
            (1280, 800, 650),
            (900, 650, 500),
        )
        dpg.set_value("bench_tabs", "monitor_tab")
        try:
            for width, height, min_plot_width in sizes:
                with self.subTest(size=(width, height)):
                    dpg.set_viewport_width(width)
                    dpg.set_viewport_height(height)
                    for _ in range(4):
                        self.draw()

                    self.assertTrue(dpg.get_item_configuration("monitor_main")["horizontal"])
                    self.assertEqual(dpg.get_item_configuration("monitor_plot_pair")["horizontal"],
                                     width >= 1500)
                    for tag in ("monitor_content", "monitor_twin_column", "monitor_plot_column",
                                "twin_status_box"):
                        self.assertEqual(dpg.get_x_scroll_max(tag), 0, tag)
                        self.assertEqual(dpg.get_y_scroll_max(tag), 0, tag)
                    for tag in ("stop_motor", "pendulum_reading", "motor_reading", "twin_notice",
                                "pause", "pendulum_plot", "motor_plot", "plot_options",
                                "sensor_summary"):
                        self.assertTrue(dpg.is_item_visible(tag), tag)
                        left, top = dpg.get_item_rect_min(tag)
                        item_width, item_height = dpg.get_item_rect_size(tag)
                        self.assertLessEqual(left + item_width, width + 1, tag)
                        self.assertLessEqual(top + item_height, height + 1, tag)

                    content = dpg.get_item_state("monitor_content")
                    column = dpg.get_item_state("monitor_plot_column")
                    twin = dpg.get_item_state("monitor_twin_column")
                    twin_right = twin["pos"][0] + twin["rect_size"][0]
                    column_right = column["pos"][0] + column["rect_size"][0]
                    content_right = content["pos"][0] + content["rect_size"][0]
                    self.assertEqual(column["pos"][0], twin_right + 8)
                    self.assertLessEqual(content_right - column_right, 2)
                    pendulum_width, pendulum_height = dpg.get_item_rect_size("pendulum_plot")
                    motor_width, motor_height = dpg.get_item_rect_size("motor_plot")
                    self.assertGreaterEqual(min(pendulum_width, motor_width), min_plot_width)
                    self.assertGreater(pendulum_width * pendulum_height, motor_width * motor_height)
                    motor_right = dpg.get_item_rect_min("motor_plot")[0] + motor_width
                    self.assertGreaterEqual(column_right - motor_right, 12)

                    if (width, height) == (1366, 768):
                        dpg.set_value("plot_options", True)
                        for _ in range(4):
                            self.draw()
                        self.assertEqual(dpg.get_x_scroll_max("monitor_plot_column"), 0)
                        self.assertEqual(dpg.get_y_scroll_max("monitor_plot_column"), 0)
                        for tag in ("y_min", "y_max", "pendulum_auto_y", "motor_auto_y"):
                            self.assertTrue(dpg.is_item_visible(tag), tag)
                        dpg.set_value("plot_options", False)
        finally:
            dpg.set_value("plot_options", False)
            dpg.set_viewport_width(1180)
            dpg.set_viewport_height(880)
            self.draw()

    def test_long_sensor_warnings_wrap_inside_the_twin_column(self):
        dpg.set_value("bench_tabs", "monitor_tab")
        for name in ("pendulum", "motor"):
            dpg.set_value(f"{name}_state",
                          "Leitura com aviso · campo magnético fora da faixa")
            dpg.set_value(f"{name}_i2c_state",
                          "I2C: 1.234 rad · aviso: campo magnético fora da faixa")
            dpg.set_value(f"{name}_age", "idade 1234.5 ms")
        self.draw()
        self.assertEqual(dpg.get_x_scroll_max("monitor_twin_column"), 0)
        self.assertEqual(dpg.get_x_scroll_max("monitor_content"), 0)

    def test_motor_dial_panel_fits_without_internal_scroll(self):
        try:
            dpg.set_viewport_width(1366)
            dpg.set_viewport_height(700)
            dpg.set_value("bench_tabs", "config_tab")
            dpg.set_value("config_sensors_section", False)
            dpg.set_value("motor_section", True)
            for _ in range(4):
                self.draw()
            self.assertEqual(dpg.get_y_scroll_max("motor_dial_panel"), 0)
            self.assertEqual(dpg.get_y_scroll_max("config_content"), 0)
            self.assertFalse(dpg.get_item_configuration("motor_dial_hint")["show"])
        finally:
            dpg.set_value("config_sensors_section", True)
            dpg.set_value("motor_section", False)
            dpg.set_viewport_width(1180)
            dpg.set_viewport_height(880)
            self.draw()

    def test_twin_replay_controls_fit_without_horizontal_scroll(self):
        """Reprodução cabe na coluna do gêmeo, sem rolagem lateral."""
        try:
            dpg.set_viewport_width(1366)
            dpg.set_viewport_height(700)
            dpg.set_value("bench_tabs", "monitor_tab")
            dpg.set_value("twin_mode", MODE_REPLAY)
            self.bench.twin_panel.change_mode()
            for _ in range(3):
                self.draw()
            self.assertEqual(dpg.get_x_scroll_max("monitor_twin_column"), 0)
            self.assertEqual(dpg.get_x_scroll_max("twin_status_box"), 0)
        finally:
            dpg.set_value("twin_mode", MODE_LIVE)
            self.bench.twin_panel.change_mode()
            dpg.set_viewport_width(1180)
            dpg.set_viewport_height(880)
            self.draw()

    def test_calibration_reflects_reduced_on_both_encoders(self):
        for tag, label in (
            ("motor_adc_column", "Motor · REDUCED (10–90% VCC)"),
            ("pendulum_adc_column", "Haste · REDUCED (10–90% VCC)"),
        ):
            self.assertEqual(dpg.get_item_configuration(tag)["label"], label)
        self.assertFalse(dpg.does_item_exist("calibration_warning"))

    def assert_texts_fit_viewport(self, width, height):
        """Nenhum mvText pode passar da borda do container que o envolve."""
        dpg.set_viewport_width(width)
        dpg.set_viewport_height(height)
        for tab in ("monitor_tab", "config_tab", "diagnostics_tab"):
            dpg.set_value("bench_tabs", tab)
            for item in dpg.get_all_items():
                if dpg.get_item_type(item) == "mvAppItemType::mvCollapsingHeader":
                    dpg.set_value(item, True)
            self.draw()
            overflowing = []
            for item in dpg.get_all_items():
                if dpg.get_item_type(item) != "mvAppItemType::mvText":
                    continue
                if not dpg.is_item_visible(item):
                    continue
                state = dpg.get_item_state(item)
                position, size = state.get("rect_min"), state.get("rect_size")
                if not position or not size or size[0] <= 1:
                    continue
                parent = dpg.get_item_parent(item)
                while parent is not None and dpg.get_item_type(parent) not in (
                        "mvAppItemType::mvChildWindow", "mvAppItemType::mvWindow"):
                    parent = dpg.get_item_parent(parent)
                if parent is None:
                    continue
                parent_state = dpg.get_item_state(parent)
                parent_position = parent_state.get("rect_min")
                parent_size = parent_state.get("rect_size")
                if not parent_position or not parent_size or parent_size[0] <= 1:
                    continue
                right = parent_position[0] + parent_size[0]
                if position[0] + size[0] > right + 1:
                    overflowing.append((tab, item, position, size, right))
            self.assertEqual(overflowing, [], tab)

    def test_text_wraps_fit_viewport_without_clipping(self):
        try:
            for width, height in ((1920, 1080), (900, 650)):
                with self.subTest(size=(width, height)):
                    self.assert_texts_fit_viewport(width, height)
        finally:
            dpg.set_viewport_width(1180)
            dpg.set_viewport_height(880)
            dpg.set_value("bench_tabs", "monitor_tab")
            self.draw()

    def test_disabled_actions_show_the_missing_condition(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        # Sem Kt o comando manual explica o que falta; Armar explica o alinhamento.
        self.assertIn("Kt", dpg.get_value("motion_input_hint"))
        self.assertIn("Identificar polos", dpg.get_value("arm_hint"))
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        # Motor energizado: Aplicar/Salvar dizem por que estão desabilitados.
        self.inject(("motor_drive", MotorDriveDiagnostic(10000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.assertIn("Desarme o motor", dpg.get_value("toolbar_hint"))
        self.assertIn("Motor energizado", dpg.get_value("arm_hint"))
        self.assertFalse(dpg.get_item_configuration("apply_settings")["enabled"])

    def test_manual_calibration_requires_motor_off(self):
        self.inject(("control", ControlStatus(10000, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(10000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.assertTrue(self.bench.motor_powered)
        self.assertFalse(dpg.get_item_configuration("pendulum_calibrate")["enabled"])
        self.bench.start_calibration(None, None, "pendulum")
        self.assertFalse(self.bench.calibration_busy)
        self.assertIn("Desarme o motor", dpg.get_value("pendulum_calibration_status"))
        self.assertTrue(self.commands_empty())

    def test_board_reset_clears_lqr_calibration_display(self):
        self.inject(("calibration", LqrCalibrationUpdate(True, "validate", 0.42, "Validando ganhos...")))
        self.draw()
        self.assertTrue(self.bench.lqr_calibrating)
        self.assertFalse(dpg.get_item_configuration("setting_lqr_angle_gain_micro")["enabled"])
        self.receive(replace(self.first, sequence=2, time_us=1000,
                             pendulum_time_us=900, motor_time_us=950))
        self.assertFalse(self.bench.lqr_calibrating)
        self.assertTrue(dpg.get_item_configuration("setting_lqr_angle_gain_micro")["enabled"])
        self.assertEqual(dpg.get_value("lqr_calibration_progress"), 0)
        self.assertIn("Placa reiniciada", dpg.get_value("lqr_calibration_status"))

    def test_lqr_calibration_end_reaches_the_command_status(self):
        self.inject(("calibration", LqrCalibrationUpdate(
            True, "wheel", 0.22, "0/2 · Medindo a roda; mantenha a haste no batente.")))
        self.draw()
        self.assertTrue(self.bench.lqr_calibrating)
        self.inject(("calibration", LqrCalibrationUpdate(
            False, "error", 0.0,
            "Calibração não concluída. A haste não foi apoiada nos batentes. "
            "Motor desarmado; confira os ajustes ativos.")))
        self.draw()
        self.assertFalse(self.bench.lqr_calibrating)
        # O motivo fica visível na aba 1, não só no painel da aba 2.
        self.assertIn("não foi apoiada nos batentes", dpg.get_value("command_status"))
        self.assertIn("não foi apoiada nos batentes", dpg.get_value("lqr_calibration_status"))

    def test_disconnect_clears_lqr_calibration_display(self):
        self.inject(("calibration", LqrCalibrationUpdate(True, "validate", 0.42, "Validando ganhos...")))
        self.draw()
        self.assertTrue(self.bench.lqr_calibrating)
        self.inject_sample(OSError("USB removida"))
        self.draw()
        self.assertFalse(self.bench.lqr_calibrating)
        self.assertEqual(dpg.get_value("lqr_calibration_progress"), 0)
        self.assertIn("Conexão encerrada", dpg.get_value("lqr_calibration_status"))
        self.assertTrue(dpg.get_item_configuration("setting_lqr_angle_gain_micro")["enabled"])

    def test_link_error_text_removes_exception_type(self):
        self.assertEqual(link_error_text("OSError: USB removida"), "USB removida")
        self.assertEqual(link_error_text("serial.SerialException: porta ocupada"), "porta ocupada")
        self.assertEqual(link_error_text("sem tipo de exceção"), "sem tipo de exceção")
        self.assertEqual(link_error_text(None), "erro desconhecido")

    def test_presentation_drops_are_visible_in_diagnostics(self):
        for index in range(257):
            self.session._publish_sample(self.first, StreamStatsSnapshot(index + 1, 0, 0), time.monotonic())
        self.draw()
        self.assertEqual(self.session.state.dropped_samples, 1)
        self.assertIn("Descartes da apresentação: 1", dpg.get_value("dropped_samples"))

    def test_clear_history_while_paused_empties_all_curves(self):
        point = replace(self.first, time_us=30000, pendulum_time_us=29000,
                        pendulum_i2c_time_us=29500, pendulum_i2c_angle_rad=1.1,
                        pendulum_i2c_valid=True, pendulum_i2c_error=0,
                        pendulum_i2c_magnet_status=0x20)
        self.set_curve_visibility("pendulum", "raw_curve", True)
        self.receive(point)
        for tag in ("pendulum_curve", "pendulum_raw_curve", "pendulum_i2c_curve"):
            self.assertTrue(dpg.get_value(tag)[0], tag)
        self.bench.toggle_pause()
        self.bench.clear_history()
        self.draw()
        for tag in ("pendulum_curve", "pendulum_raw_curve", "pendulum_i2c_curve"):
            self.assertEqual(dpg.get_value(tag), [[], []], tag)
        self.bench.toggle_pause()

    def test_sample_age_appears_only_when_the_reading_is_stale(self):
        # Com a amostra atual, a idade não ocupa a tela; ela aparece com o atraso.
        self.assertEqual(dpg.get_value("pendulum_age"), "")
        self.assertFalse(dpg.get_item_configuration("pendulum_age")["show"])
        self.receive(replace(self.first, sequence=2, time_us=100000,
                             pendulum_time_us=60000, motor_time_us=61000))
        self.assertIn("40.0 ms", dpg.get_value("pendulum_age"))
        self.assertTrue(dpg.get_item_configuration("pendulum_age")["show"])

    def test_reconnect_after_link_error_restarts_the_session(self):
        loop = serial.serial_for_url("loop://", timeout=0.02)
        self.addCleanup(loop.close)
        attempts = []

        class ErrorConnection:
            is_open = True

            @property
            def in_waiting(self):
                return 0

            def write(self, packet):
                return len(packet)

            def read(self, _size):
                raise OSError("USB removida")

            def close(self):
                return None

        def fail_connection(port, baud):
            attempts.append(port)
            return ErrorConnection()

        def good_connection(port, baud):
            attempts.append(port)
            return loop

        self.session._port = "COM9"  # noqa: SLF001 - cenário sem descoberta real
        self.session._scan = lambda *_args, **_kwargs: [PortResult("COM9", "ESP32", "firmware")]
        self.session._open_connection = fail_connection
        self.session.start()
        try:
            deadline = time.monotonic() + 3
            while self.session.state.connection != "disconnected" and time.monotonic() < deadline:
                self.draw()
            self.assertEqual(self.session.state.connection, "disconnected")
            self.draw()
            self.assertTrue(dpg.get_item_configuration("reconnect")["enabled"])
            message = dpg.get_value("connection_status")
            self.assertIn("Conexão encerrada: USB removida.", message)
            self.assertIn("Use Reconectar", message)
            self.assertNotIn("OSError", message)
            self.session._open_connection = good_connection
            self.assertTrue(self.bench.reconnect())
            deadline = time.monotonic() + 3
            while self.session.state.connection != "connected" and time.monotonic() < deadline:
                self.draw()
            self.assertEqual(self.session.state.connection, "connected")
            self.draw()
            self.assertIn("Conectado", dpg.get_value("connection_status"))
            self.assertIn("COM9", attempts)
        finally:
            self.session.close()

    # ---- Ponte local do agente (mesmo contexto DPG desta janela) --------------
    def start_agent(self):
        self.bridge = self.bench.start_agent_bridge(0)
        self.assertIsNotNone(self.bridge)
        self.port = self.bridge.port
        self.addCleanup(self.bench.close_agent_bridge)

    def agent_call(self, method, params=None):
        """Chama a ponte em outro thread enquanto este laço drena na thread da GUI."""
        outcome = {}

        def worker():
            try:
                outcome["result"] = bridge_call("127.0.0.1", self.port, method, params)
            except BaseException as error:  # noqa: BLE001 - o teste decide o que esperar
                outcome["error"] = error

        thread = threading.Thread(target=worker, daemon=True)
        thread.start()
        deadline = time.monotonic() + 5
        while thread.is_alive() and time.monotonic() < deadline:
            self.draw()
        thread.join(timeout=1)
        self.assertFalse(thread.is_alive(), "a ponte não respondeu dentro do prazo")
        if "error" in outcome:
            raise outcome["error"]
        return outcome["result"]

    def agent_error(self, method, params=None):
        with self.assertRaises(AgentError) as raised:
            self.agent_call(method, params)
        return str(raised.exception)

    def test_agent_ping_status_and_settings_describe_the_running_gui(self):
        self.start_agent()
        ping = self.agent_call("ping")
        self.assertTrue(ping["pong"])
        self.assertEqual(ping["port"], self.port)
        self.assertEqual(ping["host"], DEFAULT_AGENT_HOST)
        status = self.agent_call("status")
        self.assertTrue(status["connected"])
        self.assertEqual(status["connection"], "connected")
        self.assertEqual(status["serial_port"], "COM3")
        self.assertEqual(status["agent"]["port"], self.port)
        self.assertEqual(status["agent"]["host"], DEFAULT_AGENT_HOST)
        self.assertEqual(status["active_settings"]["motor_supply_mv"],
                         BenchSettings().motor_supply_mv)
        self.assertIsNone(status["pending_request"])
        self.assertFalse(status["lqr_calibrating"])
        self.assertEqual(status["stats"]["received_frames"], 1)
        sample = status["latest_sample"]
        self.assertIsNotNone(sample)
        self.assertAlmostEqual(sample["pendulum_angle_rad"], self.first.pendulum_angle_rad)
        self.assertAlmostEqual(sample["pendulum_age_ms"], 0.5)
        self.assertAlmostEqual(sample["motor_age_ms"], 1.0)
        settings = self.agent_call("settings")
        self.assertEqual(settings["motor_period_us"], BenchSettings().motor_period_us)
        self.assertEqual(settings["pendulum_period_us"], BenchSettings().pendulum_period_us)

    def test_agent_samples_returns_history_newest_last_and_rejects_bad_count(self):
        self.start_agent()
        second = replace(self.first, sequence=2, time_us=20000, pendulum_angle_rad=1.234)
        self.receive(second)
        reply = self.agent_call("samples", {"count": 2})
        self.assertEqual(reply["count"], 2)
        self.assertEqual(reply["samples"][0]["sequence"], self.first.sequence)
        self.assertEqual(reply["samples"][-1]["sequence"], second.sequence)
        self.assertAlmostEqual(reply["samples"][-1]["pendulum_angle_rad"], 1.234)
        self.assertAlmostEqual(reply["samples"][-1]["pendulum_age_ms"], 9.5)
        for count in (0, 601, True, "dois"):
            with self.subTest(count=count):
                self.assertIn("count", self.agent_error("samples", {"count": count}))
        self.assertTrue(self.commands_empty())

    def test_agent_apply_sends_set_through_the_same_path_as_the_form(self):
        self.start_agent()
        wanted = replace(BenchSettings(), motor_supply_mv=15000)
        reply = self.agent_call("apply", {"settings": {"motor_supply_mv": 15000}})
        self.assertEqual(reply["request_id"], 2)
        self.assertEqual(reply["settings"]["motor_supply_mv"], 15000)
        self.assertEqual(self.next_command(), settings_command(2, "SET", wanted))
        status = self.agent_call("status")
        self.assertEqual(status["pending_request"]["action"], "SET")
        self.assertEqual(status["request_action"], "SET")
        self.inject(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.active_settings, wanted)
        status = self.agent_call("status")
        self.assertIsNone(status["pending_request"])
        self.assertEqual(status["active_settings"]["motor_supply_mv"], 15000)
        self.assertIn("confirmados", dpg.get_value("command_status"))

    def test_agent_apply_rejects_invalid_merges_and_unknown_methods(self):
        self.start_agent()
        message = self.agent_error("apply", {"settings": {"motor_supply_mv": 9999}})
        self.assertIn("motor_supply_mv", message)
        message = self.agent_error("apply", {"settings": {"nao_existe": 1}})
        self.assertIn("nao_existe", message)
        message = self.agent_error("apply", {})
        self.assertIn("settings", message)
        message = self.agent_error("voar")
        self.assertIn("desconhecido", message)
        self.assertTrue(self.commands_empty())
        self.assertTrue(self.agent_call("ping")["pong"])

    def test_agent_arm_respects_the_alignment_guard_and_then_sends_arm(self):
        self.start_agent()
        self.inject(("control", ControlStatus(10000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        message = self.agent_error("arm")
        self.assertIn("Identificar polos", message)
        self.assertTrue(self.commands_empty())
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        reply = self.agent_call("arm")
        self.assertEqual(reply["request_id"], 2)
        self.assertEqual(self.next_command(), settings_command(2, "ARM"))

    def test_agent_enable_respects_the_lqr_guard_and_then_sends_enable(self):
        self.start_agent()
        message = self.agent_error("enable")
        self.assertIn("placa", message)
        self.assertTrue(self.commands_empty())
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        reply = self.agent_call("enable")
        self.assertEqual(reply["request_id"], 2)
        self.assertEqual(self.next_command(), settings_command(2, "ENABLE"))

    def test_agent_stop_and_disable_always_send_disable(self):
        self.start_agent()
        reply = self.agent_call("stop")
        self.assertEqual(reply["request_id"], 2)
        self.assertEqual(self.next_command(), settings_command(2, "DISABLE"))
        reply = self.agent_call("disable")
        self.assertEqual(reply["request_id"], 3)
        self.assertEqual(self.next_command(), settings_command(3, "DISABLE"))

    def test_arm_and_enable_share_the_decision_between_button_and_bridge(self):
        self.start_agent()
        # Haste no batente: motor alinhado e pronto, mas fora do limite angular.
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 1570796, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        arm_reason = self.bench.control_block_reason("ARM")
        enable_reason = self.bench.control_block_reason("ENABLE")
        self.assertIsNone(arm_reason)
        # Os mesmos guards de alinhamento alimentam as dicas da GUI.
        self.assertEqual(self.bench.arm_block_reason(), arm_reason)
        self.assertEqual(self.bench.lqr_block_reason(), enable_reason)
        self.assertIn("Leve a haste perto da vertical", enable_reason)
        self.assertIn("batente", enable_reason)
        self.assertTrue(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertFalse(dpg.get_item_configuration("enable_control")["enabled"])
        self.assertFalse(dpg.get_item_configuration("quick_enable")["enabled"])
        reply = self.agent_call("arm")
        self.assertEqual(reply["request_id"], 2)
        self.assertEqual(self.next_command(), settings_command(2, "ARM"))
        self.inject(("reply", SettingsReply("ARM", 2, "OK", self.bench.active_settings)))
        self.draw()
        # A ponte devolve o mesmo motivo da decisão compartilhada.
        self.assertEqual(self.agent_error("enable"), enable_reason)
        self.assertTrue(self.commands_empty())

    def test_button_and_bridge_refuse_the_same_incomplete_states(self):
        self.start_agent()
        cases = (
            ("alignment", ControlStatus(10000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
             "Identificar polos"),
            ("fault", ControlStatus(10000, 0, 0, 1, 1, 0, 0x103, 0, 0, 0, 0, 0, 0, 0, 0),
             "limpar a falha"),
        )
        for label, status, fragment in cases:
            with self.subTest(label=label):
                self.inject(("control", status))
                self.draw()
                arm_reason = self.bench.control_block_reason("ARM")
                enable_reason = self.bench.control_block_reason("ENABLE")
                self.assertIn(fragment, arm_reason)
                self.assertEqual(enable_reason, arm_reason)
                self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
                self.assertFalse(dpg.get_item_configuration("enable_control")["enabled"])
                self.assertEqual(self.agent_error("arm"), arm_reason)
                self.assertEqual(self.agent_error("enable"), enable_reason)
                self.assertTrue(self.commands_empty())

    def test_confirmed_reply_shows_the_board_state_and_late_ack_is_ignored(self):
        self.start_agent()
        self.assertTrue(self.bench.send_request("CALIBRATE"))
        self.assertEqual(self.session.state.pending_request.action, "CALIBRATE")
        reply = self.agent_call("stop")
        self.assertEqual(reply["request_id"], 3)
        self.assertEqual(self.next_command(), settings_command(3, "DISABLE"))
        self.assertEqual(self.session.state.pending_request.action, "DISABLE")
        # O ACK atrasado do pedido substituído não confirma a parada.
        self.inject(("reply", SettingsReply("CALIBRATE", 2, "OK", None)))
        self.draw()
        self.assertEqual(self.session.state.pending_request.action, "DISABLE")
        self.assertNotIn("Calibração confirmada", dpg.get_value("command_status"))
        # A resposta correspondente mostra o estado confirmado pela placa.
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("reply", SettingsReply("DISABLE", 3, "OK", self.bench.active_settings)))
        self.draw()
        message = dpg.get_value("command_status")
        self.assertIn("Motor parado", message)
        self.assertIn("A placa confirma o motor desabilitado", message)

    def test_local_stop_pose_routines_block_commands_and_stop_cancels_them(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(
            10000, 0, 0, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        sample = replace(self.first, sequence=2, time_us=20000, pendulum_time_us=19500,
                         pendulum_i2c_time_us=20000, pendulum_i2c_angle_rad=0.5,
                         pendulum_i2c_valid=True, pendulum_i2c_error=0)
        self.receive(sample)
        self.bench.start_center_calibration()
        self.assertIsNotNone(self.bench.center_capture_start_us)
        refused = self.bench.request_control("ARM")
        self.assertFalse(refused.sent)
        self.assertIn("Medição dos batentes", refused.reason)
        self.assertTrue(self.commands_empty())
        stopped = self.bench.request_control("DISABLE")
        self.assertTrue(stopped.sent)
        self.assertIsNone(self.bench.center_capture_start_us)
        self.assertEqual(self.next_command(), settings_command(2, "DISABLE"))
        # A calibração do centro pela vertical segue o mesmo fluxo.
        self.bench.vertical_center_calibration = {
            "started": time.monotonic(), "settings": self.bench.active_settings,
            "still_since": None, "text_s": 0.0,
        }
        refused = self.bench.request_control("ENABLE")
        self.assertFalse(refused.sent)
        self.assertIn("Calibração do centro", refused.reason)
        stopped = self.bench.request_control("DISABLE")
        self.assertTrue(stopped.sent)
        self.assertIsNone(self.bench.vertical_center_calibration)
        self.assertEqual(self.next_command(), settings_command(3, "DISABLE"))

    def test_agent_save_without_settings_persists_active_and_with_settings_applies_first(self):
        self.start_agent()
        reply = self.agent_call("save")
        self.assertEqual(reply["request_id"], 2)
        self.assertFalse(reply["applies_before_save"])
        self.assertEqual(self.next_command(), settings_command(2, "SAVE"))
        self.inject(("reply", SettingsReply("SAVE", 2, "OK", BenchSettings())))
        self.draw()
        wanted = replace(BenchSettings(), motor_supply_mv=15000)
        reply = self.agent_call("save", {"settings": {"motor_supply_mv": 15000}})
        self.assertTrue(reply["applies_before_save"])
        self.assertEqual(self.next_command(), settings_command(3, "SET", wanted))
        self.inject(("reply", SettingsReply("SET", 3, "OK", wanted)))
        self.draw()
        self.assertEqual(self.next_command(), settings_command(4, "SAVE"))
        self.inject(("reply", SettingsReply("SAVE", 4, "OK", wanted)))
        self.draw()
        status = self.agent_call("status")
        self.assertEqual(status["saved_settings"]["motor_supply_mv"], 15000)

    def test_agent_lqr_start_requires_guards_and_enqueues_start(self):
        self.start_agent()
        message = self.agent_error("lqr.start")
        self.assertIn("diagnóstico", message)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(10000, 0, 0, 1024, 1024, 1024,
                                                        0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        message = self.agent_error("lqr.start")
        self.assertIn("Kt", message)
        calibrated = replace(BenchSettings(), motor_pole_pairs=7, motor_resistance_mohm=11278,
                             torque_constant_unm_a=103630)
        self.inject(("reply", SettingsReply("STATUS", None, "OK", calibrated)))
        self.draw()
        self.assertEqual(self.bench.active_settings, calibrated)
        reply = self.agent_call("lqr.start")
        self.assertTrue(reply["started"])
        self.assertTrue(self.bench.lqr_calibrating)
        command = self.session._next_command()
        self.assertIsNotNone(command)
        self.assertEqual(command.action, START_LQR_CALIBRATION)

    def test_agent_lqr_cancel_requires_running_calibration_and_enqueues_cancel(self):
        self.start_agent()
        message = self.agent_error("lqr.cancel")
        self.assertIn("andamento", message)
        self.session._publish("calibration", LqrCalibrationUpdate(
            True, "stop", 0.0, "Preparando a calibração"), time.monotonic())
        self.draw()
        self.assertTrue(self.bench.lqr_calibrating)
        status = self.agent_call("status")
        self.assertTrue(status["lqr_calibration"]["active"])
        self.assertEqual(status["lqr_calibration"]["phase"], "stop")
        reply = self.agent_call("lqr.cancel")
        self.assertTrue(reply["cancel_requested"])
        command = self.session._next_command()
        self.assertIsNotNone(command)
        self.assertEqual(command.action, CANCEL_LQR_CALIBRATION)

    def test_agent_center_calibration_methods_share_the_gui_guards(self):
        self.start_agent()
        message = self.agent_error("center.start")
        self.assertIn("acionamento", message)
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(10000, 0, 0, 1024, 1024, 1024,
                                                        0, 0, 0, 0, 0, 0, 1)))
        sample = replace(self.first, sequence=2, time_us=20000, pendulum_time_us=19500,
                         pendulum_i2c_time_us=20000, pendulum_i2c_angle_rad=0.5,
                         pendulum_i2c_valid=True, pendulum_i2c_error=0)
        self.receive(sample)
        reply = self.agent_call("center.start")
        self.assertTrue(reply["started"])
        self.assertIsNotNone(self.bench.center_capture_start_us)
        reply = self.agent_call("center.cancel")
        self.assertTrue(reply["cancelled"])
        self.assertIsNone(self.bench.center_capture_start_us)
        reply = self.agent_call("center.start")
        self.assertTrue(reply["started"])
        message = self.agent_error("center.finish")
        self.assertIn("insuficientes", message)
        self.assertIsNone(self.bench.center_capture_start_us)
        self.assertIn("andamento", self.agent_error("center.finish"))
        self.assertTrue(self.commands_empty())

    def test_routine_button_toggles_while_calibration_runs(self):
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0x108, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(10000, 0, 0, 1024, 1024, 1024,
                                                         0, 0, 0, 0, 0, 0, 1)))
        self.bench.last_motor_drive_s = time.monotonic() - 600
        # Histórico recente a 200 Hz para o guard de taxa da medição do centro.
        samples = [replace(self.first, sequence=10 + index,
                           time_us=1000000 + index * 5000,
                           pendulum_time_us=1000000 + index * 5000,
                           motor_time_us=1000000 + index * 5000)
                   for index in range(40)]
        self.bench.history.clear()
        self.bench.history.extend(samples)
        stats = self.bench.latest[1] if self.bench.latest is not None else None
        self.bench.latest = (samples[-1], stats)
        self.bench.last_received_s = time.monotonic()
        self.draw()
        theme = dpg.get_alias_id("routine_active_theme")
        self.assertIsNone(dpg.get_item_theme("start_vertical_center"))
        self.assertTrue(self.bench.start_vertical_center_calibration())
        self.draw()
        self.assertIn(dpg.get_item_theme("start_vertical_center"),
                      (theme, "routine_active_theme"))
        self.assertIn("Segure a haste", dpg.get_value("vertical_center_status"))
        self.assertGreater(dpg.get_value("vertical_center_progress"), 0.0)
        self.bench.cancel_vertical_center("Calibração do centro cancelada.")
        self.draw()
        self.assertIsNone(dpg.get_item_theme("start_vertical_center"))
        self.assertEqual(dpg.get_value("vertical_center_progress"), 0.0)

    def test_stop_wins_during_the_lqr_calibration_start_window(self):
        calibrated = replace(BenchSettings(), motor_pole_pairs=7, motor_resistance_mohm=11278,
                             torque_constant_unm_a=103630)
        self.inject(("reply", SettingsReply("STATUS", None, "OK", calibrated)))
        self.inject(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.inject(("motor_drive", MotorDriveDiagnostic(
            10000, 0, 0, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.bench.last_motor_drive_s = time.monotonic()
        self.draw()
        self.assertTrue(self.bench.start_lqr_calibration())
        self.assertTrue(self.bench.lqr_calibrating)
        self.assertIsNone(self.session.state.lqr_calibration)
        refused = self.bench.request_control("ENABLE")
        self.assertFalse(refused.sent)
        self.assertIn("Calibração automática do LQR", refused.reason)
        stopped = self.bench.request_control("DISABLE")
        self.assertTrue(stopped.sent)
        self.assertEqual(self.next_command(), settings_command(stopped.request_id, "DISABLE"))
        self.assertIn("Parada solicitada", dpg.get_value("lqr_calibration_status"))

    def test_agent_bridge_lifecycle_is_idempotent(self):
        self.start_agent()
        self.assertIs(self.bench.start_agent_bridge(0), self.bridge)
        self.bench.close_agent_bridge()
        self.assertIsNone(self.bench.agent_bridge)
        self.bench.close_agent_bridge()
        self.assertIsNone(self.bench.agent_port)

    def test_window_without_agent_bridge_stays_usable(self):
        session = BenchSession()
        bench = BenchWindow(SimpleNamespace(window=10, csv=None), session=session)
        self.assertIsNone(bench.agent_bridge)
        self.assertIsNone(bench.agent_port)
        bench.drain_agent_requests()
        self.assertIsNone(bench.agent_bridge)


if __name__ == "__main__":
    unittest.main()
