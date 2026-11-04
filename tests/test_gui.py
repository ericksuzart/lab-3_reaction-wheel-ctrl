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

from pendulum_bench import StreamStats
from pendulum_bench.control import ControlStatus, MotorResult, MotorDiagnostic, MotorDriveDiagnostic
from pendulum_bench.control import CurrentSenseDiagnostic, InductanceDiagnostic
from pendulum_bench.settings import (
    BenchSettings,
    SETTING_LIMITS,
    SettingsReply,
    settings_command,
    validate_settings,
)
from pendulum_bench.discovery import PortResult
from pendulum_bench.diagnostics import SystemDiagnostic
from pendulum_bench.gui import DRIVER_SETTINGS, LQR_SETTINGS, BenchWindow, curve_data
from pendulum_bench.stream import read_serial, run_session
from pendulum_bench.protocol import COMMAND, SET_COMMAND, MSG_COMMAND, FrameDecoder
from pendulum_bench.motion import MotorCommand, MotionStatus, motor_command, dial_point, dial_angle, dial_target_position
from serial_fixtures import (
    parse_line,
    parse_diagnostic,
    parse_settings_reply,
    settings_values,
    binary_sample,
    telemetry_frame,
    settings_frame,
    calibration_samples,
)


LINE = "T,1,1,1,11000,ANALOG,10500,1.000000,1,0,525,10000,2.000000,1,0,1050,0,0"


class CommandProtocolTests(unittest.TestCase):
    def test_command_and_reply_are_versioned_and_identified(self):
        defaults = BenchSettings()
        values = settings_values(defaults)
        self.assertTrue(values.startswith("ANALOG,5000,10000,400000,20,8,20,1100,330,2970,0,0,0,3300,0,0,1,5,0,1,12000,10,"))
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
        for order in (1, 2, 3):
            validate_settings(replace(BenchSettings(), filter_order=order))
        validate_settings(replace(BenchSettings(), filter_type=1, filter_order=16))
        for changed in (
            {"filter_order": 4},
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

    def test_curve_breaks_between_modes_even_without_large_angle_change(self):
        first = parse_line(LINE)
        second = replace(first, read_mode="I2C", time_us=20000, pendulum_time_us=19000)
        _, angles = curve_data([first, second], "pendulum")
        self.assertTrue(math.isnan(angles[1]))

    def test_i2c_curve_uses_its_own_time_validity_and_wrap(self):
        first = replace(parse_line(LINE), pendulum_i2c_time_us=10600, pendulum_i2c_angle_rad=6.2,
                        pendulum_i2c_valid=True, pendulum_i2c_error=0)
        second = replace(first, time_us=12000, pendulum_i2c_time_us=11600, pendulum_i2c_angle_rad=0.1)
        failed = replace(second, time_us=13000, pendulum_i2c_time_us=12600,
                         pendulum_i2c_valid=False, pendulum_i2c_error=264)
        times, angles = curve_data([first, first, second, failed], "pendulum", source="i2c")
        self.assertEqual(times, [0.0106, 0.0116, 0.0116, 0.0126])
        self.assertEqual((angles[0], angles[2]), (6.2, 0.1))
        self.assertTrue(math.isnan(angles[1]) and math.isnan(angles[3]))
        analog_failed = replace(first, pendulum_valid=False, pendulum_error=264)
        self.assertEqual(curve_data([analog_failed], "pendulum", source="i2c")[1], [6.2])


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
        self.bench = BenchWindow(SimpleNamespace(window=10, csv=None))
        self.bench.build()
        dpg.set_primary_window("bench", True)
        self.draw()
        self.first = parse_line(LINE)
        self.bench.messages.put(("connected", "COM3"))
        self.receive(self.first)
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(1, "GET"))
        self.bench.messages.put(("reply", SettingsReply("GET", 1, "OK", BenchSettings())))
        self.draw()

    def tearDown(self):
        dpg.delete_item("bench")
        dpg.delete_item("bench_handlers")

    def test_motor_and_lqr_tabs_own_their_settings_and_buttons(self):
        def owning_tab(tag):
            item = dpg.get_item_parent(tag)
            while item not in ("motor_tab", "lqr_tab", "encoders_tab", "diagnostics_tab", "monitor_tab"):
                item = dpg.get_item_parent(item)
            return item

        self.assertEqual(dpg.get_item_configuration("motor_tab")["label"], "Motor")
        self.assertEqual(dpg.get_item_configuration("lqr_tab")["label"], "LQR")
        for tag in ("arm_control", "measure_rl", "test_drive",
                    "motor_test_status", "setting_current_kp_milli", "setting_torque_constant_unm_a"):
            self.assertEqual(owning_tab(tag), "motor_tab", tag)
        for tag in ("enable_control", "control_status",
                    "setting_lqr_angle_gain_micro", "setting_command_timeout_ms"):
            self.assertEqual(owning_tab(tag), "lqr_tab", tag)
        fields = DRIVER_SETTINGS + LQR_SETTINGS
        self.assertEqual(len(fields), len(set(fields)))
        self.assertFalse(set(DRIVER_SETTINGS) & set(LQR_SETTINGS))

    def test_editing_visible_fields_preserves_adc_curve(self):
        settings = replace(BenchSettings(), motor_adc_correction_mv=(10,) * 31)
        self.bench.receive_settings(settings, True)
        self.assertEqual(self.bench.read_settings_form(), settings)
        dpg.set_value("setting_motor_min_mv", 0.340)
        self.assertEqual(self.bench.read_settings_form().motor_adc_correction_mv,
                         settings.motor_adc_correction_mv)
        self.assertIn("32 faixas", dpg.get_value("motor_adc_correction_status"))

    def test_board_buttons_sit_in_the_global_toolbar_outside_the_tabs(self):
        for tag in ("apply_settings", "save_settings", "get_settings"):
            self.assertEqual(dpg.get_item_parent(tag), "board_toolbar")
        self.assertEqual(dpg.get_item_parent("board_toolbar"), "top_bar")
        self.assertEqual(dpg.get_item_parent("top_bar"), "bench")
        self.assertEqual(dpg.get_item_parent("encoders_tab"), "bench_tabs")
        # A barra fica encostada à direita, qualquer que seja a aba aberta.
        right = dpg.get_item_pos("board_toolbar")[0] + dpg.get_item_rect_size("board_toolbar")[0]
        edge = dpg.get_item_pos("top_bar")[0] + dpg.get_item_rect_size("top_bar")[0]
        self.assertAlmostEqual(right, edge, delta=2)

    def test_reset_cause_and_memory_margins_are_visible(self):
        diagnostic = SystemDiagnostic(10000, 9, 15, 15, 200000, 180000, 3072, 1500, 1024)
        self.bench.messages.put(("system_diagnostic", diagnostic))
        self.draw()
        text = dpg.get_value("system_diagnostic")
        self.assertIn("queda de tensão (brownout)", text)
        self.assertIn("controle 3072", text)

    def test_driver_fault_requires_stop_instead_of_offering_rejected_tests(self):
        diagnostic = MotorDiagnostic(10000, 8, 2, 0x103, 3000, 0, 500, 30000, 1,
                                     270000, -160000, -110000, 250000)
        self.bench.messages.put(("motor_diagnostic", diagnostic))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("calibrate_motor")["enabled"])
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertTrue(dpg.get_item_configuration("stop_motor")["enabled"])
        self.assertIn("Use Parar motor", dpg.get_value("motor_driver_diagnostic"))
        self.bench.messages.put(("motor_diagnostic", replace(diagnostic, fault=0, error=0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("calibrate_motor")["enabled"])

    def test_inductance_pulse_failure_is_visible(self):
        pulse = InductanceDiagnostic(10000, 1, 4, 8, 0, 100, 108, -2000, 150000, 930000)
        self.bench.messages.put(("inductance", pulse))
        self.draw()
        text = dpg.get_value("inductance")
        self.assertIn("corrente estabilizada", text)
        self.assertIn("108 µs", text)
        self.assertIn("0.1500 A", text)

    def test_current_adc_offsets_are_visible(self):
        diagnostic = CurrentSenseDiagnostic(10000, 1, 1700, 1675, 1650, 1650)
        self.bench.messages.put(("current_sense", diagnostic))
        self.draw()
        text = dpg.get_value("current_sense")
        self.assertIn("1700 / 1675 mV", text)
        self.assertIn("offsets 1650 / 1650 mV", text)

    def test_motor_results_require_explicit_apply_and_save_and_stop_bypasses_pending(self):
        result = MotorResult(10000, 10, 100, 0, 7, 5300, 1200, 1300, 140000, 102300)
        status = ControlStatus(10000, 0, 0, 1, 1, 0, 0, -1000, 2000, 3000, 0, 0, 0, 0, 0)
        self.bench.messages.put(("control", status))
        self.bench.messages.put(("motor", result))
        self.draw()
        self.assertIn("ensaio concluído", dpg.get_value("motor_test_status"))
        self.assertTrue(dpg.get_item_configuration("enable_control")["enabled"])
        before = self.bench.active_settings
        self.bench.adopt_motor_result()
        self.assertEqual(dpg.get_value("setting_motor_pole_pairs"), 7)
        self.assertAlmostEqual(dpg.get_value("setting_torque_constant_unm_a"), 0.1023, places=6)
        self.assertEqual(self.bench.active_settings, before)
        self.assertTrue(self.bench.commands.empty())
        self.bench.apply_settings()
        wanted = self.bench.read_settings_form()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.assertEqual(self.bench.active_settings, before)
        self.assertTrue(self.bench.send_request("DISABLE"))
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "DISABLE"))
        self.bench.messages.put(("reply", SettingsReply("DISABLE", 3, "OK", before)))
        self.draw()
        self.assertIn("Motor parado", dpg.get_value("command_status"))

    def test_stop_replaces_an_unsent_motor_command(self):
        self.assertTrue(self.bench.send_request("CALIBRATE"))
        self.assertTrue(self.bench.send_request("DISABLE"))
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "DISABLE"))
        self.assertTrue(self.bench.commands.empty())

    def test_saved_motor_parameters_require_alignment_before_kv(self):
        saved = replace(self.bench.active_settings, motor_pole_pairs=7, motor_resistance_mohm=11278)
        self.bench.receive_settings(saved, True)
        status = ControlStatus(10000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        self.bench.messages.put(("control", status))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertFalse(self.bench.send_request("MEASURE_KV"))
        self.assertTrue(self.bench.commands.empty())
        self.assertIn("Identificar polos e alinhar", dpg.get_value("command_status"))
        self.assertIn("parâmetros salvos", dpg.get_value("motor_test_hint"))
        self.bench.messages.put(("control", replace(status, time_us=20000, calibrated=1)))
        self.bench.messages.put(("motor", MotorResult(20000, 5, 100, 0, 7, 11278, 1739, 1162, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertTrue(self.bench.send_request("MEASURE_KV"))
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "MEASURE_KV"))

    def test_finished_test_copies_measured_values_to_the_form(self):
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.bench.messages.put(("motor", MotorResult(10000, 9, 50, 0, 7, 11278, 0, 0, 0, 0)))
        self.draw()
        self.assertEqual(dpg.get_value("setting_motor_kv_milli"), 0)
        self.bench.messages.put(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 138230, 103630)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_kv_milli"), 138.23, places=2)
        self.assertAlmostEqual(dpg.get_value("setting_torque_constant_unm_a"), 0.10363, places=5)
        self.assertAlmostEqual(dpg.get_value("setting_motor_resistance_mohm"), 11.278, places=3)
        self.assertIn("copiados", dpg.get_value("command_status"))
        # Copiar não aplica: a placa continua com o conjunto anterior e nada foi salvo.
        self.assertTrue(self.bench.commands.empty())
        self.assertEqual(self.bench.active_settings.motor_kv_milli, 0)

    def test_kv_requires_resistance_but_rl_does_not(self):
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("measure_rl")["enabled"])
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertFalse(self.bench.send_request("MEASURE_KV"))
        self.assertIn("resistência", dpg.get_value("command_status"))
        self.bench.messages.put(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("measure_kv")["enabled"])

    def test_manual_motor_commands_require_alignment_and_confirm_serial_request(self):
        self.assertFalse(self.bench.send_motion())
        self.assertTrue(self.bench.commands.empty())
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.bench.receive_settings(settings, True)
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertTrue(dpg.get_item_configuration("motion_start")["enabled"])
        dpg.set_value("motion_mode", "Velocidade")
        dpg.set_value("motion_speed", 5.0)
        dpg.set_value("motion_direction", "Horário")
        dpg.set_value("motion_torque_limit", 0.002)
        self.assertTrue(self.bench.send_motion())
        command = MotorCommand(mode=2, speed_mrad_s=-5000, torque_limit_unm=2000)
        self.assertEqual(self.bench.commands.get_nowait(), motor_command(2, command, settings))
        self.bench.messages.put(("reply", SettingsReply("MOTOR", 2, "OK", settings)))
        self.draw()
        self.assertIn("confirmado", dpg.get_value("command_status"))
        self.bench.messages.put(("motion", MotionStatus(20000, 2, 0, -5000, 0, 2000,
                                                      10000, 1000, 0, 1000, -12500, -4900, -1500)))
        self.draw()
        self.assertIn("-5.000 rad/s", dpg.get_value("motion_status"))
        self.assertIn("manual: velocidade", dpg.get_value("control_status"))
        self.assertFalse(self.bench.motor_armed)
        self.assertTrue(self.bench.send_request("DISABLE"))
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "DISABLE"))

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
        self.assertTrue(self.bench.commands.empty())

    def test_motor_parameters_scroll_on_left_while_dial_stays_on_right(self):
        dpg.set_value("bench_tabs", dpg.get_alias_id("motor_tab"))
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
        self.assertTrue(self.bench.commands.empty())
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
        self.assertTrue(self.bench.commands.empty())

    def test_motor_dial_position_is_converted_to_active_origin_and_requires_apply(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.bench.receive_settings(settings, True)
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.bench.messages.put(("motion", MotionStatus(20000, 3, 0, 0, 15000, 1000,
                                                      10000, 1000, 0, 1000, 12000, 0, 0)))
        self.receive(self.first)
        actual = self.bench.current_motor_angle()
        self.bench.set_dial_target((actual + 0.5) % math.tau)
        self.assertAlmostEqual(dpg.get_value("motion_position"), 12.5)
        self.assertTrue(self.bench.commands.empty())
        self.assertTrue(self.bench.send_motion())
        command = MotorCommand(mode=3, position_mrad=12500, torque_limit_unm=10000)
        self.assertEqual(self.bench.commands.get_nowait(), motor_command(2, command, settings))

    def test_motor_dial_uses_matching_status_origin_when_angle_stream_is_newer(self):
        self.bench.messages.put(("motor_drive", MotorDriveDiagnostic(
            20000, 1, 1, 1024, 1024, 1024, 0, 0, 19000, 0, 1000000, 0, 1)))
        self.bench.messages.put(("motion", MotionStatus(20000, 3, 0, 0, 15000, 1000,
                                                      10000, 1000, 0, 1000, 12000, 0, 0)))
        self.receive(replace(self.first, time_us=30000, motor_time_us=29500, motor_raw_angle_rad=1.2))
        self.assertTrue(self.bench.set_dial_target(1.5))
        self.assertAlmostEqual(dpg.get_value("motion_position"), 12.5)
        self.assertTrue(self.bench.commands.empty())

    def test_motor_dial_uses_driver_when_angle_telemetry_is_disabled_and_hides_stale_data(self):
        self.bench.receive_settings(replace(BenchSettings(), telemetry_enabled=0), True)
        self.bench.messages.put(("motor_drive", MotorDriveDiagnostic(
            20000, 0, 0, 0, 0, 0, 0, 0, 19000, 0, 1570796, 0, 1)))
        self.draw()
        self.assertAlmostEqual(self.bench.current_motor_angle(), math.pi / 2, places=5)
        with patch("pendulum_bench.gui.time.monotonic", return_value=time.monotonic() + 1):
            self.bench.update_motor_dial()
            self.assertFalse(dpg.get_item_configuration("motor_dial_needle")["show"])
            self.assertFalse(self.bench.set_dial_target(1))

    def test_manual_motor_rejects_excessive_torque_and_nonfinite_targets(self):
        self.bench.receive_settings(replace(BenchSettings(), torque_constant_unm_a=100000), True)
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        for tag, value in (("motion_torque_limit", 1.0), ("motion_position", math.nan)):
            dpg.set_value(tag, value)
            self.assertFalse(self.bench.send_motion())
            self.assertTrue(self.bench.commands.empty())
            dpg.set_value(tag, 0.001 if tag == "motion_torque_limit" else 0)

    def test_only_global_stop_remains_and_cancels_a_pending_request(self):
        stops = [item for item in dpg.get_all_items()
                 if dpg.get_item_configuration(item).get("label", "").startswith("Parar motor")]
        self.assertEqual(len(stops), 1)
        self.assertEqual(dpg.get_item_parent("stop_motor"), "command_bar")
        self.assertEqual(dpg.get_item_parent("command_bar"), "bench")
        for tag in ("dial_stop", "motion_stop", "disable_control", "disable_control_lqr"):
            self.assertFalse(dpg.does_item_exist(tag))
        self.assertTrue(self.bench.send_request("CALIBRATE"))
        self.assertTrue(dpg.get_item_configuration("stop_motor")["enabled"])
        dpg.get_item_callback("stop_motor")()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "DISABLE"))
        self.assertTrue(self.bench.commands.empty())

    def test_screenshot_torque_error_is_specific_and_zero_velocity_is_explained(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.bench.receive_settings(settings, True)
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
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
        self.assertTrue(self.bench.commands.empty())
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
        self.assertEqual(self.bench.commands.get_nowait(), motor_command(2, command, settings))

    def test_torque_widget_follows_current_cap_without_changing_board_settings(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000,
                           torque_limit_unm=50000, current_limit_ma=200)
        self.bench.receive_settings(settings, True)
        self.assertAlmostEqual(dpg.get_item_configuration("motion_torque_limit")["max_value"], 0.02)
        dpg.set_value("motion_torque_limit", 0.019)
        reduced = replace(settings, current_limit_ma=100)
        self.bench.receive_settings(reduced, True)
        self.assertAlmostEqual(dpg.get_value("motion_torque_limit"), 0.01)
        self.assertEqual(self.bench.active_settings.torque_limit_unm, 50000)
        self.assertTrue(self.bench.commands.empty())

    def test_manual_mode_ignores_hidden_target_fields(self):
        self.bench.receive_settings(replace(BenchSettings(), torque_constant_unm_a=100000), True)
        dpg.set_value("motion_mode", "Velocidade")
        dpg.set_value("motion_position", math.nan)
        dpg.set_value("motion_torque", math.inf)
        self.assertEqual(self.bench.read_motion_command().speed_mrad_s, 1000)

    def test_initial_manual_gains_include_integral_and_use_applied_torque_cap(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        self.bench.receive_settings(settings, True)
        dpg.set_value("motion_mode", "Velocidade")
        command = self.bench.read_motion_command()
        self.assertEqual((command.velocity_kp_micro, command.velocity_ki_micro,
                          command.position_kp_milli, command.torque_limit_unm), (5000, 10000, 2000, 10000))
        dpg.set_value("motion_torque_limit", 0.002)
        self.bench.receive_settings(settings, False)
        self.assertEqual(dpg.get_value("motion_torque_limit"), 0.002)

    def test_arm_button_powers_the_bridge_without_starting_the_lqr(self):
        self.bench.receive_settings(replace(BenchSettings(), motor_pole_pairs=7), True)
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.bench.messages.put(("motor_drive", MotorDriveDiagnostic(
            10000, 0, 0, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.assertEqual(dpg.get_item_configuration("arm_control")["label"], "Armar com torque zero")
        self.assertTrue(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertTrue(dpg.get_item_configuration("enable_control")["enabled"])
        self.assertIn("motor desabilitado", dpg.get_value("control_status"))
        self.bench.send_request("ARM")
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "ARM"))
        self.bench.messages.put(("reply", SettingsReply("ARM", 2, "OK", self.bench.active_settings)))
        self.draw()
        self.assertIn("Motor armado", dpg.get_value("command_status"))
        # Ponte ligada sem LQR: torque zero e controles de ensaio bloqueados.
        self.bench.messages.put(("motor_drive", MotorDriveDiagnostic(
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
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "DISABLE"))

    def test_arm_requires_alignment_and_explains_the_missing_step(self):
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.bench.send_request("ARM")
        self.assertTrue(self.bench.commands.empty())
        self.assertIn("Identificar polos", dpg.get_value("command_status"))

    def test_board_reset_clears_the_stale_armed_state(self):
        self.bench.messages.put(("motor_drive", MotorDriveDiagnostic(
            10000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        # Depois do reset o firmware inicia com EN baixo; não herdar a ponte anterior.
        self.receive(replace(self.first, time_us=1000, sequence=self.first.sequence + 1))
        self.assertIsNone(self.bench.motor_drive_diagnostic)
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertIn("ponte volta desligada", dpg.get_value("motor_drive_diagnostic"))

    def test_lqr_state_uses_the_stop_label_and_remains_separate_from_arming(self):
        self.bench.messages.put(("control", ControlStatus(10000, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.bench.messages.put(("motor_drive", MotorDriveDiagnostic(
            10000, 1, 1, 1024, 1024, 1024, 0, 0, 0, 0, 0, 0, 1)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("arm_control")["enabled"])
        self.assertIn("LQR habilitado", dpg.get_value("control_status"))
        self.assertIn("LQR habilitado", dpg.get_value("motor_test_hint"))
        dpg.get_item_callback("stop_motor")()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "DISABLE"))

    def test_drive_test_invalidates_alignment_immediately_and_explains_next_step(self):
        saved = replace(self.bench.active_settings, motor_resistance_mohm=11278)
        self.bench.receive_settings(saved, True)
        status = ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        self.bench.messages.put(("control", status))
        self.draw()
        self.assertTrue(self.bench.send_request("TEST_DRIVE"))
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("TEST_DRIVE", 2, "OK", saved)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertFalse(self.bench.control_status.calibrated)
        self.bench.messages.put(("motor", MotorResult(20000, 14, 100, 0, 0, 11278, 1739, 1162, 0, 0)))
        # Mesmo uma cópia anterior do estado não libera KV após o teste sem encoder.
        self.bench.messages.put(("control", status))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("measure_kv")["enabled"])
        self.assertIn("Refaça o alinhamento", dpg.get_value("command_status"))
        self.assertIn("testar sem encoder", dpg.get_value("motor_test_hint"))
        self.bench.pending.put(OSError("USB removida"))
        self.draw()
        self.assertIsNone(self.bench.control_status)
        self.assertIsNone(self.bench.motor_result)

    def test_running_motor_test_disables_start_buttons_but_keeps_stop(self):
        self.bench.messages.put(("control", ControlStatus(10000, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("calibrate_motor")["enabled"])
        self.assertFalse(dpg.get_item_configuration("enable_control")["enabled"])
        self.assertTrue(dpg.get_item_configuration("stop_motor")["enabled"])

    def test_failed_motor_test_shows_cause_and_replaces_started_message(self):
        self.bench.finish_request("Identificação de polos iniciada; acompanhe o progresso.")
        diagnostic = MotorDiagnostic(10000, 8, 2, 0x103, 5200, 0, 500, 7500, 1,
                                     270000, -160000, -110000, 250000)
        self.bench.messages.put(("motor_diagnostic", diagnostic))
        self.bench.messages.put(("motor", MotorResult(10000, 11, 0, 0x103, 0, 0, 0, 0, 0, 0)))
        self.draw()
        text = dpg.get_value("motor_driver_diagnostic")
        self.assertIn("corrente de fase acima do limite", text)
        self.assertIn("pico 0.2700 A", text)
        self.assertIn("limite 0.2500 A", text)
        self.assertIn("Ensaio interrompido", dpg.get_value("command_status"))
        self.assertIs(self.bench.motor_diagnostic, diagnostic)
        self.bench.finish_request("Ajustes lidos da placa.")
        self.bench.messages.put(("motor", MotorResult(20000, 11, 0, 0x103, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertEqual(dpg.get_value("command_status"), "Ajustes lidos da placa.")

    def test_bridge_snapshot_enables_separate_drive_test_and_is_visible(self):
        self.assertFalse(dpg.get_item_configuration("test_drive")["enabled"])
        # Ponte desligada é o estado que libera os ensaios; EN ligado indica armado.
        diagnostic = MotorDriveDiagnostic(10000, 0, 0, 1024, 1024, 1024, 0, 0,
                                          5000, 100000, 101000, 200000, 1)
        self.bench.messages.put(("motor_drive", diagnostic))
        self.draw()
        self.assertIs(self.bench.motor_drive_diagnostic, diagnostic)
        self.assertIn("EN solicitado/lido 0/0", dpg.get_value("motor_drive_diagnostic"))
        self.assertTrue(dpg.get_item_configuration("test_drive")["enabled"])
        self.bench.messages.put(("control", ControlStatus(10000, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("test_drive")["enabled"])
        self.bench.messages.put(("motor", MotorResult(20000, 14, 100, 0, 7, 1000, 0, 0, 0, 0)))
        self.draw()
        self.assertIn("teste de acionamento concluído", dpg.get_value("motor_test_status"))
        self.assertFalse(dpg.get_item_configuration("adopt_motor_result")["enabled"])

    def test_phase_currents_are_visible_with_driver_stopped(self):
        diagnostic = MotorDiagnostic(10000, 0, 0, 0, 0, 0, 500, 30000, 1,
                                     100000, -50000, -50000, 250000)
        self.bench.messages.put(("motor_diagnostic", diagnostic))
        self.draw()
        text = dpg.get_value("motor_driver_diagnostic")
        self.assertIn("sem falha registrada", text)
        self.assertIn("Correntes de fase A/B/C: 0.1000 / -0.0500 / -0.0500 A", text)

    def test_encoder_fault_shows_original_error_and_trigger_currents(self):
        diagnostic = MotorDiagnostic(10000, 22, 2, 0x108, 593, 4487, 476, 30000, 1,
                                     40000, -20000, -20000, 250000)
        self.bench.messages.put(("motor_diagnostic", diagnostic))
        self.draw()
        text = dpg.get_value("motor_driver_diagnostic")
        self.assertIn("encoder: ADC saturado", text)
        self.assertIn("erro 0x108", text)
        self.assertIn("Correntes no disparo A/B/C", text)

    def test_old_firmware_generic_fault_requests_detailed_firmware(self):
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 0, 1, 7, 0x103,
                                                         0, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertIn("Atualize o firmware", dpg.get_value("motor_driver_diagnostic"))

    def test_diagnostics_report_magnet_status_and_clear_on_disconnect_or_mode_change(self):
        self.bench.messages.put(("diagnostic", parse_diagnostic("D,1,MOTOR,10000,ANALOG,CONFIG_READ,259,-1,-1")))
        self.bench.messages.put(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,ANALOG,OK,0,0,-1")))
        self.draw()
        self.assertIn("Falha ao ler CONF", dpg.get_value("motor_diagnostic"))
        self.assertIn("OUT FULL", dpg.get_value("pendulum_diagnostic"))
        self.bench.receive_settings(replace(BenchSettings(), read_mode="I2C"), True)
        self.assertIn("aguardando", dpg.get_value("motor_diagnostic"))
        self.bench.messages.put(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,I2C,OK,0,0,48")))
        self.draw()
        self.assertIn("ímã fraco", dpg.get_value("pendulum_diagnostic"))
        self.bench.pending.put(OSError("desconectado"))
        self.draw()
        self.assertIn("aguardando", dpg.get_value("pendulum_diagnostic"))

    def test_diagnostics_remain_visible_when_graph_is_paused_and_telemetry_is_disabled(self):
        self.bench.toggle_pause()
        self.bench.receive_settings(replace(BenchSettings(), read_mode="I2C", telemetry_enabled=0), True)
        self.bench.messages.put(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,I2C,OK,0,0,40")))
        self.draw()
        self.assertIn("ímã forte demais", dpg.get_value("pendulum_diagnostic"))

    def draw(self):
        self.bench.last_plot_s = 0
        self.bench.update()
        for _ in range(3):
            dpg.render_dearpygui_frame()
            self.bench.after_render()

    def receive(self, sample):
        self.bench.pending.put((sample, StreamStats(received_frames=sample.sequence)))
        self.draw()

    def set_curve_visibility(self, name, suffix, visible):
        tag = f"{name}_show_{suffix}"
        dpg.set_value(tag, visible)
        dpg.get_item_callback(tag)(tag, visible, dpg.get_item_user_data(tag))

    def collect_calibration(self, name="motor"):
        self.bench.start_calibration(None, None, name)
        for index, sample in enumerate(calibration_samples(name, self.bench.active_settings)):
            self.bench.pending.put((sample, StreamStats(received_frames=sample.sequence)))
            if index % 100 == 99:
                self.draw()
                if self.bench.calibration_stage != "collect":
                    break
        self.draw()
        self.assertEqual(self.bench.calibration_stage, "SET")
        return self.bench.read_settings_form()

    def test_motor_calibration_button_spins_instead_of_waiting_for_manual_turn(self):
        self.assertEqual(dpg.get_item_label("motor_calibrate"), "Calibrar com o motor e salvar")
        self.assertEqual(dpg.get_item_label("pendulum_calibrate"), "Calibrar e salvar")
        self.assertFalse(dpg.does_item_exist("motor_spin_calibration"))
        dpg.get_item_callback("motor_calibrate")("motor_calibrate", None, None)
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SPIN"))
        self.assertTrue(self.bench.spin_calibration)
        self.assertEqual(self.bench.calibration_stage, "collect")
        self.assertIn("Girando com o motor", dpg.get_value("motor_calibration_status"))

    def test_motor_spin_calibration_turns_the_motor_and_applies_min_max(self):
        self.bench.start_motor_spin_calibration()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SPIN"))
        self.assertEqual(self.bench.calibration_stage, "collect")
        self.assertTrue(self.bench.spin_calibration)
        self.bench.messages.put(("reply", SettingsReply("SPIN", 2, "OK", self.bench.active_settings)))
        self.draw()
        self.assertIn("Giro com o motor", dpg.get_value("motor_calibration_status"))
        # Enquanto o motor gira, a coleta não fecha antes da etapa 16.
        for index, sample in enumerate(calibration_samples("motor", self.bench.active_settings)):
            self.bench.pending.put((sample, StreamStats(received_frames=sample.sequence)))
            if index % 100 == 99:
                self.draw()
        self.draw()
        self.assertEqual(self.bench.calibration_stage, "collect")
        self.assertTrue(self.bench.commands.empty())
        self.bench.messages.put(("motor", MotorResult(900000, 16, 100, 0, 0, 0, 0, 0, 0, 0)))
        self.draw()
        wanted = self.bench.read_settings_form()
        self.assertEqual(self.bench.calibration_stage, "SET")
        self.assertAlmostEqual(wanted.motor_min_mv, -35, delta=1)
        self.assertAlmostEqual(wanted.motor_max_mv, 3350, delta=1)
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SET", wanted))

    def test_spin_calibration_cancel_stops_the_motor_and_interruption_ends_collection(self):
        self.bench.start_motor_spin_calibration()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SPIN", 2, "OK", self.bench.active_settings)))
        self.draw()
        self.bench.cancel_calibration()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "DISABLE"))
        self.assertIsNone(self.bench.calibration)
        self.assertIn("Giro cancelado", dpg.get_value("motor_calibration_status"))
        self.bench.messages.put(("reply", SettingsReply("DISABLE", 3, "OK", self.bench.active_settings)))
        self.draw()

        self.bench.start_motor_spin_calibration()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SPIN", 4, "OK", self.bench.active_settings)))
        self.draw()
        self.bench.messages.put(("motor", MotorResult(900000, 11, 0, 0x103, 0, 0, 0, 0, 0, 0)))
        self.draw()
        self.assertIsNone(self.bench.calibration)
        self.assertIn("interrompido", dpg.get_value("motor_calibration_status"))

    def test_spin_calibration_rejected_by_board_ends_collection(self):
        self.bench.start_motor_spin_calibration()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SPIN", 2, "ERROR", self.bench.active_settings)))
        self.draw()
        self.assertIsNone(self.bench.calibration)
        self.assertFalse(self.bench.spin_calibration)
        self.assertIn("Giro não iniciado", dpg.get_value("motor_calibration_status"))

    def test_automatic_calibration_applies_then_saves_only_after_matching_confirmation(self):
        wanted = self.collect_calibration()
        self.assertAlmostEqual(wanted.motor_min_mv, -35, delta=1)
        self.assertAlmostEqual(wanted.motor_max_mv, 3350, delta=1)
        self.assertEqual(wanted.pendulum_min_mv, self.bench.active_settings.pendulum_min_mv)
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.bench.messages.put(("reply", SettingsReply("SET", 99, "OK", wanted)))
        self.draw()
        self.assertTrue(self.bench.commands.empty())
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SAVE"))
        self.assertEqual(self.bench.calibration_stage, "SAVE")
        self.assertNotIn("Salvo na NVS", dpg.get_value("motor_calibration_status"))
        self.bench.messages.put(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        self.assertIsNone(self.bench.calibration)
        self.assertIn("Salvo na NVS", dpg.get_value("motor_calibration_status"))
        self.assertEqual(self.bench.active_settings, wanted)

    def test_calibration_save_failure_reports_applied_but_not_persisted(self):
        wanted = self.collect_calibration()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SAVE", 3, "ERROR")))
        self.draw()
        self.assertIsNone(self.bench.calibration)
        self.assertIn("falha ao salvar", dpg.get_value("motor_calibration_status"))
        self.assertEqual(self.bench.active_settings, wanted)

    def test_calibration_set_rejection_never_sends_save(self):
        self.collect_calibration()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "INVALID")))
        self.draw()
        self.assertTrue(self.bench.commands.empty())
        self.assertIsNone(self.bench.calibration)
        self.assertEqual(self.bench.active_settings, BenchSettings())
        self.assertIn("Falha ao aplicar", dpg.get_value("motor_calibration_status"))

    def test_calibration_timeout_discards_late_confirmation_without_saving(self):
        wanted = self.collect_calibration()
        self.bench.commands.get_nowait()
        self.bench.request_deadline_s = 0
        self.draw()
        self.assertIsNone(self.bench.calibration)
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertTrue(self.bench.commands.empty())
        self.assertEqual(self.bench.active_settings, BenchSettings())

    def test_calibration_can_cancel_or_timeout_without_sending_settings(self):
        self.bench.start_calibration(None, None, "motor")
        self.bench.cancel_calibration()
        self.assertTrue(self.bench.commands.empty())
        self.assertIsNone(self.bench.calibration)
        self.bench.start_calibration(None, None, "pendulum")
        self.bench.calibration_deadline_s = 0
        self.draw()
        self.assertTrue(self.bench.commands.empty())
        self.assertIsNone(self.bench.calibration)
        self.assertIn("Tempo esgotado", dpg.get_value("pendulum_calibration_status"))

    def test_curve_toggles_are_independent_refit_y_and_restore_recorded_history(self):
        self.bench.history.clear()
        point = replace(self.first, time_us=30000, motor_time_us=29000,
                        motor_angle_rad=2.0, motor_raw_angle_rad=2.1,
                        motor_i2c_time_us=29500, motor_i2c_angle_rad=1.0,
                        motor_i2c_valid=True, motor_i2c_error=0, motor_i2c_magnet_status=0x20)
        self.receive(point)
        self.assertLess(dpg.get_axis_limits("motor_y")[0], 1.0)
        self.set_curve_visibility("motor", "i2c_curve", False)
        self.draw()
        self.assertFalse(dpg.is_item_shown("motor_i2c_curve"))
        self.assertTrue(dpg.is_item_shown("pendulum_i2c_curve"))
        self.assertGreater(dpg.get_axis_limits("motor_y")[0], 1.9)
        self.receive(replace(point, sequence=3, time_us=50000, motor_time_us=49000,
                             motor_i2c_time_us=49500, motor_i2c_angle_rad=1.1))
        self.assertEqual(len(self.bench.history), 2)
        self.assertTrue(self.bench.commands.empty())
        self.assertEqual(dpg.get_value("motor_i2c_curve")[1], [1.0])
        self.set_curve_visibility("motor", "i2c_curve", True)
        self.draw()
        self.assertTrue(dpg.is_item_shown("motor_i2c_curve"))
        self.assertEqual(dpg.get_value("motor_i2c_curve")[1], [1.0, 1.1])
        self.assertLess(dpg.get_axis_limits("motor_y")[0], 1.0)

    def test_all_curves_can_be_hidden_and_pause_keeps_points_frozen_when_toggled(self):
        limits = dpg.get_axis_limits("motor_y")
        before = dpg.get_value("motor_curve")
        self.bench.toggle_pause()
        for suffix in ("raw_curve", "curve", "i2c_curve"):
            self.set_curve_visibility("motor", suffix, False)
        self.receive(replace(self.first, sequence=2, time_us=30000, motor_time_us=29000, motor_angle_rad=3.0))
        self.assertEqual(dpg.get_value("motor_curve"), before)
        self.assertEqual(dpg.get_axis_limits("motor_y"), limits)
        self.set_curve_visibility("motor", "curve", True)
        self.draw()
        self.assertEqual(dpg.get_value("motor_curve"), before)
        self.bench.toggle_pause()
        self.draw()
        self.assertEqual(dpg.get_value("motor_curve")[1][-1], 3.0)
        for suffix in ("raw_curve", "curve", "i2c_curve"):
            self.set_curve_visibility("motor", suffix, False)
        limits = dpg.get_axis_limits("motor_y")
        self.draw()
        self.assertEqual(dpg.get_axis_limits("motor_y"), limits)

    def test_pause_freezes_curve_but_keeps_consuming_then_resumes(self):
        before = dpg.get_value("pendulum_curve")
        self.bench.toggle_pause()
        self.receive(replace(self.first, sequence=2, time_us=30000, pendulum_time_us=29000, pendulum_angle_rad=1.5))
        self.assertEqual(dpg.get_value("pendulum_curve"), before)
        self.assertEqual(len(self.bench.history), 2)
        self.assertTrue(self.bench.pending.empty())
        self.bench.toggle_pause()
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_curve")[1], [1.0, 1.5])

    def test_both_encoders_show_three_curves_and_pause_all(self):
        point = replace(
            self.first,
            sequence=2,
            time_us=30000,
            pendulum_time_us=29000,
            motor_time_us=29500,
            pendulum_angle_rad=1.1,
            pendulum_raw_angle_rad=1.2,
            motor_angle_rad=2.1,
            motor_raw_angle_rad=2.3,
            pendulum_i2c_time_us=29200,
            pendulum_i2c_angle_rad=1.15,
            pendulum_i2c_valid=True,
            pendulum_i2c_error=0,
            motor_i2c_time_us=29700,
            motor_i2c_angle_rad=2.15,
            motor_i2c_valid=True,
            motor_i2c_error=0,
        )
        self.receive(point)
        for name, filtered, raw in (("pendulum", 1.1, 1.2), ("motor", 2.1, 2.3)):
            self.assertEqual(dpg.get_value(f"{name}_curve")[1][-1], filtered)
            self.assertEqual(dpg.get_value(f"{name}_raw_curve")[1][-1], raw)
            self.assertNotEqual(dpg.get_item_theme(f"{name}_curve"), dpg.get_item_theme(f"{name}_raw_curve"))
            self.assertNotEqual(dpg.get_item_theme(f"{name}_curve"), dpg.get_item_theme(f"{name}_i2c_curve"))
            self.assertAlmostEqual(dpg.get_value(f"{name}_i2c_curve")[1][-1], filtered + 0.05)
            self.assertIn("rad", dpg.get_value(f"{name}_i2c_state"))
        before = {
            tag: dpg.get_value(tag)
            for name in ("pendulum", "motor") for tag in (f"{name}_curve", f"{name}_raw_curve", f"{name}_i2c_curve")
        }
        self.bench.toggle_pause()
        self.receive(replace(point, time_us=50000, pendulum_time_us=49000, motor_time_us=49500,
                             pendulum_i2c_time_us=49200, motor_i2c_time_us=49700,
                             pendulum_i2c_angle_rad=1.4, motor_i2c_angle_rad=2.4))
        for tag, data in before.items():
            current = dpg.get_value(tag)
            self.assertEqual(current[0], data[0])
            self.assertEqual(len(current[1]), len(data[1]))
            for actual, expected in zip(current[1], data[1]):
                if math.isnan(expected):
                    self.assertTrue(math.isnan(actual))
                else:
                    self.assertEqual(actual, expected)
        self.bench.toggle_pause()
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_i2c_curve")[1][-1], 1.4)
        self.assertEqual(dpg.get_value("motor_i2c_curve")[1][-1], 2.4)

    def test_invalid_i2c_breaks_only_the_green_curve(self):
        point = replace(self.first, time_us=30000, motor_time_us=29000,
                        motor_i2c_time_us=29500, motor_i2c_error=264)
        self.receive(point)
        self.assertEqual(dpg.get_value("motor_curve")[1][-1], point.motor_angle_rad)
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
        self.assertEqual([round(channel * 255) for channel in color], [245, 180, 105])
        self.receive(replace(point, time_us=40000, read_mode="I2C", pendulum_angle_rad=1.15))
        self.assertIn("Leitura com aviso", dpg.get_value("pendulum_state"))

    def test_motor_auto_y_includes_all_curves_preserves_pendulum_and_freezes_on_pause(self):
        self.bench.history.clear()
        dpg.set_axis_limits("pendulum_y", 0.378, 0.392)
        self.bench.axes_to_release.pop("pendulum_y", None)
        point = replace(self.first, time_us=30000, motor_time_us=29000,
                        motor_angle_rad=3.329, motor_raw_angle_rad=3.335,
                        motor_i2c_time_us=29500, motor_i2c_angle_rad=3.198,
                        motor_i2c_valid=True, motor_i2c_error=0, motor_i2c_magnet_status=0x20)
        self.receive(point)
        lower, upper = dpg.get_axis_limits("motor_y")
        self.assertLess(lower, 3.198)
        self.assertGreater(upper, 3.335)
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[0], 0.378, places=5)
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], 0.392, places=5)
        self.bench.toggle_pause()
        self.receive(replace(point, time_us=50000, motor_time_us=49000, motor_angle_rad=4.0,
                             motor_raw_angle_rad=4.0, motor_i2c_time_us=49500, motor_i2c_angle_rad=4.0))
        self.assertEqual(dpg.get_axis_limits("motor_y"), [lower, upper])
        self.bench.toggle_pause()
        self.draw()
        self.assertGreater(dpg.get_axis_limits("motor_y")[1], 4.0)

    def test_auto_y_ignores_invalid_i2c_and_can_be_disabled_for_manual_zoom(self):
        self.bench.history.clear()
        point = replace(self.first, time_us=30000, motor_time_us=29000,
                        motor_angle_rad=3.1, motor_raw_angle_rad=3.2,
                        motor_i2c_time_us=29500, motor_i2c_angle_rad=5.0, motor_i2c_error=264)
        self.receive(point)
        self.assertLess(dpg.get_axis_limits("motor_y")[1], 3.3)
        with patch("pendulum_bench.gui.dpg.is_item_hovered", side_effect=lambda tag: tag == "motor_plot"):
            self.bench.manual_view()
        self.assertFalse(dpg.get_value("motor_auto_y"))
        self.assertFalse(dpg.get_value("follow"))

    def test_curves_keep_only_visible_points_when_history_is_long(self):
        old = replace(self.first, time_us=1000000, motor_time_us=1000000, pendulum_time_us=1000000)
        latest = replace(self.first, time_us=20000000, motor_time_us=20000000, pendulum_time_us=20000000)
        self.bench.history.extend((old, latest))
        self.receive(replace(latest, sequence=3))
        self.assertEqual(dpg.get_value("motor_curve")[0], [20.0])
        self.assertEqual(dpg.get_value("motor_raw_curve")[0], [20.0])

    def test_tabs_keep_receiving_and_preserve_edits_until_confirmation(self):
        dpg.set_value("bench_tabs", dpg.get_alias_id("encoders_tab"))
        dpg.set_value("mode", "I2C")
        dpg.set_value("setting_motor_period_us", 7.5)
        self.receive(replace(self.first, sequence=2, time_us=30000, pendulum_time_us=29000, pendulum_angle_rad=1.5))
        self.assertEqual(len(self.bench.history), 2)
        self.assertEqual(dpg.get_value("pendulum_reading"), "1.500 rad")
        self.assertEqual(dpg.get_value("active_mode"), "Leitura: analógica · IIR ordem 1 · motor 20 Hz · haste 10 Hz")
        self.assertAlmostEqual(dpg.get_value("setting_motor_period_us"), 7.5)
        self.bench.apply_settings()
        wanted = replace(BenchSettings(), read_mode="I2C", motor_period_us=7500)
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", wanted)))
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
        self.assertEqual(dpg.get_value("active_mode"), "Leitura: I2C · sem filtro")

    def test_filter_selection_is_confirmed_saved_and_reports_fir_delay(self):
        dpg.set_value("setting_filter_type", "FIR · Hamming")
        self.bench.change_filter_type()
        self.assertEqual(dpg.get_value("setting_filter_order"), 16)
        self.assertIn("motor 40 ms", dpg.get_value("filter_hint"))
        self.assertIn("haste 80 ms", dpg.get_value("filter_hint"))
        dpg.set_value("setting_filter_order", 4)
        self.bench.update_filter_hint()
        self.assertIn("não atinge", dpg.get_value("filter_validation"))
        self.bench.apply_settings()
        self.assertTrue(self.bench.commands.empty())
        dpg.set_value("setting_filter_order", 16)
        self.bench.apply_settings()
        wanted = replace(BenchSettings(), filter_type=1, filter_order=16)
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.assertIn("IIR ordem 1", dpg.get_value("active_mode"))
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertIn("FIR ordem 16", dpg.get_value("active_mode"))
        self.assertEqual(dpg.get_value("setting_filter_order"), 16)
        self.bench.save_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SAVE"))
        self.bench.messages.put(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.active_settings.filter_order, 16)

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
        self.assertTrue(self.bench.commands.empty())
        self.assertIn("valor finito", dpg.get_value("command_status"))

    def test_distinct_cutoffs_are_confirmed_saved_and_restored_separately(self):
        dpg.set_value("setting_motor_filter_cutoff_hz", 80)
        dpg.set_value("setting_pendulum_filter_cutoff_hz", 12)
        self.bench.update_filter_hint()
        self.assertIn("válido", dpg.get_value("filter_validation"))
        wanted = replace(BenchSettings(), motor_filter_cutoff_hz=80, pendulum_filter_cutoff_hz=12)
        self.bench.apply_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.assertIn("motor 20 Hz", dpg.get_value("active_mode"))
        self.bench.messages.put(("reply", parse_settings_reply(f"A,6,SET,2,OK,{settings_values(wanted)}")))
        self.draw()
        self.assertIn("motor 80 Hz · haste 12 Hz", dpg.get_value("active_mode"))
        self.bench.save_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SAVE"))
        self.bench.messages.put(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        dpg.set_value("setting_motor_filter_cutoff_hz", 10)
        dpg.set_value("setting_pendulum_filter_cutoff_hz", 50)
        self.bench.get_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(4, "GET"))
        self.bench.messages.put(("reply", SettingsReply("GET", 4, "OK", wanted)))
        self.draw()
        self.assertEqual(dpg.get_value("setting_motor_filter_cutoff_hz"), 80)
        self.assertEqual(dpg.get_value("setting_pendulum_filter_cutoff_hz"), 12)
        dpg.set_value("setting_pendulum_filter_cutoff_hz", 50)
        self.bench.update_filter_hint()
        self.assertIn("haste", dpg.get_value("filter_validation"))
        self.bench.apply_settings()
        self.assertTrue(self.bench.commands.empty())

    def test_supply_voltage_is_applied_confirmed_saved_and_reloaded(self):
        self.assertEqual(dpg.get_value("setting_motor_supply_mv"), 12)
        dpg.set_value("setting_motor_supply_mv", 24)
        self.bench.apply_settings()
        wanted = replace(BenchSettings(), motor_supply_mv=24000)
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.assertEqual(self.bench.active_settings.motor_supply_mv, 12000)
        self.assertIn("fonte 12 V", dpg.get_value("settings_status"))
        reply = parse_settings_reply(f"A,6,SET,2,OK,{settings_values(wanted)}")
        self.bench.messages.put(("reply", reply))
        self.draw()
        self.assertEqual(self.bench.active_settings.motor_supply_mv, 24000)
        self.assertIn("fonte 24 V", dpg.get_value("settings_status"))
        self.bench.save_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SAVE"))
        self.bench.messages.put(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        dpg.set_value("setting_motor_supply_mv", 12)
        self.bench.get_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(4, "GET"))
        self.bench.messages.put(("reply", SettingsReply("GET", 4, "OK", wanted)))
        self.draw()
        self.assertEqual(dpg.get_value("setting_motor_supply_mv"), 24)

    def test_monitor_shows_short_failure_and_diagnostics_keeps_registers(self):
        self.bench.receive_settings(replace(BenchSettings(), read_mode="I2C"), True)
        self.receive(replace(self.first, read_mode="I2C", pendulum_valid=False, pendulum_error=264))
        self.bench.messages.put(("diagnostic", parse_diagnostic("D,1,PENDULUM,10000,I2C,MAGNET,264,0,16")))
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
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], math.tau + 0.15, places=5)
        dpg.set_value("y_min", -1)
        dpg.set_value("y_max", 1)
        self.bench.apply_y_range()
        self.draw()
        limits = dpg.get_axis_limits("pendulum_y")
        self.assertAlmostEqual(limits[0], -1)
        self.assertAlmostEqual(limits[1], 1)
        self.bench.zoom(None, None, 0.5)
        self.draw()
        self.assertFalse(dpg.get_value("follow"))
        zoomed = dpg.get_axis_limits("pendulum_y")
        self.assertAlmostEqual(zoomed[1] - zoomed[0], 1)
        self.bench.reset_view()
        self.draw()
        self.assertTrue(dpg.get_value("follow"))
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_y")[1], math.tau + 0.15, places=5)
        dpg.set_value("window_s", 20)
        self.bench.change_window()
        self.draw()
        self.assertAlmostEqual(dpg.get_axis_limits("pendulum_x")[1], 20)

    def test_set_applies_whole_snapshot_and_requires_matching_confirmation(self):
        dpg.set_value("mode", "I2C")
        dpg.set_value("setting_motor_period_us", 8)
        dpg.set_value("setting_motor_min_mv", 0.1)
        self.receive(replace(self.first, sequence=2, time_us=20000))
        self.assertEqual(dpg.get_value("mode"), "I2C")
        wanted = replace(BenchSettings(), read_mode="I2C", motor_period_us=8000, motor_min_mv=100)
        self.bench.apply_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.assertFalse(dpg.get_item_configuration("apply_settings")["enabled"])
        self.bench.messages.put(("reply", SettingsReply("SET", 99, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.request_action, "SET")
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertIsNone(self.bench.request_action)
        self.assertEqual(self.bench.active_settings, wanted)
        self.assertIn("confirmados", dpg.get_value("command_status"))
        self.assertEqual(len(self.bench.history), 0)

    def test_timeout_busy_and_disconnect_keep_confirmed_settings(self):
        dpg.set_value("mode", "I2C")
        self.bench.apply_settings()
        self.bench.commands.get_nowait()
        self.bench.request_deadline_s = 0
        self.draw()
        self.assertIn("Sem confirmação", dpg.get_value("command_status"))
        self.assertEqual(self.bench.active_settings, BenchSettings())
        self.bench.apply_settings()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SET", 3, "BUSY")))
        self.draw()
        self.assertIn("ocupada", dpg.get_value("command_status"))
        self.bench.pending.put(OSError("USB removida"))
        self.draw()
        self.assertFalse(dpg.get_item_configuration("apply_settings")["enabled"])
        self.assertIn("USB removida", dpg.get_value("command_status"))

    def test_set_confirmation_timeout_covers_output_configuration_and_i2c_reads(self):
        dpg.set_value("mode", "I2C")
        dpg.set_value("setting_i2c_timeout_ms", 1000)
        now_s = time.monotonic()
        self.bench.apply_settings()
        self.assertGreaterEqual(self.bench.request_deadline_s, now_s + 11)

    def test_invalid_calibration_is_not_sent_and_save_applies_before_writing(self):
        dpg.set_value("setting_motor_min_mv", 3.3)
        self.bench.apply_settings()
        self.assertTrue(self.bench.commands.empty())
        self.assertIn("inválidos", dpg.get_value("command_status"))
        dpg.set_value("setting_motor_min_mv", 0.1)
        wanted = replace(BenchSettings(), motor_min_mv=100)
        self.bench.save_settings()
        # Salvar aplica o formulário e só grava depois da confirmação.
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", wanted))
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SAVE"))
        self.bench.messages.put(("reply", SettingsReply("SAVE", 3, "OK", wanted)))
        self.draw()
        self.assertEqual(self.bench.active_settings, wanted)
        self.assertIn("salvos", dpg.get_value("command_status"))

    def test_saving_measured_kv_applies_the_form_and_reload_keeps_it(self):
        self.bench.messages.put(("control", ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.bench.messages.put(("motor", MotorResult(10000, 9, 50, 0, 7, 0, 0, 0, 0, 0)))
        self.draw()
        self.bench.messages.put(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 138230, 103630)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_kv_milli"), 138.23, places=2)
        self.assertIn("KV", dpg.get_value("motor_parameters_hint"))
        saved = replace(BenchSettings(), motor_pole_pairs=7, motor_resistance_mohm=11278,
                        motor_inductance_d_uh=1739, motor_inductance_q_uh=1162,
                        motor_kv_milli=138230, torque_constant_unm_a=103630)
        self.bench.save_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(2, "SET", saved))
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", saved)))
        self.draw()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SAVE"))
        self.bench.messages.put(("reply", SettingsReply("SAVE", 3, "OK", saved)))
        self.draw()
        self.assertIn("salvos", dpg.get_value("command_status"))
        self.bench.messages.put(("motor", MotorResult(20000, 10, 100, 0, 7, 11278, 1739, 1162, 138230, 103630)))
        self.draw()
        self.assertIn("já estão", dpg.get_value("motor_parameters_hint"))
        # Recarregar da placa devolve o KV gravado.
        self.bench.get_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(4, "GET"))
        self.bench.messages.put(("reply", SettingsReply("GET", 4, "OK", saved)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_kv_milli"), 138.23, places=2)
        self.assertEqual(dpg.get_value("command_status"), "Ajustes lidos da placa.")

    def test_reload_reports_discarded_unapplied_changes(self):
        dpg.set_value("setting_motor_kv_milli", 120.0)
        self.bench.get_settings()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("GET", 2, "OK", BenchSettings())))
        self.draw()
        self.assertIn("descartadas", dpg.get_value("command_status"))
        self.assertEqual(dpg.get_value("setting_motor_kv_milli"), 0)

    def test_disabled_telemetry_still_accepts_settings_and_can_be_resumed(self):
        disabled = replace(BenchSettings(), telemetry_enabled=0)
        dpg.set_value("setting_telemetry_enabled", False)
        self.bench.apply_settings()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", disabled)))
        self.draw()
        self.assertIn("desativada", dpg.get_value("sample_status"))
        self.assertTrue(dpg.get_item_configuration("apply_settings")["enabled"])
        dpg.set_value("setting_telemetry_enabled", True)
        self.bench.apply_settings()
        self.assertEqual(self.bench.commands.get_nowait(), settings_command(3, "SET", BenchSettings()))

    def test_save_error_preserves_active_settings_and_allows_retry(self):
        self.bench.save_settings()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SAVE", 2, "ERROR")))
        self.draw()
        self.assertEqual(self.bench.active_settings, BenchSettings())
        self.assertIn("rejeitou", dpg.get_value("command_status"))
        self.assertTrue(dpg.get_item_configuration("save_settings")["enabled"])

    def test_board_snapshot_replaces_defaults_but_periodic_status_preserves_edits(self):
        saved = replace(BenchSettings(), read_mode="I2C", motor_zero_mdeg=12500)
        self.bench.messages.put(("reply", SettingsReply("STATUS", None, "OK", saved)))
        self.draw()
        self.assertEqual(dpg.get_value("mode"), "I2C")
        self.assertAlmostEqual(dpg.get_value("setting_motor_zero_mdeg"), 12.5)
        dpg.set_value("setting_motor_zero_mdeg", 13)
        self.bench.messages.put(("reply", SettingsReply("STATUS", None, "OK", saved)))
        self.draw()
        self.assertAlmostEqual(dpg.get_value("setting_motor_zero_mdeg"), 13)
        self.assertTrue(self.bench.commands.empty())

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
        self.assertEqual(self.bench.selected_port.get_nowait(), "COM4")

    def test_restart_clears_history(self):
        self.receive(replace(self.first, sequence=2, time_us=30000, pendulum_time_us=29000))
        self.receive(replace(self.first, sequence=0, time_us=1000, pendulum_time_us=500, motor_time_us=500))
        self.assertEqual(len(self.bench.history), 1)

    def test_confirmation_while_paused_keeps_display_frozen_until_resume(self):
        before = dpg.get_value("pendulum_curve")
        self.bench.toggle_pause()
        dpg.set_value("mode", "I2C")
        self.bench.apply_settings()
        self.bench.commands.get_nowait()
        self.bench.messages.put(("reply", SettingsReply("SET", 2, "OK", replace(BenchSettings(), read_mode="I2C"))))
        self.draw()
        self.receive(
            replace(self.first, read_mode="I2C", time_us=30000, pendulum_time_us=29500, pendulum_angle_rad=2.0)
        )
        self.assertEqual(dpg.get_value("pendulum_curve"), before)
        self.bench.toggle_pause()
        self.draw()
        self.assertEqual(dpg.get_value("pendulum_curve")[1], [2.0])


class SessionTests(unittest.TestCase):
    def test_cancel_stops_search_and_passes_stop_to_probe(self):
        args = SimpleNamespace(port=None, baud=115200, csv=None)
        stop = threading.Event()

        def scan(baud, stop):
            stop.set()
            return []

        with patch("pendulum_bench.stream.scan_ports", side_effect=scan) as scanner:
            run_session(args, Queue(), Queue(), Queue(), Queue(), stop)
        scanner.assert_called_once_with(115200, stop=stop)

    def test_multiple_boards_select_only_known_firmware_then_release_serial(self):
        args = SimpleNamespace(port=None, baud=115200, csv=None)
        matching = [PortResult("COM3", "First", "firmware"), PortResult("COM4", "Second", "firmware")]
        selected = Queue()
        selected.put("COM5")
        selected.put("COM4")
        connection = serial.serial_for_url("loop://", timeout=0.01)
        stop = threading.Event()
        messages = Queue()
        with (
            patch("pendulum_bench.stream.scan_ports", return_value=matching),
            patch("pendulum_bench.stream.open_serial", return_value=connection) as opener,
            patch("pendulum_bench.stream.read_serial", side_effect=lambda *args: stop.set()),
        ):
            run_session(args, Queue(), Queue(), messages, selected, stop)
        opener.assert_called_once_with("COM4", 115200)
        self.assertFalse(connection.is_open)


if __name__ == "__main__":
    unittest.main()
