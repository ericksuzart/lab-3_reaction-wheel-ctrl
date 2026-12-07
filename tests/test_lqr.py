"""Verifica Riccati, discretização e centro entre batentes com referência circular."""

import math
from pathlib import Path
import subprocess
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from pendulum_bench.lqr import (_plant_matrices, calibrate_stops, design_settings,
                                discretize, solve_lqr)
from pendulum_bench.gui import BenchWindow
from pendulum_bench.settings import BenchSettings
from pendulum_bench.lqr_calibration import START_LQR_CALIBRATION
from pendulum_bench.session import CONNECTION_CONNECTED
from dataclasses import replace


def stroke(start_deg=350, span_deg=180, reverse=False):
    angles = ([start_deg] * 101
              + [start_deg + span_deg * i / 200 for i in range(1, 201)]
              + [start_deg + span_deg] * 101)
    return [(1000000 + i * 20000, math.radians(-angle if reverse else angle) % math.tau)
            for i, angle in enumerate(angles)]


def still_samples(angle_deg=-2.2, count=240, base_us=1000000, jitter_deg=0.0):
    """Amostras a 5 ms com a haste parada (ou oscilando, para testar o timeout)."""
    radians = math.radians(angle_deg)
    samples = []
    for index in range(count):
        offset = math.radians(jitter_deg * math.sin(index * 0.6))
        angle = (radians + offset) % math.tau
        samples.append(SimpleNamespace(
            time_us=base_us + index * 5000, pendulum_time_us=base_us + index * 5000,
            pendulum_angle_rad=angle, pendulum_raw_angle_rad=angle, pendulum_valid=True))
    return samples


class LqrTests(unittest.TestCase):
    def test_real_controller_with_quantized_sensors_and_voltage_saturation(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
            executable = folder / "lqr_closed_loop"
            subprocess.run([
                "g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
                f"-I{folder}", f"-I{root / 'tests/fakes'}", f"-I{root / 'src'}", f"-I{root / 'include'}",
                str(root / "tests/test_lqr_closed_loop.cpp"),
                str(root / "src/control/LqrController.cpp"), str(root / "src/filters/low_pass_filter.cpp"),
                str(root / "src/config/bench_settings.cpp"),
                str(root / "src/config/encoder_settings.cpp"),
                "-o", str(executable),
            ], check=True, capture_output=True, text=True)
            result = subprocess.run([str(executable)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_exact_discretization_of_integrators(self):
        a, b = discretize([[0, 1, 0], [0, 0, 1], [0, 0, 0]], [0, 0, 1], 0.01)
        self.assertAlmostEqual(a[0][2], 0.01**2 / 2, places=14)
        self.assertAlmostEqual(b[0], 0.01**3 / 6, places=14)
        self.assertAlmostEqual(b[1], 0.01**2 / 2, places=14)
        self.assertAlmostEqual(b[2], 0.01, places=14)

    def test_known_scalar_riccati_solution(self):
        # Integrador discreto com Q=R=1: P=(1+sqrt(5))/2 e K=1/P.
        gains, p = solve_lqr([[1, 0, 0], [0, 0.5, 0], [0, 0, 0.25]],
                            [1, 0, 0], [1, 1, 1], 1)
        golden_ratio = (1 + math.sqrt(5)) / 2
        self.assertAlmostEqual(p[0][0], golden_ratio, places=9)
        self.assertAlmostEqual(gains[0], 1 / golden_ratio, places=9)
        self.assertAlmostEqual(gains[1], 0)
        self.assertAlmostEqual(gains[2], 0)

    def test_uncontrollable_unstable_model_is_rejected(self):
        with self.assertRaises(ValueError):
            solve_lqr([[2, 0, 0], [0, 0.5, 0], [0, 0, 0.25]], [0, 1, 0], [1, 1, 1], 1)

    def test_slow_wheel_mode_preserves_riccati_symmetry(self):
        a, b = discretize([[0, 1, 0], [59.3, 0, 0.137], [-59.3, 0, -0.892]],
                          [0, -211.36, 1378.72], 0.005)
        gains, p = solve_lqr(a, b, [131.3, 1, 0.0025], 177.8)
        self.assertTrue(all(math.isfinite(value) for value in gains))
        for i in range(3):
            self.assertGreater(p[i][i], 0)
            for j in range(3):
                self.assertEqual(p[i][j], p[j][i])

    def test_torque_model_recovers_small_angle_with_quantized_gains(self):
        # Modelo sintético: não representa a planta física sem identificação.
        model = {"a": [[0, 1, 0], [60, -0.1, 0], [-60, 0.1, 0]],
                 "b": [0, -200, 2200], "control_period_us": 5000,
                 "state_weights": [100, 1, 0.001], "torque_weight": 100}
        settings = design_settings(model)
        gains = [settings[name] / 1e6 for name in (
            "lqr_angle_gain_micro", "lqr_pendulum_rate_gain_micro", "lqr_wheel_rate_gain_micro")]
        a, b = discretize(model["a"], model["b"], 0.005)
        state = [math.radians(5), 0, 0]
        for _ in range(4000):
            torque = -sum(k * value for k, value in zip(gains, state))
            state = [sum(x * y for x, y in zip(row, state)) + input_value * torque
                     for row, input_value in zip(a, b)]
        self.assertLess(max(abs(value) for value in state), 1e-5)

    def test_midpoint_across_wrap_and_reversed_encoder(self):
        result = calibrate_stops(stroke())
        self.assertAlmostEqual(result["pendulum_zero_mdeg"], 80000, delta=10)
        self.assertAlmostEqual(result["stroke_mdeg"], 180000, delta=20)
        self.assertAlmostEqual(result["stop_lower_mdeg"], -90000, delta=20)
        self.assertAlmostEqual(result["stop_upper_mdeg"], 90000, delta=20)
        result = calibrate_stops(stroke(reverse=True), zero_mdeg=12000, reverse=1)
        self.assertAlmostEqual(result["pendulum_zero_mdeg"], 92000, delta=10)
        self.assertAlmostEqual(result["stop_lower_mdeg"], -90000, delta=20)
        self.assertAlmostEqual(result["stop_upper_mdeg"], 90000, delta=20)

    def test_short_stroke_is_measured_without_assuming_180_degrees(self):
        result = calibrate_stops(stroke(span_deg=40))
        self.assertAlmostEqual(result["pendulum_zero_mdeg"], 10000, delta=10)
        self.assertAlmostEqual(result["stroke_mdeg"], 40000, delta=20)
        self.assertAlmostEqual(result["stop_lower_mdeg"], -20000, delta=20)
        self.assertAlmostEqual(result["stop_upper_mdeg"], 20000, delta=20)

    def test_missing_endpoint_dwell_or_stationary_capture_is_rejected(self):
        with self.assertRaises(ValueError):
            calibrate_stops(stroke()[100:-100])
        with self.assertRaises(ValueError):
            calibrate_stops(stroke(span_deg=0))

    def test_encoder_gap_reset_or_jump_is_rejected(self):
        for replacement in ((1, 1.0), (20000000, 1.0), (3020000, math.pi)):
            readings = stroke()
            readings[101] = replacement
            with self.subTest(replacement=replacement), self.assertRaises(ValueError):
                calibrate_stops(readings)

class PlantMatrixTests(unittest.TestCase):
    def test_matrices_use_identified_inertias_damping_and_direction(self):
        pendulum_inertia, wheel_inertia = .005, .001
        gravity_torque, damping = .3, .0004
        inverse_sum = 1 / pendulum_inertia + 1 / wheel_inertia
        for direction in (1, -1):
            with self.subTest(direction=direction):
                a, b = _plant_matrices(pendulum_inertia, wheel_inertia, gravity_torque,
                                       damping, direction)
                self.assertAlmostEqual(a[1][0], gravity_torque / pendulum_inertia)
                self.assertAlmostEqual(a[1][2], direction * damping / pendulum_inertia)
                self.assertAlmostEqual(a[2][0], -direction * gravity_torque / pendulum_inertia)
                self.assertAlmostEqual(a[2][2], -inverse_sum * damping)
                self.assertAlmostEqual(b[1], -direction / pendulum_inertia)
                self.assertAlmostEqual(b[2], inverse_sum)

    def test_invalid_plant_parameters_are_rejected(self):
        valid = (.005, .001, .3, .0004, 1)
        for index, value in enumerate((0, -1, float("nan"), -1)):
            with self.subTest(index=index), self.assertRaises(ValueError):
                arguments = list(valid)
                arguments[index] = value
                _plant_matrices(*arguments)
        with self.assertRaises(ValueError):
            _plant_matrices(*valid[:4], 0)


class CenterGuiTests(unittest.TestCase):
    def setUp(self):
        self.window = BenchWindow(SimpleNamespace())
        self.window.connected = True
        self.window.active_settings = BenchSettings()
        self.window.session._state = replace(self.window.session.state, connection=CONNECTION_CONNECTED,
                                             active_settings=self.window.active_settings)
        self.addCleanup(self.window.twin_panel.close)
        self.window.control_status = SimpleNamespace(calibrating=False, driver_error=0,
                                                     enabled=False)
        self.window.motor_drive_diagnostic = SimpleNamespace(enable_requested=False)
        self.window.last_received_s = self.window.last_motor_drive_s = time.monotonic()
        self.points = [SimpleNamespace(time_us=t, pendulum_i2c_time_us=t,
                                       pendulum_i2c_angle_rad=a, pendulum_i2c_valid=True)
                       for t, a in stroke()]
        self.window.latest = (self.points[0], None)
        self.window.history.extend(self.points)
        self.set_value = patch("pendulum_bench.gui.dpg.set_value").start()
        patch.object(self.window, "configure_settings_buttons").start()
        self.addCleanup(patch.stopall)

    def test_center_changes_form_without_applying_or_saving(self):
        self.window.start_center_calibration()
        self.assertIsNotNone(self.window.center_capture_start_us)
        self.assertFalse(self.window.send_request("ENABLE"))
        self.window.finish_center_calibration()
        self.set_value.assert_any_call("setting_pendulum_zero_mdeg", 80.0)
        self.assertEqual(self.window.active_settings.pendulum_zero_mdeg, 0)
        self.assertTrue(not self.window.session._commands)
        self.assertIsNone(self.window.center_capture_start_us)
        stops = self.window.twin_panel.measured_stops
        self.assertAlmostEqual(stops[0], -math.pi / 2, places=6)
        self.assertAlmostEqual(stops[1], math.pi / 2, places=6)
        self.assertEqual(self.window.twin_panel.measured_stops_key, (80000, 0))
        # O zero medido ainda não foi aplicado: os batentes guardados não valem.
        self.assertIsNone(self.window.twin_panel.measured_stops_for(self.window.active_settings))
        applied = replace(self.window.active_settings, pendulum_zero_mdeg=80000)
        self.assertEqual(self.window.twin_panel.measured_stops_for(applied), stops)
        self.assertIsNone(self.window.twin_panel.measured_stops_for(
            replace(applied, pendulum_reverse=1)))

    def test_short_course_is_accepted_and_measured_stops_follow_the_course(self):
        points = [SimpleNamespace(time_us=t, pendulum_i2c_time_us=t,
                                  pendulum_i2c_angle_rad=a, pendulum_i2c_valid=True)
                  for t, a in stroke(span_deg=165)]
        self.window.history.clear()
        self.window.history.extend(points)
        self.window.latest = (points[0], None)
        self.window.start_center_calibration()
        self.window.finish_center_calibration()
        self.set_value.assert_any_call("setting_pendulum_zero_mdeg", 72.5)
        stops = self.window.twin_panel.measured_stops
        self.assertAlmostEqual(math.degrees(stops[0]), -82.5, places=3)
        self.assertAlmostEqual(math.degrees(stops[1]), 82.5, places=3)
        self.assertEqual(self.window.twin_panel.measured_stops_key, (72500, 0))

    def test_failure_rejects_calibration_without_changing_zero(self):
        self.window.start_center_calibration()
        self.points[200].pendulum_i2c_valid = False
        self.window.finish_center_calibration()
        self.assertFalse(any(call.args[0] == "setting_pendulum_zero_mdeg"
                             for call in self.set_value.call_args_list))
        self.assertIsNone(self.window.center_capture_start_us)

    def test_powered_bridge_or_stale_telemetry_prevents_capture(self):
        self.window.motor_drive_diagnostic.enable_requested = True
        self.window.start_center_calibration()
        self.assertIsNone(self.window.center_capture_start_us)
        self.window.motor_drive_diagnostic.enable_requested = False
        self.window.last_received_s -= 2
        self.window.start_center_calibration()
        self.assertIsNone(self.window.center_capture_start_us)

    def test_stale_drive_diagnostic_does_not_block_read_only_capture(self):
        self.window.control_status = SimpleNamespace(calibrating=False, driver_error=0x108,
                                                     enabled=False)
        self.window.last_motor_drive_s -= 600
        self.window.start_center_calibration()
        self.assertIsNotNone(self.window.center_capture_start_us)

    def test_stop_cancels_capture_and_remains_available(self):
        self.window.start_center_calibration()
        self.assertTrue(self.window.send_request("DISABLE"))
        self.assertIsNone(self.window.center_capture_start_us)
        self.assertFalse(not self.window.session._commands)


class VerticalCenterGuiTests(unittest.TestCase):
    def setUp(self):
        self.window = BenchWindow(SimpleNamespace())
        self.window.connected = True
        self.window.active_settings = BenchSettings()
        self.window.session._state = replace(self.window.session.state,
                                             connection=CONNECTION_CONNECTED,
                                             active_settings=self.window.active_settings)
        self.addCleanup(self.window.twin_panel.close)
        self.window.control_status = SimpleNamespace(calibrating=False, driver_error=0,
                                                     enabled=False)
        self.window.motor_drive_diagnostic = SimpleNamespace(enable_requested=False)
        self.window.last_received_s = self.window.last_motor_drive_s = time.monotonic()
        # Histórico recente a 200 Hz: suficiente para o guard de taxa da medição.
        seeded = [SimpleNamespace(time_us=400000 + index * 5000, pendulum_valid=True,
                                  pendulum_angle_rad=0.0, pendulum_raw_angle_rad=0.0)
                  for index in range(40)]
        self.window.history.extend(seeded)
        self.window.latest = (SimpleNamespace(pendulum_valid=True,
                                             time_us=seeded[-1].time_us,
                                             pendulum_angle_rad=0.0,
                                             pendulum_raw_angle_rad=0.0), None)
        self.set_value = patch("pendulum_bench.gui.dpg.set_value").start()
        patch.object(self.window, "configure_settings_buttons").start()
        patch.object(self.window, "read_settings_form",
                     side_effect=lambda: self.window.active_settings).start()
        self.write_settings_form = patch.object(self.window, "write_settings_form").start()
        self.addCleanup(patch.stopall)

    def feed(self, samples, now):
        for sample in samples:
            self.window.history.append(sample)
            self.window.latest = (sample, None)
            self.window.last_received_s = now
            self.window.update_vertical_center(now)
            now += 0.005
        return now

    def test_still_pose_becomes_the_new_zero(self):
        now = time.monotonic()
        self.assertTrue(self.window.start_vertical_center_calibration())
        self.assertIsNotNone(self.window.vertical_center_calibration)
        self.feed(still_samples(-2.2, base_us=2000000), now)
        self.assertIsNone(self.window.vertical_center_calibration)
        written = self.write_settings_form.call_args.args[0]
        self.assertEqual(written.pendulum_zero_mdeg, (0 - 2200) % 360000)
        self.assertEqual(self.window.session._next_command().action, "SET")
        messages = [entry.args[1] for entry in self.set_value.call_args_list
                    if entry.args and entry.args[0] == "vertical_center_status"]
        self.assertTrue(any("Centro medido" in text for text in messages), messages)

    def test_reversed_encoder_uses_opposite_direction(self):
        self.window.active_settings = replace(BenchSettings(), pendulum_reverse=1,
                                              pendulum_zero_mdeg=100000)
        now = time.monotonic()
        self.assertTrue(self.window.start_vertical_center_calibration())
        self.feed(still_samples(-2.2, base_us=2000000), now)
        written = self.write_settings_form.call_args.args[0]
        self.assertEqual(written.pendulum_zero_mdeg, (100000 + 2200) % 360000)

    def test_large_pose_is_applied_as_zero(self):
        now = time.monotonic()
        self.assertTrue(self.window.start_vertical_center_calibration())
        self.feed(still_samples(80.0, base_us=2000000), now)
        written = self.write_settings_form.call_args.args[0]
        self.assertEqual(written.pendulum_zero_mdeg, 80000)

    def test_batched_updates_still_apply_the_zero(self):
        now = time.monotonic()
        self.assertTrue(self.window.start_vertical_center_calibration())
        samples = still_samples(-2.2, base_us=2000000)
        index = 0
        while index < len(samples) and self.window.vertical_center_calibration is not None:
            batch = samples[index:index + 4]
            index += 4
            self.window.history.extend(batch)
            self.window.latest = (batch[-1], None)
            now += 0.02
            self.window.last_received_s = now
            self.window.update_vertical_center(now)
        self.assertIsNone(self.window.vertical_center_calibration)
        written = self.write_settings_form.call_args.args[0]
        self.assertEqual(written.pendulum_zero_mdeg, (0 - 2200) % 360000)

    def test_guards_require_disarmed_fresh_plate_and_single_capture(self):
        self.window.motor_drive_diagnostic.enable_requested = True
        self.assertFalse(self.window.start_vertical_center_calibration())
        self.window.motor_drive_diagnostic.enable_requested = False
        self.window.last_received_s -= 2
        self.assertFalse(self.window.start_vertical_center_calibration())
        self.window.last_received_s = time.monotonic()
        self.assertTrue(self.window.start_vertical_center_calibration())
        self.assertFalse(self.window.start_vertical_center_calibration())
        self.assertTrue(self.window.send_request("DISABLE"))
        self.assertIsNone(self.window.vertical_center_calibration)
        self.write_settings_form.assert_not_called()

    def test_latched_driver_fault_with_stale_drive_data_still_starts(self):
        self.window.control_status = SimpleNamespace(calibrating=False, driver_error=0x108,
                                                     enabled=False)
        self.window.last_motor_drive_s = time.monotonic() - 600
        self.assertTrue(self.window.start_vertical_center_calibration())
        self.assertIsNotNone(self.window.vertical_center_calibration)
        self.window.cancel_vertical_center("cancelada")

    def test_blocked_start_reports_the_specific_reason(self):
        self.window.motor_drive_diagnostic.enable_requested = True
        self.assertFalse(self.window.start_vertical_center_calibration())
        self.assertIn("Desarme o motor", self.set_value.call_args.args[1])
        self.window.motor_drive_diagnostic.enable_requested = False
        self.window.last_motor_drive_s = time.monotonic() - 2
        self.assertFalse(self.window.start_vertical_center_calibration())
        self.assertIn("acionamento", self.set_value.call_args.args[1])
        self.window.last_motor_drive_s = time.monotonic()
        self.window.last_received_s = time.monotonic() - 2
        self.assertFalse(self.window.start_vertical_center_calibration())
        self.assertIn("telemetria", self.set_value.call_args.args[1])

    def test_moving_rod_times_out_without_applying(self):
        now = time.monotonic()
        self.assertTrue(self.window.start_vertical_center_calibration())
        moving = still_samples(-2.2, count=int(130 / 0.005), base_us=2000000, jitter_deg=1.2)
        self.feed(moving, now)
        self.assertIsNone(self.window.vertical_center_calibration)
        self.write_settings_form.assert_not_called()
        self.assertFalse(self.window.session._commands)

    def test_low_telemetry_rate_blocks_the_calibration(self):
        self.window.history.clear()
        for index in range(20):
            self.window.history.append(SimpleNamespace(time_us=1000000 + index * 20000,
                                                       pendulum_valid=True,
                                                       pendulum_angle_rad=0.0,
                                                       pendulum_raw_angle_rad=0.0))
        self.window.latest = (SimpleNamespace(pendulum_valid=True, time_us=1380000,
                                             pendulum_angle_rad=0.0,
                                             pendulum_raw_angle_rad=0.0), None)
        self.assertFalse(self.window.start_vertical_center_calibration())
        self.assertIn("Hz", self.set_value.call_args.args[1])


class AutomaticGuiTests(unittest.TestCase):
    def setUp(self):
        self.window = BenchWindow(SimpleNamespace())
        self.window.connected = True
        self.window.active_settings = replace(BenchSettings(), torque_constant_unm_a=125737,
                                               motor_resistance_mohm=11278)
        self.window.session._state = replace(self.window.session.state, connection=CONNECTION_CONNECTED,
                                             active_settings=self.window.active_settings)
        self.addCleanup(self.window.twin_panel.close)
        self.window.control_status = SimpleNamespace(calibrating=False, driver_error=0)
        self.window.motor_drive_diagnostic = SimpleNamespace(enable_requested=False)
        self.window.last_motor_drive_s = time.monotonic()
        self.set_value = patch("pendulum_bench.gui.dpg.set_value").start()
        patch.object(self.window, "configure_settings_buttons").start()
        self.lock = patch.object(self.window, "lock_lqr_calibration_form").start()
        patch.object(self.window, "read_settings_form", return_value=self.window.active_settings).start()
        self.addCleanup(patch.stopall)

    def test_start_uses_the_serial_worker_and_blocks_manual_actions(self):
        self.assertTrue(self.window.start_lqr_calibration())
        self.assertEqual(self.window.session._next_command().action, START_LQR_CALIBRATION)
        self.assertTrue(self.window.lqr_calibrating)
        self.lock.assert_called_with(True)
        self.assertFalse(self.window.send_request("ENABLE"))
        self.assertFalse(self.window.send_request("SAVE"))

    def test_stop_replaces_a_start_not_yet_transmitted(self):
        self.assertTrue(self.window.start_lqr_calibration())
        self.assertTrue(self.window.send_request("DISABLE"))
        self.assertEqual(self.window.session._next_command().action, "DISABLE")
        self.assertTrue(not self.window.session._commands)

    def test_unapplied_edits_are_not_silently_overwritten(self):
        self.window.read_settings_form.return_value = replace(self.window.active_settings, torque_limit_unm=20000)
        self.assertFalse(self.window.start_lqr_calibration())
        self.assertTrue(not self.window.session._commands)
        self.assertFalse(self.window.lqr_calibrating)


if __name__ == "__main__":
    unittest.main()
