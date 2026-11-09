"""Testes das métricas puras do benchmark de controle."""

import math
import random
import unittest
from dataclasses import replace

from pendulum_bench.bench_metrics import (
    angle_jitter, comparison_table, interval_metrics, markdown_table, markdown_tables,
    noise_metrics, percentile, rate_from_angles, series_stats, sort_rows,
    summarize_capture, unwrap_angles, wrapped_difference,
)
from pendulum_bench.control import ControlStatus, MotorDiagnostic, MotorDriveDiagnostic
from pendulum_bench.diagnostics import SystemDiagnostic
from pendulum_bench.settings import BenchSettings
from pendulum_bench.telemetry import TelemetrySample


def make_sample(index, time_us, pendulum_time_us, motor_time_us, pendulum_raw,
                pendulum_filtered, motor_raw, motor_filtered, pendulum_missed=0,
                motor_missed=0, pendulum_valid=True, motor_valid=True):
    return TelemetrySample(
        sequence=index,
        sample_sequence=index,
        time_us=time_us,
        read_mode="ANALOG",
        pendulum_time_us=pendulum_time_us,
        pendulum_angle_rad=pendulum_filtered,
        pendulum_valid=pendulum_valid,
        pendulum_error=0 if pendulum_valid else 0x108,
        pendulum_voltage_mv=1500,
        motor_time_us=motor_time_us,
        motor_angle_rad=motor_filtered,
        motor_valid=motor_valid,
        motor_error=0 if motor_valid else 0x108,
        motor_voltage_mv=1500,
        pendulum_missed_periods=pendulum_missed,
        motor_missed_periods=motor_missed,
        pendulum_raw_angle_rad=pendulum_raw,
        motor_raw_angle_rad=motor_raw,
    )


def make_control(index, current_q_ma=0, current_d_ma=0, missed_periods=0):
    return ControlStatus(
        time_us=100_000 + index * 50_000,
        enabled=1,
        calibrating=0,
        calibrated=1,
        state_ready=1,
        fault=0,
        driver_error=0,
        pendulum_angle_urad=0,
        pendulum_speed_urad_s=0,
        wheel_speed_urad_s=0,
        torque_unm=0,
        target_current_ma=0,
        current_d_ma=current_d_ma,
        current_q_ma=current_q_ma,
        missed_periods=missed_periods,
    )


def make_drive(index, voltage_q_mv=0, voltage_d_mv=0):
    return MotorDriveDiagnostic(
        time_us=100_000 + index * 50_000,
        enable_requested=0,
        enable_level=0,
        duty_a=0,
        duty_b=0,
        duty_c=0,
        voltage_d_mv=voltage_d_mv,
        voltage_q_mv=voltage_q_mv,
        previous_sample_time_us=0,
        previous_angle_urad=0,
        sample_angle_urad=0,
        speed_urad_s=0,
        sample_valid=1,
    )


class SeriesTests(unittest.TestCase):
    def test_series_stats_and_percentile(self):
        stats = series_stats([1, 2, 3, 4])
        self.assertEqual(stats["count"], 4)
        self.assertAlmostEqual(stats["mean"], 2.5)
        self.assertAlmostEqual(stats["std"], math.sqrt(1.25))
        self.assertAlmostEqual(stats["rms"], math.sqrt(7.5))
        self.assertEqual(stats["p2p"], 3)
        self.assertAlmostEqual(stats["median"], 2.5)
        self.assertEqual(series_stats([None, float("nan")])["count"], 0)
        self.assertEqual(percentile([1, 2, 3, 4], .5), 2)
        self.assertEqual(percentile([1, 2, 3, 4], 1.0), 4)
        self.assertIsNone(percentile([], .5))

    def test_noise_metrics_estimate_white_noise(self):
        generator = random.Random(3)
        values = [generator.gauss(0.0, 0.5) for _ in range(4000)]
        metrics = noise_metrics(values)
        self.assertAlmostEqual(metrics["std"], 0.5, delta=0.03)
        self.assertAlmostEqual(metrics["white_noise_rms"], 0.5, delta=0.04)
        self.assertLess(abs(metrics["autocorr_lag1"]), 0.1)
        # Diferenças de ruído branco têm autocorrelação lag-1 perto de -0,5.
        self.assertAlmostEqual(metrics["diff_autocorr_lag1"], -0.5, delta=0.05)

    def test_unwrap_angles_removes_wrap_and_wrapped_difference_is_shortest(self):
        angles = [6.2, 6.25, 0.02, 0.08]
        unwrapped = unwrap_angles(angles)
        self.assertTrue(all(after > before for before, after in zip(unwrapped, unwrapped[1:])))
        self.assertAlmostEqual(unwrapped[2], 6.25 + wrapped_difference(0.02, 6.25), places=9)
        self.assertAlmostEqual(wrapped_difference(0.02, 6.25), 0.0531, places=3)

    def test_interval_metrics_detects_gaps_and_missed_periods(self):
        result = interval_metrics([10_000, 15_000, 20_000, 40_000, 45_000], 5_000)
        self.assertEqual(result["count"], 5)
        self.assertAlmostEqual(result["effective_rate_hz"], 4 / 0.035, places=3)
        self.assertAlmostEqual(result["nominal_rate_hz"], 200.0, places=6)
        self.assertEqual(result["gaps"]["count"], 1)
        self.assertEqual(result["gaps"]["missed_estimate"], 3)
        self.assertEqual(result["interval_us"]["max"], 20_000)

    def test_rate_from_angles_uses_minimal_angular_step(self):
        times = [0, 5_000, 10_000, 15_000]
        angles = [0.0, 0.01, 0.02, 0.03]
        rates = rate_from_angles(times, angles)
        self.assertEqual(len(rates), 3)
        for rate in rates:
            self.assertAlmostEqual(rate, 2.0, places=9)


class JitterTests(unittest.TestCase):
    def test_angle_jitter_uses_encoder_timestamps_and_reports_filter_gain(self):
        generator = random.Random(5)
        raw_values = [1.0 + generator.gauss(0.0, 0.01) for _ in range(400)]
        filtered_values = []
        state = raw_values[0]
        for value in raw_values:
            state += 0.2 * (value - state)
            filtered_values.append(state)
        samples = []
        for index, (raw, filtered) in enumerate(zip(raw_values, filtered_values)):
            stamp = 100_000 + index * 10_000
            # A telemetria repete a mesma aquisição; as métricas contam uma vez.
            samples.append(make_sample(2 * index + 1, stamp + 5_000, stamp, stamp,
                                       raw, filtered, raw, filtered))
            samples.append(make_sample(2 * index + 2, stamp + 10_000, stamp, stamp,
                                       raw, filtered, raw, filtered))
        jitter = angle_jitter(samples, "pendulum")
        self.assertEqual(jitter["samples"], 400)
        self.assertEqual(jitter["difference"]["count"], 400)
        self.assertLess(jitter["filtered"]["std"], jitter["raw"]["std"] / 2)
        self.assertGreater(jitter["white_noise_rms_db"], 3)
        self.assertGreater(jitter["white_noise_rms_reduction"], 0.5)

    def test_summarize_capture_counts_rates_gaps_and_duplicates(self):
        settings = replace(BenchSettings(), telemetry_period_ms=5, pendulum_period_us=10_000,
                           motor_period_us=5_000, control_period_us=5_000)
        samples = []
        for index in range(61):
            time_us = 100_000 + index * 5_000
            samples.append(make_sample(
                index + 1, time_us, 100_000 + (index // 2) * 10_000, time_us,
                0.4, 0.4, 0.0, 0.0,
                pendulum_missed=index // 20, motor_missed=index // 30,
            ))
        controls = [make_control(index, missed_periods=index) for index in range(6)]
        metrics = summarize_capture(samples, controls, settings=settings)
        self.assertAlmostEqual(metrics["telemetry"]["effective_rate_hz"], 200.0, delta=1.0)
        self.assertEqual(metrics["telemetry"]["gaps"]["missed_estimate"], 0)
        self.assertEqual(metrics["encoders"]["pendulum"]["duplicates"], 30)
        self.assertEqual(metrics["encoders"]["pendulum"]["firmware_missed_periods"], 3)
        self.assertEqual(metrics["encoders"]["motor"]["firmware_missed_periods"], 2)
        self.assertAlmostEqual(metrics["control"]["effective_rate_hz"], 20.0, delta=0.5)
        self.assertEqual(metrics["control"]["gaps"]["missed_estimate"], 0)
        self.assertEqual(metrics["control"]["publish_period_us"], 50_000)
        self.assertEqual(metrics["control"]["configured_period_us"], 5_000)
        self.assertEqual(metrics["control"]["firmware_missed_periods"], 5)
        self.assertEqual(metrics["window"]["invalid_samples"], 0)
        self.assertEqual(metrics["ages"]["sample_timeout_ms"], 30.0)

    def test_speed_jitter_derives_constant_wheel_rate(self):
        samples = []
        for index in range(21):
            time_us = 100_000 + index * 5_000
            angle = (0.01 * index) % math.tau
            samples.append(make_sample(index + 1, time_us, time_us, time_us,
                                       angle, angle, angle, angle))
        settings = replace(BenchSettings(), pendulum_period_us=5_000, motor_period_us=5_000)
        metrics = summarize_capture(samples, settings=settings)
        wheel = metrics["speed_jitter"]["wheel_encoder"]
        self.assertAlmostEqual(wheel["mean"], 2.0, places=6)
        self.assertAlmostEqual(wheel["std"], 0.0, places=6)

    def test_diagnostics_report_firmware_timing(self):
        motor_diagnostics = [
            MotorDiagnostic(time_us=100_000 + index * 1_000_000, fault=0, stage=1, error=0,
                            sample_age_us=age, sample_interval_us=5_000,
                            control_interval_us=control_interval, sample_limit_us=30_000,
                            currents_valid=1, phase_a_ua=0, phase_b_ua=0, phase_c_ua=0,
                            current_limit_ua=250_000)
            for index, (age, control_interval) in enumerate(((1_000, 500), (2_500, 700)))
        ]
        systems = [
            SystemDiagnostic(time_us=100_000, reset_reason=1, cpu_0_reset_reason=1,
                             cpu_1_reset_reason=1, free_heap_bytes=200_000,
                             minimum_heap_bytes=minimum_heap, control_stack_free_bytes=3_000,
                             acquisition_stack_free_bytes=2_000, bench_stack_free_bytes=4_000,
                             control_work_us=120, control_work_max_us=180,
                             foc_work_us=90, foc_work_max_us=140)
            for minimum_heap in (180_000, 160_000)
        ]
        metrics = summarize_capture([], motor_diagnostics=motor_diagnostics,
                                    system_diagnostics=systems)
        diagnostics = metrics["diagnostics"]
        self.assertEqual(diagnostics["motor_sample_age_us"]["max"], 2_500)
        self.assertEqual(diagnostics["motor_control_interval_us"]["max"], 700)
        self.assertEqual(diagnostics["motor_fault_frames"], 0)
        self.assertEqual(diagnostics["minimum_heap_bytes"], 160_000)
        self.assertEqual(diagnostics["minimum_stack_free_bytes"], 2_000)
        self.assertEqual(diagnostics["control_work_us"]["max"], 120)
        self.assertEqual(diagnostics["control_work_max_us"], 180)
        self.assertEqual(diagnostics["foc_work_us"]["max"], 90)
        self.assertEqual(diagnostics["foc_work_max_us"], 140)

    def test_driver_noise_uses_control_and_drive_frames(self):
        controls = [make_control(index, current_q_ma=value, current_d_ma=-value)
                    for index, value in enumerate((1, 3, 5, 3, 1))]
        drives = [make_drive(index, voltage_q_mv=value * 10, voltage_d_mv=-value * 10)
                  for index, value in enumerate((1, 3, 5, 3, 1))]
        metrics = summarize_capture([], controls, motor_drives=drives, settings=None)
        self.assertAlmostEqual(metrics["driver_noise"]["current_q_ma"]["std"],
                               math.sqrt(2.24), places=6)
        self.assertAlmostEqual(metrics["driver_noise"]["voltage_q_mv"]["std"],
                               math.sqrt(2.24) * 10, places=6)


class ComparisonTests(unittest.TestCase):
    @staticmethod
    def result(label, filtered_mrad, raw_mrad=None, gain_db=None):
        return {
            "label": label,
            "settings": {"filter_type": 0, "filter_order": 1},
            "metrics": {"angle_jitter": {"pendulum": {
                "raw": {"white_noise_rms": None if raw_mrad is None else raw_mrad / 1000},
                "filtered": {"white_noise_rms": filtered_mrad / 1000},
                "white_noise_rms_db": gain_db,
            }}},
        }

    def test_comparison_table_sorts_and_formats(self):
        results = [
            self.result("ruidoso", 4.0, raw_mrad=8.0, gain_db=6.0),
            self.result("limpo", 1.0, raw_mrad=8.0, gain_db=18.0),
            {"label": "sem dados", "settings": {}, "metrics": {}},
        ]
        table = comparison_table(results, sort_by="pendulum_filtered_mrad")
        self.assertEqual([row["label"] for row in table["rows"]],
                         ["limpo", "ruidoso", "sem dados"])
        text = markdown_table(table["rows"])
        self.assertIn("| Configuração |", text)
        self.assertIn("1.000", text)
        self.assertIn("—", text)
        split = markdown_tables(table["rows"])
        self.assertIn("### Configuração e amostragem", split)
        self.assertIn("### Ruído e jitter", split)
        descending = comparison_table(results, sort_by="pendulum_filtered_mrad",
                                      descending=True)
        self.assertEqual(descending["rows"][0]["label"], "ruidoso")
        self.assertEqual(descending["rows"][-1]["label"], "sem dados")

    def test_sort_rows_keeps_missing_values_last(self):
        rows = [{"label": "a", "value": 2}, {"label": "b"}, {"label": "c", "value": 1}]
        ordered = sort_rows(rows, "value")
        self.assertEqual([row["label"] for row in ordered], ["c", "a", "b"])


if __name__ == "__main__":
    unittest.main()
