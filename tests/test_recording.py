"""Leitura de CSV antigo e dos registros ricos JSON/JSON.GZ existentes."""

import csv
from dataclasses import asdict
import gzip
import json
from pathlib import Path
import tempfile
import unittest

from pendulum_bench import CSV_COLUMNS, TelemetrySample
from pendulum_bench.control import ControlStatus
from pendulum_bench.recording import load_recording
from pendulum_bench.settings import BenchSettings


ROOT = Path(__file__).resolve().parents[1]
REAL_RICH = ROOT / "docs/measurements/current_stop_lift_2026-11-04.json"
REAL_GZIP = ROOT / "docs/measurements/balance_adaptation_2026-11-03.json.gz"


def telemetry_values(index, time_us, angle_rad=0.02):
    return dict(
        sequence=100 + index, sample_sequence=200 + index, time_us=time_us,
        read_mode="ANALOG", pendulum_time_us=time_us - 100,
        pendulum_angle_rad=angle_rad, pendulum_valid=True, pendulum_error=0,
        pendulum_voltage_mv=950, motor_time_us=time_us - 200,
        motor_angle_rad=0.01, motor_valid=True, motor_error=0, motor_voltage_mv=400,
        pendulum_missed_periods=0, motor_missed_periods=0,
        pendulum_raw_angle_rad=angle_rad, motor_raw_angle_rad=0.01,
        pendulum_i2c_time_us=time_us - 50, pendulum_i2c_angle_rad=angle_rad,
        pendulum_i2c_valid=True, pendulum_i2c_error=0,
        motor_i2c_time_us=time_us - 60, motor_i2c_angle_rad=0.01,
        motor_i2c_valid=True, motor_i2c_error=0,
        pendulum_i2c_magnet_status=103, motor_i2c_magnet_status=103,
    )


def control_values(time_us, torque_unm=1000, current_q_ma=200):
    return dict(time_us=time_us, enabled=1, calibrating=0, calibrated=1,
                state_ready=1, fault=0, driver_error=0, pendulum_angle_urad=20000,
                pendulum_speed_urad_s=1000, wheel_speed_urad_s=-30000,
                torque_unm=torque_unm, target_current_ma=200, current_d_ma=0,
                current_q_ma=current_q_ma, missed_periods=0)


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        writer.writerows(rows)


class CsvRecordingTests(unittest.TestCase):
    def test_old_csv_reconstructs_angles_and_explicitly_has_no_control(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.csv"
            write_csv(path, [telemetry_values(0, 1000, .01),
                             telemetry_values(1, 2000, .02)])
            recording = load_recording(path)
        self.assertEqual(recording.format, "csv")
        self.assertEqual(len(recording.telemetry), 2)
        self.assertIsNone(recording.settings)
        self.assertEqual(recording.controls, ())
        self.assertFalse(recording.has_control)
        self.assertEqual(recording.telemetry[1].pendulum_angle_rad, .02)
        self.assertEqual(recording.events[0].kind, "telemetry")
        self.assertEqual(recording.duration_us, 1000)

    def test_invalid_csv_rows_are_preserved_for_the_twin_to_qualify(self):
        values = telemetry_values(0, 1000)
        values["pendulum_angle_rad"] = 6.5
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "invalid.csv"
            write_csv(path, [values])
            recording = load_recording(path)
        self.assertEqual(recording.invalid_frames, 1)
        self.assertIsInstance(recording.telemetry[0], TelemetrySample)

    def test_empty_optional_csv_fields_use_explicit_defaults(self):
        values = telemetry_values(0, 1000)
        for name in ("pendulum_raw_angle_rad", "motor_raw_angle_rad",
                     "pendulum_i2c_time_us", "pendulum_i2c_angle_rad",
                     "pendulum_i2c_valid", "pendulum_i2c_error",
                     "motor_i2c_time_us", "motor_i2c_angle_rad",
                     "motor_i2c_valid", "motor_i2c_error",
                     "pendulum_i2c_magnet_status", "motor_i2c_magnet_status"):
            values.pop(name)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "old.csv"
            write_csv(path, [values])
            recording = load_recording(path)
        sample = recording.telemetry[0]
        self.assertIsNone(sample.pendulum_raw_angle_rad)
        self.assertIsNone(sample.motor_raw_angle_rad)
        self.assertEqual(sample.pendulum_i2c_error, 0x103)
        self.assertEqual(sample.pendulum_i2c_magnet_status, -1)

    def test_missing_csv_columns_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "missing.csv"
            path.write_text("sequence,time_us\n1,1000\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_recording(path)


class RichRecordingTests(unittest.TestCase):
    def test_clock_reset_is_rejected_before_json_time_sorting(self):
        payload = {"telemetry": [telemetry_values(index, time_us)
                                 for index, time_us in enumerate((100000, 200000, 10000, 20000))]}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "reset.json"
            path.write_text(json.dumps(payload), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "reinício do relógio"):
                load_recording(path)

    def payload(self):
        return {
            "timestamp_utc": "2026-11-04T12:00:00+00:00",
            "model_source": "docs/measurements/lqr_model_2026-11-03.json",
            "telemetry": [telemetry_values(0, 1000, .01),
                          telemetry_values(1, 2000, .02)],
            "control_states": [control_values(1000), control_values(2000)],
            # Chave de registro antigo: tolerada, mas não vira evento nem metadado.
            "bridge_states": [{"time_us": 1000, "duty_a": 10}],
            "latest": {
                "SettingsReply": {"action": "STATUS", "request_id": None,
                                  "status": "OK", "settings": asdict(BenchSettings())},
                "TelemetrySample": telemetry_values(1, 2000, .02),
            },
        }

    def test_json_reconstructs_settings_dataclasses_and_events_by_time(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.json"
            path.write_text(json.dumps(self.payload()), encoding="utf-8")
            recording = load_recording(path)
        self.assertEqual(recording.format, "json")
        self.assertEqual(recording.settings, BenchSettings())
        self.assertIsInstance(recording.telemetry[0], TelemetrySample)
        self.assertIsInstance(recording.controls[0], ControlStatus)
        self.assertTrue(recording.has_control)
        self.assertEqual([event.time_us for event in recording.events], [1000, 1000, 2000, 2000])
        self.assertEqual(len(recording.events), 4)
        self.assertEqual(recording.events[0].kind, "telemetry")
        self.assertEqual(recording.events[-1].kind, "control")
        self.assertEqual(recording.telemetry[-1].pendulum_angle_rad, .02)
        self.assertNotIn("bridge_states", recording.metadata)

    def test_gzip_is_detected_by_content_and_reads_same_payload(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.json.gz"
            with gzip.open(path, "wt", encoding="utf-8") as stream:
                json.dump(self.payload(), stream)
            recording = load_recording(path)
        self.assertEqual(recording.format, "json_gz")
        self.assertEqual(len(recording.telemetry), 2)
        self.assertEqual(len(recording.controls), 2)
        self.assertEqual(recording.settings, BenchSettings())

    def test_trial_payload_is_selected_and_latest_is_kept_when_lists_are_empty(self):
        payload = {
            "trials": [
                {"timestamp_utc": "a", "settings_trial": asdict(BenchSettings())},
                {"timestamp_utc": "b", "settings_trial": asdict(BenchSettings()),
                 "control_frames": [control_values(5000)],
                 "activation_sample": telemetry_values(0, 5000),
                 "latest": {"ControlStatus": control_values(5000)}},
            ],
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trials.json"
            path.write_text(json.dumps(payload), encoding="utf-8")
            recording = load_recording(path)
        self.assertEqual(recording.selected_trial, 1)
        self.assertEqual(len(recording.telemetry), 1)
        self.assertEqual(len(recording.controls), 1)
        self.assertEqual(recording.settings, BenchSettings())

    def test_explicit_trial_selection_reports_count_and_rejects_invalid_index(self):
        payload = {
            "timestamp_utc": "root-timestamp",
            "model_source": "docs/measurements/lqr_model_2026-11-03.json",
            "trials": [
                {"timestamp_utc": "trial-0",
                 "settings_trial": asdict(BenchSettings()),
                 "telemetry": [telemetry_values(0, 1000, .01)]},
                {"timestamp_utc": "trial-1",
                 "settings_trial": asdict(BenchSettings()),
                 "telemetry": [telemetry_values(0, 2000, .02)]},
            ],
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trials.json"
            path.write_text(json.dumps(payload), encoding="utf-8")
            first = load_recording(path, trial=0)
            second = load_recording(path, trial=1)
            with self.assertRaises(ValueError) as raised:
                load_recording(path, trial=2)
            with self.assertRaises(ValueError):
                load_recording(path, trial=-1)
        self.assertEqual(first.selected_trial, 0)
        self.assertEqual(second.selected_trial, 1)
        self.assertEqual(first.trial_count, 2)
        self.assertEqual(second.trial_count, 2)
        self.assertAlmostEqual(first.telemetry[0].pendulum_angle_rad, .01)
        self.assertAlmostEqual(second.telemetry[0].pendulum_angle_rad, .02)
        self.assertEqual(first.metadata["model_source"],
                         "docs/measurements/lqr_model_2026-11-03.json")
        self.assertIn("trial", str(raised.exception))
        self.assertIn("2", str(raised.exception))

    def test_trial_inherits_root_metadata_and_missing_settings_are_reported(self):
        payload = {
            "timestamp_utc": "root-timestamp",
            "model_source": "root-model.json",
            "duration_s": 1.5,
            "trials": [{
                "timestamp_utc": "trial-timestamp",
                # Ajustes parciais: os demais campos não foram medidos.
                "settings_trial": {"read_mode": "ANALOG", "torque_limit_unm": 12345},
                "telemetry": [telemetry_values(0, 1000, .01)],
            }],
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "partial.json"
            path.write_text(json.dumps(payload), encoding="utf-8")
            recording = load_recording(path)
        self.assertEqual(recording.trial_count, 1)
        self.assertEqual(recording.selected_trial, 0)
        self.assertEqual(recording.metadata["model_source"], "root-model.json")
        self.assertEqual(recording.metadata["timestamp_utc"], "root-timestamp")
        self.assertEqual(recording.metadata["trial_timestamp_utc"], "trial-timestamp")
        self.assertEqual(recording.settings.torque_limit_unm, 12345)
        self.assertIn("torque_limit_unm", recording.settings_present_fields)
        self.assertNotIn("torque_limit_unm", recording.settings_missing_fields)
        self.assertIn("pendulum_zero_mdeg", recording.settings_missing_fields)
        self.assertTrue(any("não medidos" in warning for warning in recording.warnings))

    def test_truncated_json_and_gzip_are_rejected_with_clear_message(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            truncated_json = directory / "truncated.json"
            truncated_json.write_text('{"trials": [', encoding="utf-8")
            with self.assertRaises(ValueError) as plain:
                load_recording(truncated_json)
            self.assertIn("JSON", str(plain.exception))

            truncated_gzip = directory / "truncated.json.gz"
            with gzip.open(truncated_gzip, "wt", encoding="utf-8") as stream:
                json.dump({"trials": []}, stream)
            content = truncated_gzip.read_bytes()
            truncated_gzip.write_bytes(content[:len(content) // 2])
            with self.assertRaises(ValueError) as compressed:
                load_recording(truncated_gzip)
            self.assertIn("JSON", str(compressed.exception))

    def test_real_rich_json_has_angles_controls_and_settings(self):
        recording = load_recording(REAL_RICH)
        self.assertEqual(recording.format, "json")
        self.assertEqual(len(recording.telemetry), 1194)
        self.assertEqual(len(recording.controls), 120)
        self.assertIsInstance(recording.settings, BenchSettings)
        self.assertEqual(recording.settings.read_mode, "ANALOG")
        self.assertEqual(recording.invalid_frames, 0)
        # A ponte e o modelo de origem saíram do registro: não há consumidor.
        self.assertFalse(hasattr(recording, "bridges"))
        self.assertFalse(hasattr(recording, "model_source"))
        self.assertEqual(recording.trial_count, 1)
        self.assertIsNone(recording.selected_trial)

    def test_real_gzip_trial_is_selected_without_dropping_control_frames(self):
        recording = load_recording(REAL_GZIP)
        self.assertEqual(recording.format, "json_gz")
        self.assertIsNotNone(recording.selected_trial)
        self.assertGreaterEqual(recording.trial_count, 2)
        self.assertGreater(len(recording.controls), 1000)
        self.assertGreater(len(recording.balances), 1000)
        self.assertIsInstance(recording.settings, BenchSettings)

    def test_unknown_extension_or_missing_time_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.txt"
            path.write_text("{}", encoding="utf-8")
            with self.assertRaises(ValueError):
                load_recording(path)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "broken.json"
            path.write_text(json.dumps({"telemetry": [{"pendulum_angle_rad": 0}]}),
                            encoding="utf-8")
            with self.assertRaises(ValueError):
                load_recording(path)


if __name__ == "__main__":
    unittest.main()
