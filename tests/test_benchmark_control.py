"""Testes do harness de benchmark de controle com placa sintética."""

import contextlib
import csv
from dataclasses import replace
import io
import json
from pathlib import Path
import tempfile
import unittest

from pendulum_bench.lqr import design_settings
from pendulum_bench.recording import load_recording
from pendulum_bench.settings import BenchSettings, validate_settings
from scripts.benchmark_control import (
    PRESETS, Capture, SyntheticBoard, main, run_capture, run_compare,
)


class SyntheticCaptureTests(unittest.TestCase):
    def test_capture_writes_csv_json_and_metrics(self):
        board = SyntheticBoard()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "captura"
            payload = run_capture(
                label="ocioso", scenario="idle", duration_s=0.5, settle_s=0.1,
                synthetic=True, board=board, output_dir=output,
            )
            self.assertTrue(payload["synthetic"])
            self.assertEqual(payload["scenario"], "idle")
            self.assertEqual(payload["schema"], "benchmark_control/1")
            self.assertIsNotNone(payload["settings"])
            metrics = payload["metrics"]
            self.assertGreater(metrics["telemetry"]["effective_rate_hz"], 150)
            self.assertGreater(metrics["control"]["count"], 3)
            pendulum = metrics["angle_jitter"]["pendulum"]
            self.assertGreater(pendulum["samples"], 10)
            self.assertGreater(pendulum["white_noise_rms_db"], 0)
            self.assertIn("DISABLE", board.commands)
            self.assertGreater(board.heartbeats, 0)

            samples_csv = output / "samples.csv"
            self.assertTrue(samples_csv.exists())
            with samples_csv.open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), payload["capture"]["telemetry_samples"])
            self.assertEqual(len(load_recording(samples_csv).telemetry), len(rows))
            self.assertTrue((output / "control.csv").exists())
            saved = json.loads((output / "capture.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["schema"], payload["schema"])
            self.assertIn("angle_jitter", saved["metrics"])

    def test_capture_applies_settings_overrides_with_set(self):
        board = SyntheticBoard()
        payload = run_capture(
            label="filtro", scenario="idle", duration_s=0.3, settle_s=0.05,
            overrides={"filter_order": 4, "pendulum_filter_cutoff_hz": 15},
            synthetic=True, board=board,
        )
        self.assertEqual(payload["settings"]["filter_order"], 4)
        self.assertEqual(payload["settings"]["pendulum_filter_cutoff_hz"], 15)
        self.assertIn("SET", board.commands)
        self.assertIn("DISABLE", board.commands)

    def test_spin_scenario_sends_motor_command(self):
        board = SyntheticBoard()
        payload = run_capture(
            label="giro", scenario="spin", duration_s=0.4, settle_s=0.1,
            speed_rad_s=10.0, synthetic=True, board=board,
        )
        self.assertEqual(payload["scenario"], "spin")
        self.assertIn("MOTOR", board.commands)
        self.assertEqual(payload["actions"][0]["action"], "MOTOR")
        self.assertEqual(payload["actions"][0]["status"], "OK")
        wheel = payload["metrics"]["speed_jitter"]["wheel_control"]
        self.assertGreater(wheel["std"], 0)
        self.assertAlmostEqual(wheel["mean"], 10.0, delta=1.0)

    def test_lqr_scenario_enables_control(self):
        board = SyntheticBoard()
        payload = run_capture(label="lqr", scenario="lqr", duration_s=0.3, settle_s=0.1,
                              synthetic=True, board=board)
        self.assertIn("ENABLE", board.commands)
        self.assertEqual(payload["actions"][0]["action"], "ENABLE")
        self.assertGreater(payload["metrics"]["control"]["enabled_fraction"], 0.5)

    def test_spin_without_torque_constant_fails_and_still_disables(self):
        board = SyntheticBoard(settings=replace(BenchSettings(), torque_constant_unm_a=0))
        with self.assertRaises(RuntimeError) as context:
            run_capture(label="giro", scenario="spin", duration_s=0.2, settle_s=0.0,
                        synthetic=True, board=board)
        self.assertIn("torque_constant", str(context.exception))
        self.assertIn("DISABLE", board.commands)

    def test_invalid_override_is_rejected_before_connecting(self):
        board = SyntheticBoard()
        with self.assertRaises(ValueError):
            run_capture(label="filtro", scenario="idle", duration_s=0.2,
                        overrides={"filter_order": 11}, synthetic=True, board=board)
        self.assertEqual(board.commands, [])

    def test_burst_capture_writes_csv_summary_and_restores_telemetry(self):
        board = SyntheticBoard()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "burst"
            payload = run_capture(
                label="rajada", scenario="spin", duration_s=0.5, settle_s=0.1,
                speed_rad_s=10.0, synthetic=True, board=board, output_dir=output, burst=True,
            )
            self.assertIn("BURST", board.commands)
            summary = payload["burst"]
            self.assertIsNotNone(summary)
            self.assertGreater(summary["count"], 100)
            self.assertGreater(summary["effective_rate_hz"], 1000)
            self.assertEqual(summary["sequence_gaps"], 0)
            self.assertEqual(payload["capture"]["burst_frames"], summary["count"])
            burst_csv = output / "burst.csv"
            self.assertTrue(burst_csv.exists())
            with burst_csv.open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), summary["count"])
            self.assertEqual(set(rows[0]), {
                "sequence", "time_us", "current_q_ma", "speed_mrad_s", "torque_unm"})
            saved = json.loads((output / "capture.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["burst"]["count"], summary["count"])
            # Telemetria de ângulos suspensa durante a rajada e restaurada no fim.
            self.assertEqual(board.settings.telemetry_enabled, 1)
            self.assertLessEqual(payload["capture"]["telemetry_samples"], 1)

    def test_cli_capture_synthetic_writes_report(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "cli"
            with contextlib.redirect_stdout(io.StringIO()), \
                    contextlib.redirect_stderr(io.StringIO()):
                main(["capture", "--synthetic", "--scenario", "idle", "--duration", "0.3",
                      "--settle", "0.05", "--output", str(output)])
            self.assertTrue((output / "capture.json").exists())
            self.assertTrue((output / "samples.csv").exists())


class CompareTests(unittest.TestCase):
    def test_compare_runs_configurations_and_sorts_table(self):
        board = SyntheticBoard()
        configs = [
            {"label": "ordem 1", "settings": {"filter_order": 1}},
            {"label": "ordem 6", "settings": {"filter_order": 6}},
        ]
        with tempfile.TemporaryDirectory() as directory:
            report = run_compare(
                configs=configs, scenario="idle", duration_s=0.3, settle_s=0.05,
                synthetic=True, board=board, output_dir=Path(directory),
                sort_by="pendulum_filtered_mrad",
            )
            self.assertEqual(len(report["runs"]), 2)
            self.assertEqual(len(report["rows"]), 2)
            values = [row["pendulum_filtered_mrad"] for row in report["rows"]]
            self.assertEqual(values, sorted(values))
            for run in report["runs"]:
                directory_path = Path(run["directory"])
                self.assertTrue((directory_path / "capture.json").exists())
                self.assertTrue((directory_path / "samples.csv").exists())
            self.assertTrue((Path(directory) / "comparison.json").exists())
            markdown = (Path(directory) / "comparison.md").read_text(encoding="utf-8")
            self.assertIn("| Configuração |", markdown)
            self.assertIn("### Configuração e amostragem", markdown)
            self.assertIn("### Ruído e jitter", markdown)
            self.assertIn("ordem 1", markdown)
            self.assertIn("ordem 6", markdown)
            self.assertGreaterEqual(board.commands.count("SET"), 2)
            self.assertGreaterEqual(board.commands.count("DISABLE"), 2)

    def test_capture_keeps_cumulative_dropped_counter(self):
        # ''dropped_samples'' da sessão é cumulativo desde a conexão; o capture
        # deve guardar o maior valor lido, não somar a cada poll.
        class State:
            samples = ()
            burst_samples = ()
            control_status = None
            motor_drive = None
            motor_diagnostic = None
            current_sense = None
            system_diagnostic = None

            def __init__(self, dropped):
                self.dropped_samples = dropped

        capture = Capture()
        for dropped in (0, 0, 3, 7, 7):
            capture.absorb(State(dropped))
        self.assertEqual(capture.dropped_samples, 7)

    def test_presets_are_valid_with_default_settings(self):
        for configs in PRESETS.values():
            for config in configs:
                validate_settings(replace(BenchSettings(), **config["settings"]))

    def test_lqr_preset_gains_match_the_validated_model(self):
        # Os ganhos dos presets precisam acompanhar o modelo e os pesos do
        # conjunto validado; sem isso a placa é medida com outra sintonia.
        model_path = (Path(__file__).resolve().parents[1] / "docs" / "measurements"
                      / "lqr_model_2026-11-03.json")
        model = json.loads(model_path.read_text(encoding="utf-8"))
        validated = model["latest_validated_analog"]
        base = dict(model, state_weights=validated["state_weights"],
                    torque_weight=validated["torque_weight"])
        expected = {}
        for period_us in (5000, 2000, 1000, 500, 250):
            design = design_settings(dict(base, control_period_us=period_us))
            expected[period_us] = (design["lqr_angle_gain_micro"],
                                   design["lqr_pendulum_rate_gain_micro"],
                                   design["lqr_wheel_rate_gain_micro"])
        for preset in ("lqr-rates", "candidatos"):
            for config in PRESETS[preset]:
                settings = config["settings"]
                period_us = settings.get("control_period_us")
                if period_us is None:
                    continue
                with self.subTest(preset=preset, label=config["label"]):
                    gains = (settings["lqr_angle_gain_micro"],
                             settings["lqr_pendulum_rate_gain_micro"],
                             settings["lqr_wheel_rate_gain_micro"])
                    self.assertEqual(gains, expected[period_us])
        # O envio de 2 ms é o que permite a captura enxergar a aquisição de 2 ms.
        for label in ("D aquisição 2 ms + 500 Hz", "E aquisição 2 ms + 1 kHz"):
            config = next(config for config in PRESETS["candidatos"]
                          if config["label"] == label)
            self.assertEqual(config["settings"]["telemetry_period_ms"], 2)


if __name__ == "__main__":
    unittest.main()
