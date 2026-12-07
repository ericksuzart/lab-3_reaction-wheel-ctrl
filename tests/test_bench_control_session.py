"""Testes do runner de sessão de bancada com a placa sintética (sem hardware)."""

import contextlib
from dataclasses import replace
import io
import json
import math
from pathlib import Path
import tempfile
import unittest

from pendulum_bench.control import BurstSample
from pendulum_bench.protocol import MSG_BURST, frame_message
from pendulum_bench.settings import BenchSettings
from pendulum_bench.telemetry import TelemetrySample
from pendulum_bench.telemetry_bp import BurstTelemetry
from scripts.bench_control_session import (
    BAND_KEYS, STEPS, _i2c_cadence, _parse_raw_burst, _parse_steps,
    _raw_burst_capture, _select_configs, _validate_session_args, analyze_burst,
    burst_band_deltas, build_report_markdown, main, run_session,
)
from scripts.benchmark_control import PRESETS, SyntheticBoard


def burst_frames(tones, duration_s=2.0, rate_hz=2000.0, *, sequence_start=1,
                 time_start_us=0):
    """Rajada sintética com tons conhecidos na corrente de quadratura."""
    count = int(round(duration_s * rate_hz))
    frames = []
    for index in range(count):
        time_s = index / rate_hz
        value = sum(amplitude * math.sin(math.tau * frequency * time_s)
                    for frequency, amplitude in tones)
        frames.append(BurstSample(
            sequence=sequence_start + index,
            time_us=(time_start_us + int(round(index * 1e6 / rate_hz))) & 0xFFFFFFFF,
            current_q_ma=round(value),
            speed_mrad_s=0,
            torque_unm=0,
        ))
    return frames


def telemetry_sample(index, acquisition_us, i2c_us, i2c_valid=True):
    return TelemetrySample(
        sequence=index,
        sample_sequence=index,
        time_us=acquisition_us + 500,
        read_mode="ANALOG",
        pendulum_time_us=acquisition_us,
        pendulum_angle_rad=1.0,
        pendulum_valid=True,
        pendulum_error=0,
        pendulum_voltage_mv=1500,
        motor_time_us=acquisition_us,
        motor_angle_rad=1.0,
        motor_valid=True,
        motor_error=0,
        motor_voltage_mv=1500,
        pendulum_missed_periods=0,
        motor_missed_periods=0,
        pendulum_raw_angle_rad=1.0,
        motor_raw_angle_rad=1.0,
        pendulum_i2c_time_us=i2c_us if i2c_valid else 0,
        pendulum_i2c_angle_rad=1.0,
        pendulum_i2c_valid=i2c_valid,
        pendulum_i2c_error=0 if i2c_valid else 0x103,
        pendulum_i2c_magnet_status=0x20 if i2c_valid else -1,
    )


class SpectrumTests(unittest.TestCase):
    def test_band_rms_recovers_known_tones(self):
        frames = burst_frames(((200.0, 100.0), (50.0, 40.0)))
        analysis = analyze_burst(frames)
        self.assertEqual(analysis["count"], 4000)
        self.assertAlmostEqual(analysis["rate_hz"], 2000.0, delta=1.0)
        self.assertAlmostEqual(analysis["expected_rate_hz"], 2000.0, delta=0.01)
        self.assertAlmostEqual(analysis["duration_s"], 2.0, delta=0.01)
        self.assertEqual(analysis["sequence_gaps"], 0)
        self.assertEqual(len(analysis["segments"]), 1)
        self.assertTrue(analysis["segments"][0]["usable"])
        self.assertEqual(analysis["spectrum"]["segment"], 1)
        self.assertEqual(analysis["spectrum"]["count"], 4000)
        self.assertEqual(analysis["warnings"], [])
        bands = analysis["series"]["current_q_ma"]["bands"]
        self.assertEqual(set(bands), set(BAND_KEYS))
        self.assertAlmostEqual(bands["150-250"], 100.0 / math.sqrt(2), delta=3.0)
        self.assertAlmostEqual(bands["0-100"], 40.0 / math.sqrt(2), delta=3.0)
        self.assertLess(bands["350-450"], 1.0)
        peaks = analysis["series"]["current_q_ma"]["peaks"]
        self.assertTrue(any(abs(frequency - 200.0) < 10.0 for frequency, _amplitude in peaks))

    def test_burst_band_deltas_compare_amplitudes(self):
        reference = {"label": "A", "analysis": analyze_burst(
            burst_frames(((200.0, 100.0),), duration_s=1.0))}
        quieter = {"label": "B", "analysis": analyze_burst(
            burst_frames(((200.0, 50.0),), duration_s=1.0))}
        deltas = burst_band_deltas([reference, quieter], "A")
        self.assertNotIn("A", deltas)
        self.assertAlmostEqual(deltas["B"]["current_q_ma"]["150-250"], -6.02, delta=0.3)

    def test_burst_sequence_gaps_are_counted(self):
        frames = burst_frames(((200.0, 10.0),), duration_s=1.0)
        frames = [frame for index, frame in enumerate(frames) if index not in (100, 101)]
        analysis = analyze_burst(frames)
        self.assertEqual(analysis["sequence_gaps"], 2)
        self.assertGreater(analysis["gap_fraction"], 0)
        # A lacuna divide o trecho; o espectro usa a maior parte contínua.
        self.assertEqual(len(analysis["segments"]), 2)
        self.assertFalse(analysis["segments"][0]["usable"])
        self.assertEqual(analysis["spectrum"]["segment"], 2)

    def test_burst_gap_splits_halves_before_fft(self):
        first = burst_frames(((50.0, 100.0),), duration_s=1.2)
        # Segunda metade com outro tom e sequência pulada: concatenar as duas
        # metades na FFT inventaria um espectro que a captura não mediu.
        second = burst_frames(((400.0, 100.0),), duration_s=0.8,
                              sequence_start=len(first) + 2,
                              time_start_us=int(round(1.2e6)))
        analysis = analyze_burst(first + second)
        self.assertEqual(analysis["count"], 4000)
        self.assertEqual(analysis["sequence_gaps"], 1)
        self.assertEqual(len(analysis["segments"]), 2)
        self.assertEqual(analysis["spectrum"]["segment"], 1)
        self.assertEqual(analysis["spectrum"]["count"], len(first))
        bands = analysis["series"]["current_q_ma"]["bands"]
        self.assertAlmostEqual(bands["0-100"], 100.0 / math.sqrt(2), delta=3.0)
        self.assertLess(bands["350-450"], 1.0)
        peaks = analysis["series"]["current_q_ma"]["peaks"]
        self.assertTrue(any(abs(frequency - 50.0) < 10.0
                            for frequency, _amplitude in peaks))
        self.assertFalse(any(abs(frequency - 400.0) < 10.0
                             for frequency, _amplitude in peaks))
        # Se as metades fossem emendadas sem lacuna, a FFT mostraria os dois tons.
        spliced = first + [replace(frame, sequence=len(first) + 1 + index)
                           for index, frame in enumerate(second)]
        joined = analyze_burst(spliced)
        self.assertEqual(len(joined["segments"]), 1)
        joined_peaks = joined["series"]["current_q_ma"]["peaks"]
        self.assertTrue(any(abs(frequency - 50.0) < 10.0
                            for frequency, _amplitude in joined_peaks))
        self.assertTrue(any(abs(frequency - 400.0) < 10.0
                            for frequency, _amplitude in joined_peaks))

    def test_burst_timestamp_jump_splits_segment(self):
        frames = burst_frames(((200.0, 10.0),), duration_s=1.0)
        split = 1200
        shifted = frames[:split] + [replace(frame, time_us=frame.time_us + 100_000)
                                    for frame in frames[split:]]
        analysis = analyze_burst(shifted)
        self.assertEqual(analysis["sequence_gaps"], 0)
        self.assertEqual(len(analysis["segments"]), 2)
        self.assertEqual(analysis["spectrum"]["segment"], 1)
        self.assertAlmostEqual(analysis["duration_s"], 1.1, delta=0.01)

    def test_burst_clock_wrap_keeps_continuity(self):
        frames = burst_frames(((50.0, 100.0),))
        shift = (1 << 32) - 500_000
        wrapped = [replace(frame, time_us=(frame.time_us + shift) & 0xFFFFFFFF)
                   for frame in frames]
        self.assertGreater(wrapped[0].time_us, wrapped[-1].time_us)
        analysis = analyze_burst(wrapped)
        self.assertEqual(analysis["count"], 4000)
        self.assertEqual(len(analysis["segments"]), 1)
        self.assertEqual(analysis["spectrum"]["segment"], 1)
        self.assertAlmostEqual(analysis["rate_hz"], 2000.0, delta=1.0)
        self.assertAlmostEqual(analysis["duration_s"], 2.0, delta=0.01)
        bands = analysis["series"]["current_q_ma"]["bands"]
        self.assertAlmostEqual(bands["0-100"], 100.0 / math.sqrt(2), delta=3.0)

    def test_burst_without_usable_segment_keeps_capture_totals(self):
        frames = burst_frames(((200.0, 10.0),), duration_s=0.5)
        del frames[333]
        del frames[665]  # três trechos menores que a duração mínima da FFT
        analysis = analyze_burst(frames)
        self.assertEqual(analysis["count"], len(frames))
        self.assertEqual(analysis["count"], 998)
        self.assertAlmostEqual(analysis["duration_s"], 0.5, delta=0.01)
        self.assertEqual(len(analysis["segments"]), 3)
        self.assertIsNone(analysis["spectrum"])
        self.assertEqual(analysis["series"], {})


class CadenceTests(unittest.TestCase):
    def test_i2c_cadence_counts_repeats_per_acquisition(self):
        samples = []
        for index in range(40):
            acquisition_us = 100_000 + index * 10_000
            i2c_us = 100_000 + (index // 4) * 40_000
            sample = telemetry_sample(index + 1, acquisition_us, i2c_us)
            # A telemetria repete a mesma aquisição; o cadência deduplica.
            samples.append(sample)
            samples.append(sample)
        cadence = _i2c_cadence(samples, "pendulum")
        self.assertEqual(cadence["median_repeats"], 4.0)
        self.assertAlmostEqual(cadence["valid_fraction"], 1.0)


class BurstRateTests(unittest.TestCase):
    def test_bimodal_timestamps_keep_two_khz_cadence(self):
        frames = []
        time_us = 1_000_000
        for index in range(4000):
            frames.append(BurstSample(
                sequence=1 + index,
                time_us=time_us & 0xFFFFFFFF,
                current_q_ma=0,
                speed_mrad_s=0,
                torque_unm=0,
            ))
            time_us += 429 if index % 2 == 0 else 571
        analysis = analyze_burst(frames)
        self.assertEqual(analysis["count"], 4000)
        self.assertEqual(analysis["sequence_gaps"], 0)
        self.assertAlmostEqual(analysis["rate_hz"], 2000.0, delta=0.1)
        self.assertAlmostEqual(analysis["duration_s"], 2.0, delta=0.01)
        self.assertEqual(len(analysis["segments"]), 1)
        self.assertFalse(any("Cadência" in warning for warning in analysis["warnings"]))


class RawBurstCaptureTests(unittest.TestCase):
    def test_raw_capture_decodes_all_frames_after_a_burst(self):
        payloads = []
        for index in range(4000):
            message = BurstTelemetry(
                sequence=1 + index,
                time_us=(1_000_000 + index * 500) & 0xFFFFFFFF,
                current_q_ma=100,
                speed_mrad_s=0,
                torque_unm=0,
            )
            payloads.append(bytes(message.encode()))
        raw = b"".join(frame_message(MSG_BURST, payload) for payload in payloads)

        class FakeConnection:
            def __init__(self):
                self.written = bytearray()
                self.reads = 0

            def write(self, data):
                self.written.extend(data)
                return len(data)

            def read(self, size):
                self.reads += 1
                return raw if self.reads == 1 else b""

            def close(self):
                pass

        connection = FakeConnection()
        captured = _raw_burst_capture(
            "fake", duration_s=0.05,
            open_connection=lambda port, baud: connection,
        )
        self.assertEqual(captured, raw)
        self.assertTrue(connection.written)
        samples = _parse_raw_burst(captured)
        self.assertEqual(len(samples), 4000)
        self.assertEqual((samples[0].sequence, samples[-1].sequence), (1, 4000))
        analysis = analyze_burst(samples)
        self.assertEqual(analysis["count"], 4000)
        self.assertEqual(analysis["sequence_gaps"], 0)
        self.assertAlmostEqual(analysis["rate_hz"], 2000.0, delta=0.1)


class SessionTests(unittest.TestCase):
    def test_verify_reports_protocol_settings_and_p7_work_times(self):
        board = SyntheticBoard()
        initial_settings = board.settings
        results = run_session(steps=["verify"], synthetic=True, board=board)
        verify = results["verify"]
        self.assertEqual(results["schema"], "bench_control_session/1")
        self.assertTrue(verify["telemetry_ok"])
        self.assertEqual(verify["reset_reason"], "energização")
        system = verify["system_diagnostic"]
        self.assertEqual(system["control_work_us"], 120)
        self.assertEqual(system["control_work_max_us"], 180)
        self.assertEqual(system["foc_work_us"], 90)
        self.assertEqual(system["foc_work_max_us"], 140)
        self.assertEqual(verify["settings"]["control_period_us"], 5000)
        self.assertEqual(board.settings, initial_settings)
        self.assertIn("DISABLE", board.commands)

    def test_report_synthetic_generates_markdown_and_json(self):
        board = SyntheticBoard()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "sessao"
            results = run_session(
                steps=["verify", "baseline", "report"], synthetic=True, board=board,
                output_dir=output, baseline_duration_s=0.4, settle_s=0.05,
            )
            self.assertTrue((output / "results.json").exists())
            self.assertTrue((output / "RELATORIO.md").exists())
            saved = json.loads((output / "results.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["schema"], "bench_control_session/1")
            self.assertIn("verify", saved)
            self.assertEqual(len(saved["baseline"]), 1)
            baseline_dir = Path(saved["baseline"][0]["directory"])
            self.assertTrue((baseline_dir / "capture.json").exists())
            self.assertTrue((baseline_dir / "samples.csv").exists())
            markdown = (output / "RELATORIO.md").read_text(encoding="utf-8")
            for heading in ("# Sessão de bancada pós-flash",
                            "## 1. Verificação", "## 2. Baseline",
                            "## 3. Candidatos", "## 4. Rajada",
                            "## 5. Taxa do LQR", "## 6. Trabalho no alvo",
                            "## 7. Segurança"):
                self.assertIn(heading, markdown)
            self.assertEqual(results["errors"], [])

    def test_candidates_synthetic_runs_preset_and_restores_settings(self):
        board = SyntheticBoard()
        initial_settings = board.settings
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "sessao"
            results = run_session(
                steps=["verify", "candidates", "report"], synthetic=True, board=board,
                output_dir=output, candidates_duration_s=0.3, settle_s=0.05,
                candidates_configs="A atual (NVS),B controle 500 Hz",
            )
            candidates = results["candidates"]
            self.assertEqual([run["label"] for run in candidates["runs"]],
                             ["A atual (NVS)", "B controle 500 Hz"])
            self.assertTrue((output / "candidates" / "comparison.json").exists())
            self.assertTrue((output / "candidates" / "comparison.md").exists())
            for run in candidates["runs"]:
                self.assertTrue((Path(run["directory"]) / "capture.json").exists())
            self.assertGreaterEqual(board.commands.count("SET"), 2)
            self.assertEqual(board.settings, initial_settings)
            self.assertIn("DISABLE", board.commands)

    def test_rates_synthetic_tables_restore_settings_and_report_section(self):
        board = SyntheticBoard()
        initial_settings = board.settings
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "sessao"
            results = run_session(
                steps=["verify", "rates", "report"], synthetic=True, board=board,
                output_dir=output, rates_duration_s=1.2, settle_s=0.05,
            )
            rates = results["rates"]
            preset = PRESETS["lqr-rates"]
            self.assertEqual([run["label"] for run in rates["runs"]],
                             [config["label"] for config in preset])
            self.assertEqual([row["control_period_us"] for row in rates["rows"]],
                             [5000, 2000, 1000, 500, 250])
            self.assertEqual([round(row["lqr_rate_hz"]) for row in rates["rows"]],
                             [200, 500, 1000, 2000, 4000])
            self.assertEqual([row["missed_periods"] for row in rates["rows"]],
                             [0, 0, 0, 0, 0])
            # A placa sintética publica control_interval_us = control_period_us.
            for row in rates["rows"]:
                self.assertAlmostEqual(row["tick_rate_hz"], row["lqr_rate_hz"], delta=1.0)
            self.assertTrue((output / "rates" / "table.md").exists())
            self.assertTrue((output / "rates" / "results.json").exists())
            for run in rates["runs"]:
                self.assertTrue((Path(run["directory"]) / "capture.json").exists())
            markdown = (output / "RELATORIO.md").read_text(encoding="utf-8")
            self.assertIn("## 5. Taxa do LQR", markdown)
            self.assertIn("LQR 1 kHz", markdown)
            self.assertIn("LQR 2 kHz", markdown)
            self.assertIn("LQR 4 kHz", markdown)
            self.assertIn("Taxa medida do tick", markdown)
            self.assertEqual(board.settings, initial_settings)
            self.assertGreaterEqual(board.commands.count("SET"), len(preset))
            self.assertIn("DISABLE", board.commands)
            self.assertEqual(results["errors"], [])

    def test_burst_synthetic_writes_spectrum_and_report(self):
        board = SyntheticBoard()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "sessao"
            results = run_session(
                steps=["burst", "report"], synthetic=True, board=board, output_dir=output,
                burst_duration_s=0.5, settle_s=0.1,
                burst_configs="A atual (NVS)",
            )
            burst = results["burst"]
            self.assertEqual(burst["reference"], "A atual (NVS)")
            run = burst["runs"][0]
            analysis = run["analysis"]
            self.assertGreater(analysis["count"], 500)
            self.assertAlmostEqual(analysis["rate_hz"], 2000.0, delta=10.0)
            self.assertEqual(len(analysis["segments"]), 1)
            self.assertEqual(analysis["spectrum"]["segment"], 1)
            self.assertEqual(set(analysis["series"]["current_q_ma"]["bands"]), set(BAND_KEYS))
            self.assertTrue((Path(run["directory"]) / "burst.csv").exists())
            markdown = (output / "RELATORIO.md").read_text(encoding="utf-8")
            self.assertIn("Bandas de Iq", markdown)
            self.assertIn("Resumo da rajada", markdown)
            self.assertIn("Trechos contínuos da rajada", markdown)
            self.assertIn("Trecho FFT", markdown)
            self.assertIn("não são concatenados", markdown)

    def test_spin_requires_torque_constant(self):
        board = SyntheticBoard(settings=replace(BenchSettings(), torque_constant_unm_a=0))
        with self.assertRaises(RuntimeError) as context:
            run_session(steps=["verify", "baseline"], synthetic=True, board=board,
                        spin=True, baseline_duration_s=0.2)
        self.assertIn("torque_constant", str(context.exception))
        self.assertIn("DISABLE", board.commands)

    def test_steps_and_config_selection_are_validated(self):
        self.assertEqual(_parse_steps("all"), list(STEPS))
        self.assertEqual(_parse_steps("verify,report"), ["verify", "report"])
        with self.assertRaises(ValueError):
            _parse_steps("verify,inexistente")
        preset = PRESETS["candidatos"]
        self.assertEqual(len(_select_configs(preset, "all", "candidatos")), len(preset))
        selected = _select_configs(preset, "B controle 500 Hz", "candidatos")
        self.assertEqual(selected[0]["label"], "B controle 500 Hz")
        with self.assertRaises(ValueError):
            _select_configs(preset, "config inexistente", "candidatos")
        self.assertIn("rates", STEPS)
        self.assertEqual(_parse_steps("rates"), ["rates"])
        lqr_preset = PRESETS["lqr-rates"]
        self.assertEqual(len(_select_configs(lqr_preset, "all", "lqr-rates")),
                         len(lqr_preset))
        self.assertEqual(_select_configs(lqr_preset, "LQR 1 kHz", "lqr-rates")[0]["label"],
                         "LQR 1 kHz")
        with self.assertRaises(ValueError):
            _select_configs(lqr_preset, "taxa inexistente", "lqr-rates")
        with self.assertRaises(ValueError):
            _validate_session_args(baseline_duration_s=1.0, candidates_duration_s=1.0,
                                   rates_duration_s=0.0, burst_duration_s=1.0,
                                   settle_s=0.0, spin_speed_rad_s=1.0)

    def test_report_markdown_has_safety_section(self):
        results = {
            "schema": "bench_control_session/1",
            "synthetic": True,
            "steps": list(STEPS),
            "generated_utc": "2026-01-01T00:00:00+00:00",
            "output_dir": ".cache/teste",
            "verify": None,
            "baseline": [],
            "candidates": None,
            "burst": None,
            "warnings": ["aviso sintético"],
            "errors": [{"step": "burst", "error": "sem quadros"}],
        }
        markdown = build_report_markdown(results)
        self.assertIn("## 7. Segurança e avisos", markdown)
        self.assertIn("aviso sintético", markdown)
        self.assertIn("sem quadros", markdown)
        self.assertIn("Nenhum ajuste foi gravado na NVS", markdown)


class CliTests(unittest.TestCase):
    def test_cli_synthetic_verify_writes_results(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "cli"
            stdout, stderr = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                main(["--synthetic", "--steps", "verify", "--output", str(output)])
            self.assertTrue((output / "results.json").exists())
            summary = json.loads(stdout.getvalue())
            self.assertEqual(summary["steps"], ["verify"])
            self.assertIn("relatório", stderr.getvalue())

    def test_cli_synthetic_rates_smoke(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "cli"
            stdout, stderr = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
                main(["--synthetic", "--steps", "rates", "--rates-duration", "1.2",
                      "--rates-configs", "LQR 200 Hz (NVS)", "--output", str(output)])
            summary = json.loads(stdout.getvalue())
            self.assertEqual(summary["steps"], ["rates"])
            self.assertEqual(len(summary["rates"]), 1)
            self.assertTrue((output / "results.json").exists())
            self.assertTrue((output / "rates" / "table.md").exists())


if __name__ == "__main__":
    unittest.main()
