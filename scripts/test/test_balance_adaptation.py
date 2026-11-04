"""Malha lenta de equilíbrio e compatibilidade da telemetria/framing."""

from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from pendulum_bench.control import BalanceStatus, parse_balance
from pendulum_bench.protocol import BALANCE, FrameDecoder, MSG_BALANCE, frame_message
from pendulum_bench.settings import BenchSettings, validate_settings


class BalanceAdaptationTests(unittest.TestCase):
    def test_real_controller_unloads_wheel_in_both_directions_and_sources(self):
        root = Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
            program = folder / "balance"
            compiled = subprocess.run(
                [
                    "g++",
                    "-std=c++17",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    f"-I{folder}",
                    f"-I{root / 'tests/fakes'}",
                    f"-I{root / 'src'}",
                    str(root / "scripts/test/test_balance_adaptation.cpp"),
                    str(root / "src/control/Controller.cpp"),
                    str(root / "src/filters/low_pass_filter.cpp"),
                    "-o",
                    str(program),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(compiled.returncode, 0, compiled.stderr)
            result = subprocess.run([str(program)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_cobs_handles_more_than_254_nonzero_bytes_and_recovers(self):
        # Cabeçalho+payload atravessam mais de um bloco COBS, inclusive sem zeros.
        for payload in (b"\xff" * 270, bytes(range(256)) + b"\x00" * 10):
            wire = frame_message(MSG_BALANCE, payload)
            decoder = FrameDecoder()
            frames = []
            for index in range(0, len(wire), 7):
                frames.extend(decoder.feed(wire[index : index + 7]))
            self.assertEqual(frames, [(MSG_BALANCE, payload)])
            damaged = bytearray(wire)
            damaged[10] ^= 1
            self.assertEqual(FrameDecoder().feed(bytes(damaged) + wire), [(MSG_BALANCE, payload)])

    def test_balance_telemetry_and_parameter_limits(self):
        expected = BalanceStatus(1000000, 5000, 4900, -120000, 200000, 3, 2, 0)
        payload = BALANCE.pack(*expected.__dict__.values())
        self.assertEqual(parse_balance(payload), expected)
        self.assertIsNone(parse_balance(BALANCE.pack(1, 0, 0, 0, 0, 6, 0, 0)))
        self.assertIsNone(parse_balance(BALANCE.pack(1, 0, 0, 0, -1, 0, 0, 0)))
        for invalid in (
            {"balance_adaptation_enabled": 2},
            {"balance_adaptation_time_ms": 1000},
            {"balance_max_offset_mdeg": 6000},
            {"balance_max_rate_mdeg_s": 0},
        ):
            with self.assertRaises(ValueError):
                validate_settings(replace(BenchSettings(), **invalid))


if __name__ == "__main__":
    unittest.main()
