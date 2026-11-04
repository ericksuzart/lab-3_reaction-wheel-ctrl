"""Verifica a apresentação dos diagnósticos recebidos pela bancada."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from pendulum_bench import TelemetrySample
from pendulum_bench.diagnostics import STAGES, diagnostic_summary, diagnostic_text, parse_encoder_status
from pendulum_bench.gui import BenchWindow
from pendulum_bench.protocol import DIAGNOSTIC


def diagnostic(sensor, mode, stage):
    return parse_encoder_status(DIAGNOSTIC.pack(
        sensor, 10000, mode, tuple(STAGES).index(stage), 0 if stage == "OK" else 264, 16, 32))


class DiagnosticSummaryTests(unittest.TestCase):
    def test_every_accepted_stage_has_short_and_detailed_messages(self):
        for sensor in (0, 1):
            for mode in (0, 1):
                for stage in STAGES:
                    with self.subTest(sensor=sensor, mode=mode, stage=stage):
                        result = diagnostic(sensor, mode, stage)
                        self.assertIsNotNone(result)
                        self.assertTrue(diagnostic_summary(result))
                        self.assertTrue(diagnostic_text(result))

    def test_monitor_displays_adc_faults_without_terminating(self):
        window = BenchWindow(SimpleNamespace())
        sample = TelemetrySample(1, 1, 10000, "ANALOG", 10000, 0, False, 264, 3300,
                                 10000, 0, False, 264, 3300, 0, 0)
        for stage, message in (("ADC_SATURATED", "ADC saturado"),
                               ("ADC_RANGE", "Tensão fora da faixa calibrada")):
            with self.subTest(stage=stage), \
                    patch("pendulum_bench.gui.dpg.set_value") as set_value, \
                    patch("pendulum_bench.gui.dpg.configure_item"):
                window.diagnostics = {"pendulum": diagnostic(0, 0, stage),
                                      "motor": diagnostic(1, 0, stage)}
                window.update_sensor_summary(sample)
                for sensor in ("pendulum", "motor"):
                    set_value.assert_any_call(f"{sensor}_state", message)
                    set_value.assert_any_call(f"{sensor}_reading", "— rad")


if __name__ == "__main__":
    unittest.main()
