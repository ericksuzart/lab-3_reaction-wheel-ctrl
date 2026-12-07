"""Cortes independentes e transporte dos ajustes."""

from dataclasses import replace
import unittest

from pendulum_bench.protocol import FrameDecoder, SET_COMMAND
from pendulum_bench.settings import BenchSettings, settings_command, settings_from_values, validate_settings


class AcquisitionTuningTests(unittest.TestCase):
    def test_independent_velocity_cutoffs_survive_the_full_command_payload(self):
        settings = replace(BenchSettings(), motor_filter_cutoff_hz=40, pendulum_filter_cutoff_hz=25,
                           motor_rate_cutoff_hz=17, pendulum_rate_cutoff_hz=12,
                           pendulum_adc_correction_mv=tuple(range(31)))
        validate_settings(settings)
        wire = settings_command(123, 'SET', settings)
        _, payload = FrameDecoder().feed(wire)[0]
        request_id, action, mode, *values = SET_COMMAND.unpack(payload)
        self.assertEqual((request_id, action, mode), (123, 1, 0))
        self.assertEqual(settings_from_values('ANALOG', values), settings)
        self.assertLessEqual(len(wire), 384)
        for field in ('motor_rate_cutoff_hz', 'pendulum_rate_cutoff_hz'):
            with self.assertRaises(ValueError):
                validate_settings(replace(settings, **{field: 0}))


if __name__ == '__main__':
    unittest.main()
