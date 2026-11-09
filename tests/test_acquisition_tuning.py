"""Calibração local, cortes independentes e transporte dos ajustes."""

from dataclasses import replace
import math
import unittest

from pendulum_bench import TelemetrySample
from pendulum_bench.calibration import EncoderCalibration
from pendulum_bench.lqr import tune_analog_lqr
from pendulum_bench.protocol import FrameDecoder, SET_COMMAND
from pendulum_bench.settings import BenchSettings, settings_command, settings_from_values, validate_settings


class AcquisitionTuningTests(unittest.TestCase):
    def test_tuning_evaluates_noise_delay_and_limits_before_selecting_gains(self):
        model = {'a': [[0, 1, 0], [63.05314, 0, .0626649], [-63.05314, 0, -.552898]],
                 'b': [0, -183.6947, 1620.754], 'control_period_us': 5000,
                 'state_weights': [131.31225, 1, .000625], 'torque_weight': 1 / .075 ** 2}
        settings = replace(BenchSettings(), motor_period_us=5000, pendulum_period_us=5000,
                           filter_order=1, motor_filter_cutoff_hz=40, pendulum_filter_cutoff_hz=30,
                           motor_rate_cutoff_hz=20, pendulum_rate_cutoff_hz=15,
                           torque_constant_unm_a=125737, motor_resistance_mohm=11278,
                           current_limit_ma=2000, torque_limit_unm=75000,
                           motor_voltage_limit_mv=6928, motor_supply_mv=14000)
        results = list(tune_analog_lqr(model, settings))
        self.assertEqual(len(results), 9)
        self.assertEqual(results[-1]['progress'], 1)
        best = results[-1]['best']
        self.assertIsNotNone(best)
        self.assertEqual(len(best['simulation']), 4)
        for simulated in best['simulation']:
            self.assertLess(simulated['angle_rms_deg'], .5)
            self.assertLess(simulated['torque_rms_nm'], .075)
        self.assertLessEqual(best['score'], results[0]['best']['score'])
        self.assertNotEqual(best['settings']['lqr_angle_gain_micro'], 0)
        self.assertEqual(settings.read_mode, 'ANALOG')
        with self.assertRaises(ValueError):
            list(tune_analog_lqr(model, replace(settings, filter_order=3)))

    def local_capture(self, span_deg=16, both_directions=True):
        # A faixa REDUCED (330..2970 mV) é a inicial da haste desde a v11.
        settings = replace(BenchSettings(), pendulum_zero_mdeg=32321)
        calibration = EncoderCalibration('pendulum', settings, near_center=True)
        span_mv = settings.pendulum_max_mv - settings.pendulum_min_mv
        for index in range(13001 if both_directions else 6501):
            fraction_of_stroke = index / 6500 if index <= 6500 else (13000 - index) / 6500
            angle = math.radians(32.321 - span_deg + 2 * span_deg * fraction_of_stroke)
            fraction = angle / math.tau
            # Desvio local suave e ruído de conversão, sem alterar os extremos.
            voltage = round(settings.pendulum_min_mv + span_mv * fraction + 3
                            + 5 * (fraction - .09) + .5 * math.sin(index * 1.31))
            adjusted = (angle - math.radians(32.321)) % math.tau
            timestamp = 1000000 + index * 5000
            sample = TelemetrySample(index, index, timestamp + 100, 'ANALOG',
                timestamp, adjusted, True, 0, voltage, timestamp, 0, True, 0, 1500, 0, 0,
                adjusted, 0, timestamp, adjusted, True, 0, timestamp, 0, True, 0, 32, 32)
            calibration.add(sample)
        return settings, calibration

    def test_local_curve_removes_bias_without_changing_zero_endpoints_or_distant_knots(self):
        settings, calibration = self.local_capture()
        self.assertTrue(calibration.progress()[2])
        minimum, maximum, residual = calibration.calculate()
        self.assertEqual((minimum, maximum), (settings.pendulum_min_mv, settings.pendulum_max_mv))
        # Com a faixa REDUCED (2640 mV) 1 mV vale mais graus que na antiga FULL;
        # a tolerância acompanha a escala da conversão.
        self.assertLess(math.degrees(residual), .08)
        self.assertLess(calibration.validation['after_rmse_deg'], calibration.validation['before_rmse_deg'] / 3)
        for index, correction in enumerate(calibration.correction_mv, 1):
            if index not in (2, 3, 4):
                self.assertEqual(correction, settings.pendulum_adc_correction_mv[index - 1])
        validate_settings(replace(settings, pendulum_adc_correction_mv=calibration.correction_mv))
        self.assertEqual(settings.pendulum_zero_mdeg, 32321)

    def test_small_excursion_does_not_claim_local_calibration(self):
        _, calibration = self.local_capture(span_deg=5)
        self.assertFalse(calibration.progress()[2])
        with self.assertRaises(ValueError):
            calibration.calculate()

    def test_one_way_sweep_requires_the_return_before_saving(self):
        _, calibration = self.local_capture(both_directions=False)
        self.assertFalse(calibration.progress()[2])
        with self.assertRaises(ValueError):
            calibration.calculate()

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
