"""Verifica ganho, offset, atraso, cobertura e descarte de amostras da calibração."""

from dataclasses import replace
import math
import unittest

from pendulum_bench.calibration import EncoderCalibration
from pendulum_bench.settings import BenchSettings, validate_settings
from serial_fixtures import calibration_samples


class CalibrationTests(unittest.TestCase):
    def test_curve_correction_removes_position_dependent_adc_error(self):
        calibration = EncoderCalibration("motor", BenchSettings())
        for sample in calibration_samples("motor", BenchSettings(), sweep_deg=360):
            fraction = sample.motor_i2c_angle_rad / math.tau - 0.0006 / math.tau
            curved = sample.motor_voltage_mv + round(40 * math.sin(math.pi * fraction))
            calibration.add(replace(sample, motor_voltage_mv=curved))
        minimum, maximum, residual = calibration.calculate()
        self.assertAlmostEqual(minimum, -35, delta=3)
        self.assertAlmostEqual(maximum, 3350, delta=3)
        self.assertGreater(max(calibration.correction_mv), 30)
        self.assertLess(residual, 0.003)

    def test_reduced_output_range_recovers_the_curve_over_one_turn(self):
        # A haste e o motor usam OUT REDUCED (10–90% VCC); a calibração
        # continua estimando os extremos efetivos em 330..2970 mV.
        settings = BenchSettings()
        calibration = EncoderCalibration("motor", settings)
        for sample in calibration_samples("motor", settings, minimum_mv=330, maximum_mv=2970,
                                          sweep_deg=360):
            calibration.add(sample)
        minimum, maximum, residual = calibration.calculate()
        self.assertAlmostEqual(minimum, 330, delta=3)
        self.assertAlmostEqual(maximum, 2970, delta=3)
        self.assertLess(residual, 0.003)
        validate_settings(replace(settings, motor_adc_correction_mv=calibration.correction_mv))

    def test_half_turn_cannot_calibrate_motor_curve(self):
        calibration = EncoderCalibration("motor", BenchSettings())
        for sample in calibration_samples("motor", BenchSettings(), sweep_deg=190):
            calibration.add(sample)
        self.assertFalse(calibration.progress()[2])

    def test_pendulum_requires_180_degrees_of_actual_motion(self):
        for sweep_deg, ready in ((120, False), (170, False), (180, True)):
            calibration = EncoderCalibration("pendulum", BenchSettings())
            for sample in calibration_samples("pendulum", BenchSettings(), sweep_deg=sweep_deg):
                calibration.add(sample)
            self.assertEqual(calibration.progress()[2], ready, sweep_deg)

    def test_recovers_signed_endpoints_with_noise_zero_reverse_and_i2c_delay(self):
        for name in ("motor", "pendulum"):
            for reverse in (0, 1):
                settings = replace(BenchSettings(), **{f"{name}_zero_mdeg": 123000, f"{name}_reverse": reverse})
                calibration = EncoderCalibration(name, settings)
                for sample in calibration_samples(name, settings):
                    calibration.add(sample)
                minimum, maximum, residual = calibration.calculate()
                self.assertAlmostEqual(minimum, -35, delta=1)
                self.assertAlmostEqual(maximum, 3350, delta=1)
                self.assertLess(residual, 0.001)
                self.assertLessEqual(len(calibration.bins), 36)

    def test_small_angular_range_cannot_determine_full_turn_limits(self):
        settings = BenchSettings()
        calibration = EncoderCalibration("pendulum", settings)
        for sample in calibration_samples("pendulum", settings, sweep_deg=50):
            calibration.add(sample)
        self.assertFalse(calibration.progress()[2])
        with self.assertRaises(ValueError):
            calibration.calculate()

    def test_duplicate_readings_and_fast_motion_do_not_count(self):
        settings = BenchSettings()
        calibration = EncoderCalibration("motor", settings)
        first = next(calibration_samples("motor", settings))
        for _ in range(100):
            calibration.add(first)
        self.assertEqual(calibration.samples, 0)
        for sample in calibration_samples("motor", settings, speed_rad_s=3):
            calibration.add(sample)
        self.assertEqual(calibration.samples, 0)

    def test_magnetic_warning_is_reported_but_transport_failure_is_not_used(self):
        settings = BenchSettings()
        calibration = EncoderCalibration("motor", settings)
        for sample in calibration_samples("motor", settings):
            calibration.add(replace(sample, motor_i2c_magnet_status=0x33))
        self.assertTrue(calibration.warning)
        self.assertTrue(calibration.progress()[2])
        count = calibration.samples
        calibration.add(replace(sample, motor_i2c_valid=False, motor_i2c_error=264))
        self.assertEqual(calibration.samples, count)

    def test_constant_or_unrelated_out_cannot_be_saved_as_calibration(self):
        settings = BenchSettings()
        for unrelated in (False, True):
            calibration = EncoderCalibration("motor", settings)
            for sample in calibration_samples("motor", settings):
                voltage = 1000 + sample.sequence % 30 * 100 if unrelated else 1500
                calibration.add(replace(sample, motor_voltage_mv=voltage))
            self.assertTrue(calibration.progress()[2])
            with self.assertRaises(ValueError):
                calibration.calculate()


if __name__ == "__main__":
    unittest.main()
