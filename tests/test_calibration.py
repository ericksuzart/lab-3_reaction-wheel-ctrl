"""Verifica ganho, offset, atraso, cobertura e descarte de amostras da calibração."""

from dataclasses import replace
import math
import unittest

from pendulum_bench.calibration import AngleAlignment, EncoderCalibration
from pendulum_bench.settings import BenchSettings, validate_settings
from serial_fixtures import calibration_samples, static_samples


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


def firmware_angle(voltage_mv, settings, name="pendulum"):
    """Mesma interpolação do firmware sobre a tabela de 32 faixas."""
    corrections = getattr(settings, f"{name}_adc_correction_mv")
    minimum_mv = getattr(settings, f"{name}_min_mv")
    span_mv = getattr(settings, f"{name}_max_mv") - minimum_mv
    lower_mv = float(minimum_mv)
    fraction = 0.0
    for segment in range(33):
        upper_mv = minimum_mv + span_mv * (segment + 1) / 32 + (
            corrections[segment] if segment < 31 else 0)
        if voltage_mv <= upper_mv or segment == 31:
            fraction = (segment + (voltage_mv - lower_mv) / (upper_mv - lower_mv)) / 32
            break
        lower_mv = upper_mv
    fraction = min(1.0, max(0.0, fraction))
    direction = -1 if getattr(settings, f"{name}_reverse") else 1
    zero_rad = getattr(settings, f"{name}_zero_mdeg") * math.tau / 360000
    return (direction * (fraction * math.tau - zero_rad)) % math.tau


class AlignmentTests(unittest.TestCase):
    def test_alignment_cancels_a_rigid_offset_and_keeps_the_curve(self):
        settings = BenchSettings(pendulum_min_mv=-35, pendulum_max_mv=3350)
        alignment = AngleAlignment("pendulum", settings)
        reference_rad = None
        for sample in static_samples("pendulum", offset_deg=1.4):
            alignment.add(sample)
            reference_rad = sample.pendulum_i2c_angle_rad
        self.assertTrue(alignment.progress()[2])
        self.assertAlmostEqual(alignment.offset_deg(), 1.4, delta=0.05)
        minimum_mv, maximum_mv, residual = alignment.calculate()
        span_mv = settings.pendulum_max_mv - settings.pendulum_min_mv
        shift_mv = round(math.radians(1.4) * span_mv / math.tau)
        self.assertEqual(minimum_mv, settings.pendulum_min_mv + shift_mv)
        self.assertEqual(maximum_mv, settings.pendulum_max_mv + shift_mv)
        self.assertLess(abs(residual), math.radians(0.02))
        self.assertEqual(alignment.correction_mv, settings.pendulum_adc_correction_mv)
        # A tensão que antes lia 1,4° a mais passa a ler o ângulo da referência.
        aligned = replace(settings, pendulum_min_mv=minimum_mv, pendulum_max_mv=maximum_mv)
        voltage_mv = round(settings.pendulum_min_mv
                           + span_mv * (reference_rad + math.radians(1.4)) / math.tau)
        error = math.remainder(firmware_angle(voltage_mv, aligned) - reference_rad, math.tau)
        self.assertAlmostEqual(math.degrees(error), 0, delta=0.1)

    def test_alignment_refuses_a_moving_pose(self):
        alignment = AngleAlignment("pendulum", BenchSettings())
        for sample in static_samples("pendulum", offset_deg=1.0, drift_deg=1.0):
            alignment.add(sample)
        self.assertTrue(alignment.progress()[2])
        with self.assertRaises(ValueError):
            alignment.calculate()

    def test_alignment_refuses_a_pose_with_large_scatter(self):
        alignment = AngleAlignment("pendulum", BenchSettings())
        for sample in static_samples("pendulum", offset_deg=1.0, noise_deg=2.5):
            alignment.add(sample)
        with self.assertRaises(ValueError):
            alignment.calculate()

    def test_alignment_refuses_an_offset_that_belongs_to_the_curve(self):
        alignment = AngleAlignment("pendulum", BenchSettings())
        for sample in static_samples("pendulum", offset_deg=5.0):
            alignment.add(sample)
        with self.assertRaises(ValueError):
            alignment.calculate()

    def test_alignment_accepts_any_sample_count(self):
        # A divisão em quartos não pode deixar bloco vazio: a média vazia seria zero
        # e a deriva estouraria a partir de 1,4° de desvio.
        for count in (421, 423, 430):
            alignment = AngleAlignment("pendulum", BenchSettings())
            for sample in static_samples("pendulum", offset_deg=1.4, count=count):
                alignment.add(sample)
            minimum_mv, _, _ = alignment.calculate()
            self.assertGreater(minimum_mv, BenchSettings().pendulum_min_mv)

    def test_alignment_waits_for_enough_still_samples(self):
        alignment = AngleAlignment("pendulum", BenchSettings())
        for sample in static_samples("pendulum", offset_deg=1.0, count=60):
            alignment.add(sample)
        self.assertFalse(alignment.progress()[2])
        with self.assertRaises(ValueError):
            alignment.calculate()

    def test_alignment_keeps_zero_and_reverse(self):
        settings = replace(BenchSettings(), pendulum_zero_mdeg=28489, pendulum_reverse=0)
        alignment = AngleAlignment("pendulum", settings)
        for sample in static_samples("pendulum", offset_deg=0.8):
            alignment.add(sample)
        minimum_mv, maximum_mv, _ = alignment.calculate()
        self.assertGreater(minimum_mv, settings.pendulum_min_mv)
        proposed = replace(settings, pendulum_min_mv=minimum_mv, pendulum_max_mv=maximum_mv)
        self.assertEqual(proposed.pendulum_zero_mdeg, settings.pendulum_zero_mdeg)
        self.assertEqual(proposed.pendulum_reverse, settings.pendulum_reverse)
        self.assertEqual(proposed.pendulum_adc_correction_mv, settings.pendulum_adc_correction_mv)
        validate_settings(proposed)


if __name__ == "__main__":
    unittest.main()
