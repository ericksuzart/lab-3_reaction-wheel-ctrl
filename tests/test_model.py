"""Envelope do atuador e utilitários angulares usados pelo gêmeo."""

import math
from dataclasses import replace
import unittest

from pendulum_bench.angle_math import (
    AngleUnwrapper, absolute_speed, angle_difference, wrap_signed,
)
from pendulum_bench.model import ActuatorModel
from pendulum_bench.settings import BenchSettings


class AngleMathTests(unittest.TestCase):
    def test_wrap_and_unwrap_across_zero(self):
        self.assertAlmostEqual(wrap_signed(6.28), 6.28 - math.tau)
        unwrapper = AngleUnwrapper()
        self.assertAlmostEqual(unwrapper.update(6.28), 6.28 - math.tau)
        self.assertAlmostEqual(unwrapper.update(0.0), 0.0, places=12)

    def test_circular_difference_crosses_zero_without_a_fake_turn(self):
        self.assertAlmostEqual(angle_difference(.01, 6.28), .01 - 6.28 + math.tau)
        self.assertAlmostEqual(angle_difference(6.28, .01), 6.28 - .01 - math.tau)

    def test_absolute_speed_adds_direction_times_pendulum_speed(self):
        self.assertAlmostEqual(absolute_speed(5.0, 1.0, 1), 6.0)
        self.assertAlmostEqual(absolute_speed(5.0, 1.0, -1), 4.0)
        with self.assertRaises(ValueError):
            absolute_speed(5.0, 1.0, 0)
        with self.assertRaises(ValueError):
            absolute_speed(float("nan"), 1.0, 1)



class ActuatorModelTests(unittest.TestCase):
    def setUp(self):
        self.actuator = ActuatorModel(
            torque_constant_nm_a=.125737,
            resistance_ohm=11.278,
            voltage_limit_v=6.928,
            current_limit_a=2,
            torque_limit_nm=.075,
        )

    def test_back_emf_and_envelope_use_relative_wheel_speed(self):
        self.assertAlmostEqual(self.actuator.back_emf_constant_v_s_rad, .125737 / 1.5)
        lower, upper = self.actuator.envelope(0)
        self.assertAlmostEqual(lower, -.075)
        self.assertAlmostEqual(upper, .075)
        lower_fast, upper_fast = self.actuator.envelope(100)
        self.assertLess(upper_fast, upper)
        self.assertEqual(upper_fast, self.actuator.limit_torque(.5, 100))

    def test_envelope_respects_current_and_torque_limits(self):
        current_bound = self.actuator.torque_from_current(2)
        lower, upper = self.actuator.envelope(-100)
        self.assertGreaterEqual(lower, -current_bound)
        self.assertLessEqual(upper, current_bound)
        self.assertLessEqual(upper - lower, 2 * current_bound)

    def test_current_is_measured_and_torque_is_estimated_separately(self):
        current_a = .6
        estimated = self.actuator.torque_from_current(current_a)
        self.assertAlmostEqual(estimated, self.actuator.torque_constant_nm_a * current_a)
        self.assertNotEqual(estimated, .075)
        with self.assertRaises(ValueError):
            self.actuator.torque_from_current(float("nan"))

    def test_actuator_from_settings_preserves_configured_limits(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=125737,
                           motor_resistance_mohm=11278, motor_voltage_limit_mv=6928,
                           current_limit_ma=2000, torque_limit_unm=75000)
        actuator = ActuatorModel.from_settings(settings)
        self.assertAlmostEqual(actuator.torque_constant_nm_a, .125737)
        self.assertAlmostEqual(actuator.resistance_ohm, 11.278)
        self.assertAlmostEqual(actuator.voltage_limit_v, 6.928)
        self.assertAlmostEqual(actuator.current_limit_a, 2)
        self.assertAlmostEqual(actuator.torque_limit_nm, .075)

    def test_invalid_actuator_parameters_are_rejected(self):
        valid = dict(torque_constant_nm_a=.125737, resistance_ohm=11.278,
                     voltage_limit_v=6.928, current_limit_a=2, torque_limit_nm=.075)
        for change in ({"torque_constant_nm_a": 0}, {"resistance_ohm": 0},
                       {"voltage_limit_v": -1}, {"current_limit_a": 0},
                       {"torque_limit_nm": 0}, {"torque_constant_nm_a": float("nan")}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                ActuatorModel(**dict(valid, **change))


if __name__ == "__main__":
    unittest.main()
