"""Derivação e validação do modelo físico e do envelope do atuador."""

import json
import math
from dataclasses import replace
from pathlib import Path
import unittest

from pendulum_bench.angle_math import (
    AngleUnwrapper, absolute_speed, angle_difference, wrap_signed,
)
from pendulum_bench.model import ActuatorModel, PlantModel
from pendulum_bench.settings import BenchSettings


ROOT = Path(__file__).resolve().parents[1]
MODEL_PATH = ROOT / "docs/measurements/lqr_model_2026-11-03.json"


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


class PlantModelTests(unittest.TestCase):
    def test_matrices_are_derived_from_physical_parameters_and_direction(self):
        plant = PlantModel.from_measurements(
            pendulum_inertia_kg_m2=.005,
            wheel_inertia_kg_m2=.001,
            gravity_torque_nm=.3,
            wheel_damping_nm_s=.0004,
            direction=1,
        )
        inverse_pendulum = 1 / .005
        inverse_wheel = 1 / .001
        gravity = .3 / .005
        self.assertAlmostEqual(plant.gravity_coefficient_rad_s2, gravity)
        self.assertEqual(plant.matrix_a[1][0], gravity)
        self.assertEqual(plant.matrix_a[2][0], -gravity)
        self.assertAlmostEqual(plant.matrix_a[1][2], .0004 / .005)
        self.assertAlmostEqual(plant.matrix_a[2][2], -(.0004) * (inverse_pendulum + inverse_wheel))
        self.assertAlmostEqual(plant.matrix_b[1], -1 / .005)
        self.assertAlmostEqual(plant.matrix_b[2], inverse_pendulum + inverse_wheel)

        reversed_plant = replace(plant, direction=-1)
        self.assertEqual(reversed_plant.matrix_b[1], 1 / .005)
        self.assertEqual(reversed_plant.matrix_a[2][0], gravity)
        self.assertAlmostEqual(reversed_plant.matrix_a[1][2], -.0004 / .005)
        self.assertAlmostEqual(reversed_plant.matrix_a[2][2], -.0004 * (inverse_pendulum + inverse_wheel))

    def test_unpowered_friction_dissipates_energy_in_both_encoder_directions(self):
        # T = Jp*θ̇²/2 + Jw*(ω + direction*θ̇)²/2.
        # Sem gravidade ou entrada, dT/dt precisa ser −b*ω².
        for direction in (-1, 1):
            plant = PlantModel(.005, .001, 0, .0004, direction)
            for rate, wheel in ((0, 10), (2, -10), (-3, 4)):
                with self.subTest(direction=direction, rate=rate, wheel=wheel):
                    pendulum_accel, wheel_accel = plant.accelerations(0, rate, wheel, 0)
                    absolute = wheel + direction * rate
                    energy_rate = (plant.pendulum_inertia_kg_m2 * rate * pendulum_accel
                                   + plant.wheel_inertia_kg_m2 * absolute
                                   * (wheel_accel + direction * pendulum_accel))
                    self.assertAlmostEqual(energy_rate, -plant.wheel_damping_nm_s * wheel**2)
                    self.assertLess(energy_rate, 0)

    def test_reversed_model_round_trip_and_legacy_antidamping_rejection(self):
        plant = PlantModel(.005, .001, .3, .0004, -1)
        mapping = {"a": plant.matrix_a, "b": plant.matrix_b}
        self.assertEqual(PlantModel.from_mapping(mapping), plant)
        mapping["a"][2][2] *= -1
        with self.assertRaisesRegex(ValueError, "parâmetros físicos"):
            PlantModel.from_mapping(mapping)

    def test_provisional_json_keeps_its_ab_schema_and_equilibrium_separate(self):
        mapping = json.loads(MODEL_PATH.read_text())
        plant = PlantModel.from_mapping(mapping)
        self.assertEqual(plant.direction, 1)
        for row, expected in zip(plant.matrix_a, mapping["a"]):
            for value, reference in zip(row, expected):
                self.assertAlmostEqual(value, reference, places=12)
        for value, reference in zip(plant.matrix_b, mapping["b"]):
            self.assertAlmostEqual(value, reference, places=12)
        identification = mapping["identification"]
        self.assertAlmostEqual(plant.pendulum_inertia_kg_m2,
                               identification["pendulum_inertia_kg_m2"])
        self.assertAlmostEqual(plant.wheel_inertia_kg_m2,
                               identification["wheel_inertia_kg_m2"])
        self.assertAlmostEqual(plant.equilibrium_offset_rad,
                               math.radians(identification["equilibrium_offset_deg"]))
        self.assertIsNone(plant.geometric_zero_mdeg)

    def test_legacy_ab_mapping_is_recovered_without_inventing_constants(self):
        mapping = {"a": [[0, 1, 0], [60, 0, .08], [-60, 0, -.48]],
                   "b": [0, -200, 1200]}
        plant = PlantModel.from_mapping(mapping)
        self.assertEqual(plant.direction, 1)
        self.assertAlmostEqual(plant.matrix_a[1][0], 60)
        self.assertAlmostEqual(plant.matrix_a[1][2], .08)
        self.assertAlmostEqual(plant.matrix_a[2][2], -.48)
        self.assertAlmostEqual(plant.matrix_b[1], -200)
        self.assertAlmostEqual(plant.matrix_b[2], 1200)
        self.assertAlmostEqual(plant.pendulum_inertia_kg_m2, 1 / 200)
        self.assertAlmostEqual(plant.wheel_inertia_kg_m2, 1 / (1200 - 200))

    def test_nonlinear_equations_match_the_linearized_matrices(self):
        plant = PlantModel.from_measurements(
            pendulum_inertia_kg_m2=.005,
            wheel_inertia_kg_m2=.001,
            gravity_torque_nm=.3,
            wheel_damping_nm_s=.0004,
            direction=1,
        )
        theta = 1e-7
        for rate in (-.2, 0, .3):
            for wheel in (-2, 0, 5):
                for torque in (-.05, 0, .04):
                    pendulum, wheel_acceleration = plant.accelerations(theta, rate, wheel, torque)
                    linear = [sum(row[j] * value for j, value in
                                  enumerate((theta, rate, wheel))) + input_value * torque
                              for row, input_value in zip(plant.matrix_a, plant.matrix_b)]
                    self.assertAlmostEqual(pendulum, linear[1], places=12)
                    self.assertAlmostEqual(wheel_acceleration, linear[2], places=12)

    def test_invalid_parameters_are_rejected(self):
        valid = dict(pendulum_inertia_kg_m2=.005, wheel_inertia_kg_m2=.001,
                     gravity_torque_nm=.3, wheel_damping_nm_s=.0004, direction=1)
        for change in ({"pendulum_inertia_kg_m2": 0}, {"wheel_inertia_kg_m2": -1},
                       {"wheel_damping_nm_s": -1}, {"gravity_torque_nm": float("nan")},
                       {"direction": 0}, {"equilibrium_offset_rad": float("inf")}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                PlantModel.from_measurements(**dict(valid, **change))
        with self.assertRaises(ValueError):
            PlantModel.from_mapping({"a": [[0, 1, 0], [1, 0, 0], [0, 0, 0]],
                                     "b": [0, 0, 1]})

    def test_zero_geometry_is_read_from_producer_keys(self):
        base = {"a": [[0, 1, 0], [60, 0, .08], [-60, 0, -.48]],
                "b": [0, -200, 1200]}
        for key in ("geometric_zero_mdeg", "pendulum_zero_mdeg",
                    "geometric_zero_saved_mdeg"):
            with self.subTest(key=key):
                mapping = dict(base, **{key: 12345})
                plant = PlantModel.from_mapping(mapping)
                self.assertEqual(plant.geometric_zero_mdeg, 12345)
                self.assertEqual(plant.equilibrium_offset_rad, 0.0)
        nested = {"identification": {
            "pendulum_inertia_kg_m2": .005, "wheel_inertia_kg_m2": .001,
            "gravity_torque_nm": .3, "wheel_damping_nm_s": .0004,
            "direction": 1, "pendulum_zero_mdeg": 32321,
        }}
        self.assertEqual(PlantModel.from_mapping(nested).geometric_zero_mdeg, 32321)

    def test_equilibrium_offset_is_bounded_and_absent_means_zero(self):
        kwargs = dict(pendulum_inertia_kg_m2=.005, wheel_inertia_kg_m2=.001,
                      gravity_torque_nm=.3, wheel_damping_nm_s=.0004, direction=1)
        self.assertAlmostEqual(
            PlantModel.from_measurements(**kwargs).equilibrium_offset_rad, 0.0)
        self.assertAlmostEqual(
            PlantModel.from_measurements(
                **kwargs, equilibrium_offset_rad=math.radians(12)).equilibrium_offset_rad,
            math.radians(12))
        for angle in (math.radians(13), math.radians(-13)):
            with self.subTest(angle=angle), self.assertRaises(ValueError):
                PlantModel.from_measurements(**kwargs, equilibrium_offset_rad=angle)

    def test_missing_direction_and_zero_b_gain_are_not_silently_positive(self):
        # Sem B que revele o sinal, o sentido é desconhecido. Não invente +1.
        mapping = {"identification": {
            "pendulum_inertia_kg_m2": .005,
            "wheel_inertia_kg_m2": .001,
            "gravity_torque_nm": .3,
            "wheel_damping_nm_s": .0004,
        }}
        with self.assertRaises(ValueError):
            PlantModel.from_mapping(mapping)
        mapping["identification"]["direction"] = -1
        self.assertEqual(PlantModel.from_mapping(mapping).direction, -1)

    def test_ab_with_invalid_values_is_rejected_with_value_error(self):
        mapping = {"a": [[0, 1, 0], [1, 0, 0], [0, 0, 0]],
                   "b": [0, None, 1]}
        with self.assertRaises(ValueError):
            PlantModel.from_mapping(mapping)
        mapping["b"] = [0, "ganho", 1]
        with self.assertRaises(ValueError):
            PlantModel.from_mapping(mapping)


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
