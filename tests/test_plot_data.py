"""Valida a extração das curvas, o ângulo centrado e a velocidade da roda."""

from dataclasses import replace
import math
import unittest

from pendulum_bench.plot_data import curve_data, curves_data, speed_data

from serial_fixtures import parse_line


LINE = "T,1,1,1,11000,ANALOG,10500,1.000000,1,0,525,10000,2.000000,1,0,1050,0,0"


class CurveDataTests(unittest.TestCase):
    def test_pendulum_angle_is_centered_on_zero(self):
        first = parse_line(LINE)

        def wrapped(angle_rad):
            point = replace(first, pendulum_angle_rad=angle_rad)
            return curve_data([point], "pendulum")[1][0]

        self.assertAlmostEqual(wrapped(0.1), 0.1)
        self.assertAlmostEqual(wrapped(6.2), 6.2 - math.tau)  # −0.0832 rad
        self.assertAlmostEqual(wrapped(math.pi), math.pi)  # faixa (−π, π]
        self.assertEqual(wrapped(math.tau), 0.0)
        self.assertAlmostEqual(wrapped(3 * math.pi / 2), -math.pi / 2)
        # A curva do motor continua com o ângulo do encoder, sem normalizar.
        motor = curve_data([replace(first, motor_angle_rad=6.2)], "motor")[1][0]
        self.assertAlmostEqual(motor, 6.2)

    def test_pendulum_crossing_zero_has_no_false_break_and_pi_breaks(self):
        first = parse_line(LINE)
        crossing = [replace(first, pendulum_angle_rad=6.2),
                    replace(first, sequence=2, pendulum_time_us=11500,
                            pendulum_angle_rad=0.1)]
        times, angles = curve_data(crossing, "pendulum")
        self.assertEqual(times, [0.0105, 0.0115])
        self.assertAlmostEqual(angles[0], 6.2 - math.tau)
        self.assertAlmostEqual(angles[1], 0.1)
        half_turn = [replace(first, pendulum_angle_rad=math.pi - 0.05),
                     replace(first, sequence=2, pendulum_time_us=11500,
                             pendulum_angle_rad=math.pi + 0.05)]
        times, angles = curve_data(half_turn, "pendulum")
        self.assertEqual(times, [0.0105, 0.0115, 0.0115])
        self.assertTrue(math.isnan(angles[1]))
        self.assertAlmostEqual(angles[2], math.pi + 0.05 - math.tau)

    def test_wrap_invalid_samples_and_repeated_timestamps(self):
        first = parse_line(LINE)
        points = [
            replace(first, pendulum_angle_rad=6.2),
            replace(first, sequence=2, time_us=12000),
            replace(first, sequence=3, time_us=20000, pendulum_time_us=19500,
                    pendulum_angle_rad=0.1),
            replace(first, sequence=4, time_us=30000, pendulum_time_us=29500,
                    pendulum_valid=False, pendulum_error=264),
        ]
        times, angles = curve_data(points, "pendulum")
        self.assertEqual(times, [0.0105, 0.0195, 0.0295])
        self.assertAlmostEqual(angles[0], 6.2 - math.tau)
        self.assertAlmostEqual(angles[1], 0.1)
        self.assertTrue(math.isnan(angles[2]))

    def test_breaks_between_modes_and_i2c_uses_its_own_time(self):
        first = replace(parse_line(LINE), pendulum_i2c_time_us=10600,
                        pendulum_i2c_angle_rad=6.2, pendulum_i2c_valid=True,
                        pendulum_i2c_error=0)
        second = replace(first, read_mode="I2C", time_us=20000,
                         pendulum_time_us=19000, pendulum_i2c_time_us=11600,
                         pendulum_i2c_angle_rad=0.1)
        _, angles = curve_data([first, second], "pendulum")
        self.assertTrue(math.isnan(angles[1]))
        times, angles = curve_data([first, first, second], "pendulum", source="i2c")
        self.assertEqual(times, [0.0106, 0.0116, 0.0116])
        self.assertAlmostEqual(angles[0], 6.2 - math.tau)
        self.assertAlmostEqual(angles[2], 0.1)
        self.assertTrue(math.isnan(angles[1]))
        failed = replace(second, pendulum_i2c_time_us=12600,
                         pendulum_i2c_valid=False, pendulum_i2c_error=264)
        times, angles = curve_data([first, first, second, failed], "pendulum", source="i2c")
        self.assertEqual(times, [0.0106, 0.0116, 0.0116, 0.0126])
        self.assertAlmostEqual(angles[0], 6.2 - math.tau)
        self.assertAlmostEqual(angles[2], 0.1)
        self.assertTrue(math.isnan(angles[1]) and math.isnan(angles[3]))
        analog_failed = replace(first, pendulum_valid=False, pendulum_error=264)
        self.assertAlmostEqual(curve_data([analog_failed], "pendulum", source="i2c")[1][0],
                               6.2 - math.tau)

    def test_combined_curves_match_individual_calls_and_skip_hidden_sources(self):
        points = []
        first = parse_line(LINE)
        for index in range(40):
            points.append(replace(
                first,
                sequence=index + 1,
                time_us=10000 + index * 5000,
                pendulum_time_us=9800 + index * 5000,
                motor_time_us=9900 + index * 5000,
                read_mode="I2C" if (index // 7) % 2 else "ANALOG",
                pendulum_angle_rad=((index % 13) / 13) * math.tau,
                motor_angle_rad=((index % 17) / 17) * math.tau,
                pendulum_raw_angle_rad=((index % 19) / 19) * math.tau,
                motor_raw_angle_rad=((index % 23) / 23) * math.tau,
                pendulum_valid=index % 5 != 0,
                pendulum_error=0 if index % 5 else 264,
                motor_valid=index % 6 != 0,
                motor_error=0 if index % 6 else 264,
                pendulum_i2c_time_us=10000 + index * 5000 - 50 if index % 3 else 0,
                pendulum_i2c_angle_rad=((index % 29) / 29) * math.tau,
                pendulum_i2c_valid=index % 4 != 0,
                pendulum_i2c_error=0 if index % 4 else 0x108,
                motor_i2c_time_us=10000 + index * 5000 - 40 if index % 3 else 0,
                motor_i2c_angle_rad=((index % 31) / 31) * math.tau,
                motor_i2c_valid=index % 4 != 0,
                motor_i2c_error=0 if index % 4 else 0x108,
            ))
        names = ("pendulum", "motor")
        sources = ("filtered", "raw", "i2c")
        expected = {}
        for name in names:
            extract = curve_data if name == "pendulum" else speed_data
            for source in sources:
                expected[(name, source)] = extract(points, name, source)
        actual = curves_data(points, names, sources)
        self.assertEqual(actual, expected)
        # O gráfico do motor leva velocidade em rad/s, não o ângulo acumulado.
        motor_speeds = [value for value in expected[("motor", "filtered")][1]
                        if math.isfinite(value)]
        self.assertGreater(len(motor_speeds), 10)
        visible = curves_data(points, ("motor",), ("filtered",))
        self.assertEqual(set(visible), {("motor", "filtered")})
        self.assertEqual(visible[("motor", "filtered")], expected[("motor", "filtered")])

    def test_empty_history_and_unknown_source_are_explicit(self):
        self.assertEqual(curve_data([], "pendulum"), [[], []])
        self.assertEqual(speed_data([], "motor"), [[], []])
        self.assertEqual(curves_data([], ("pendulum", "motor"), ("i2c",)),
                         {("pendulum", "i2c"): [[], []], ("motor", "i2c"): [[], []]})
        with self.assertRaises(ValueError):
            curve_data([], "pendulum", source="desconhecida")
        with self.assertRaises(ValueError):
            speed_data([], "motor", source="desconhecida")
        with self.assertRaises(ValueError):
            speed_data([], "roda")
        with self.assertRaises(ValueError):
            curves_data([], ("roda",), ("filtered",))


class SpeedDataTests(unittest.TestCase):
    def test_constant_speed_is_angle_delta_over_time_delta(self):
        first = parse_line(LINE)
        points = [
            replace(first, motor_time_us=10000, motor_angle_rad=2.0),
            # Mesmo instante e mesmo modo: repetido, não entra na série.
            replace(first, sequence=2, motor_time_us=10000, motor_angle_rad=9.9),
            replace(first, sequence=3, motor_time_us=20000, motor_angle_rad=2.5),
            replace(first, sequence=4, motor_time_us=30000, motor_angle_rad=3.0),
        ]
        times, speeds = speed_data(points, "motor")
        self.assertEqual(times, [0.01, 0.02, 0.03])
        self.assertTrue(math.isnan(speeds[0]))
        self.assertAlmostEqual(speeds[1], 50.0, places=6)
        self.assertAlmostEqual(speeds[2], 50.0, places=6)

    def test_speed_unwraps_the_reading_at_zero_without_spikes(self):
        first = parse_line(LINE)
        forward = [
            replace(first, motor_time_us=10000, motor_angle_rad=6.28),
            replace(first, sequence=2, motor_time_us=20000, motor_angle_rad=0.01),
            replace(first, sequence=3, motor_time_us=30000, motor_angle_rad=0.30),
        ]
        _, speeds = speed_data(forward, "motor")
        self.assertAlmostEqual(speeds[1], (0.01 - 6.28 + math.tau) / 0.01, places=6)
        self.assertGreater(speeds[1], 0)
        self.assertLess(abs(speeds[1]), math.pi / 0.01)  # sem o pico de uma volta
        self.assertAlmostEqual(speeds[2], (0.30 - 0.01) / 0.01, places=6)
        backward = [
            replace(first, motor_time_us=10000, motor_angle_rad=0.30),
            replace(first, sequence=2, motor_time_us=20000, motor_angle_rad=6.28),
        ]
        _, speeds = speed_data(backward, "motor")
        self.assertAlmostEqual(speeds[1], (6.28 - 0.30 - math.tau) / 0.01, places=6)
        self.assertLess(speeds[1], 0)

    def test_invalid_samples_and_mode_changes_insert_nan(self):
        first = parse_line(LINE)
        history = [
            replace(first, motor_time_us=10000, motor_angle_rad=2.0),
            replace(first, sequence=2, motor_time_us=20000,
                    motor_valid=False, motor_error=264),
            replace(first, sequence=3, motor_time_us=30000, motor_angle_rad=4.0),
            replace(first, sequence=4, motor_time_us=40000, read_mode="I2C",
                    motor_angle_rad=5.0),
            replace(first, sequence=5, motor_time_us=50000, read_mode="I2C",
                    motor_angle_rad=6.0),
        ]
        times, speeds = speed_data(history, "motor")
        self.assertEqual(times, [0.01, 0.02, 0.03, 0.04, 0.04, 0.05])
        self.assertTrue(math.isnan(speeds[0]))
        self.assertTrue(math.isnan(speeds[1]))
        # A amostra inválida não atualiza a referência: a velocidade cobre o vão.
        self.assertAlmostEqual(speeds[2], (4.0 - 2.0) / 0.02, places=6)
        self.assertTrue(math.isnan(speeds[3]) and math.isnan(speeds[4]))
        self.assertAlmostEqual(speeds[5], (6.0 - 5.0) / 0.01, places=6)

    def test_curves_data_uses_wrapped_pendulum_and_motor_speed(self):
        first = parse_line(LINE)
        history = [
            replace(first, motor_time_us=10000, motor_angle_rad=2.0),
            replace(first, sequence=2, motor_time_us=20000, motor_angle_rad=2.5,
                    pendulum_time_us=10600, pendulum_angle_rad=6.2),
        ]
        motor_times, motor_speeds = curves_data(history, ("motor",), ("filtered",))[
            ("motor", "filtered")]
        self.assertEqual(motor_times, [0.01, 0.02])
        self.assertTrue(math.isnan(motor_speeds[0]))
        self.assertAlmostEqual(motor_speeds[1], 50.0, places=6)
        _, pendulum_angles = curves_data(history, ("pendulum",), ("filtered",))[
            ("pendulum", "filtered")]
        self.assertAlmostEqual(pendulum_angles[1], 6.2 - math.tau)

    def test_i2c_speed_uses_its_own_time_and_ignores_zero_time(self):
        first = replace(parse_line(LINE), motor_i2c_time_us=10600,
                        motor_i2c_angle_rad=1.0, motor_i2c_valid=True,
                        motor_i2c_error=0)
        second = replace(first, sequence=2, motor_i2c_time_us=11600,
                         motor_i2c_angle_rad=1.2)
        empty = replace(first, sequence=3, motor_i2c_time_us=0,
                        motor_i2c_angle_rad=3.0)
        times, speeds = speed_data([first, empty, second], "motor", source="i2c")
        self.assertEqual(times, [0.0106, 0.0116])
        self.assertTrue(math.isnan(speeds[0]))
        self.assertAlmostEqual(speeds[1], 0.2 / 0.001, places=6)
        # A série filtrada lê motor_time_us; os carimbos do i2c não entram nela.
        times, speeds = speed_data([first, empty, second], "motor")
        self.assertEqual(times, [0.01])
        self.assertTrue(math.isnan(speeds[0]))


if __name__ == "__main__":
    unittest.main()
