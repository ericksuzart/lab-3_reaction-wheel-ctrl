"""Valida a representação de formulário dos ajustes da bancada."""

from dataclasses import replace
import math
import unittest

import pendulum_bench.settings as settings_module
from pendulum_bench.settings import (
    SETTINGS_FIELDS,
    WIRE_SETTINGS_FIELDS,
    BenchSettings,
    validate_settings,
)
from pendulum_bench.settings_view import (
    ADC_CURVE_FIELDS,
    CHECKBOX_SETTINGS,
    FILTER_TYPE_LABELS,
    READ_MODE_LABELS,
    SETTING_LABELS,
    SETTING_LIMITS,
    SETTING_SCALES,
    SETTING_STEPS,
    SnapshotUnavailableError,
    form_to_settings,
    settings_to_form,
)


class SettingsCatalogTests(unittest.TestCase):
    def test_every_field_has_label_and_mode_options(self):
        self.assertEqual(set(SETTING_LABELS), set(SETTINGS_FIELDS))
        for label in SETTING_LABELS.values():
            self.assertTrue(label.strip())
        self.assertEqual(set(READ_MODE_LABELS.values()), {"ANALOG", "I2C"})
        self.assertEqual(set(FILTER_TYPE_LABELS.values()), {0, 1, 2})

    def test_scales_and_steps_cover_every_numeric_field(self):
        numeric = set(SETTINGS_FIELDS) - {
            "read_mode", "filter_type", *CHECKBOX_SETTINGS, *ADC_CURVE_FIELDS,
        }
        self.assertEqual(set(SETTING_SCALES), numeric)
        self.assertEqual(set(SETTING_STEPS), numeric)
        for name in numeric:
            self.assertGreater(SETTING_SCALES[name], 0)
            self.assertGreater(SETTING_STEPS[name], 0)

    def test_limits_are_imported_instead_of_duplicated(self):
        self.assertIs(SETTING_LIMITS, settings_module.SETTING_LIMITS)
        self.assertEqual(set(SETTING_LIMITS), set(WIRE_SETTINGS_FIELDS))

    def test_steps_fit_measurement_resolution(self):
        for name in ("motor_resistance_mohm", "motor_inductance_d_uh", "motor_inductance_q_uh"):
            self.assertLessEqual(SETTING_STEPS[name], 0.001)
        self.assertLessEqual(SETTING_STEPS["motor_kv_milli"], 0.01)
        self.assertLessEqual(SETTING_STEPS["motor_zero_mdeg"], 0.1)
        self.assertLessEqual(SETTING_STEPS["pendulum_zero_mdeg"], 0.1)
        for name in ("lqr_angle_gain_micro", "lqr_pendulum_rate_gain_micro", "lqr_wheel_rate_gain_micro"):
            self.assertLessEqual(SETTING_STEPS[name], 0.0001)
        self.assertLessEqual(SETTING_STEPS["current_kp_milli"], 0.01)
        self.assertLessEqual(SETTING_STEPS["balance_max_rate_mdeg_s"], 0.001)


class SettingsFormTests(unittest.TestCase):
    def test_defaults_are_shown_in_interface_units(self):
        form = settings_to_form(BenchSettings())
        self.assertEqual(set(form), set(SETTINGS_FIELDS))
        self.assertEqual(form["read_mode"], "Analógico")
        self.assertEqual(form["filter_type"], "IIR · Butterworth")
        expected = {
            "motor_period_us": 5.0,
            "pendulum_period_us": 10.0,
            "i2c_hz": 400.0,
            "adc_vref_mv": 1.1,
            "motor_min_mv": 0.33,
            "motor_max_mv": 2.97,
            "motor_zero_mdeg": 0.0,
            "pendulum_min_mv": 0.33,
            "pendulum_max_mv": 2.97,
            "pendulum_zero_mdeg": 0.0,
            "motor_supply_mv": 12.0,
            "control_period_us": 5.0,
            "sample_timeout_us": 30.0,
            "sample_skew_us": 15.0,
            "pendulum_limit_mdeg": 15.0,
            "wheel_limit_mrad_s": 100.0,
            "torque_limit_unm": 0.01,
            "torque_constant_unm_a": 0.0,
            "current_limit_ma": 0.25,
            "motor_voltage_limit_mv": 2.0,
            "alignment_voltage_mv": 0.5,
            "current_kp_milli": 1.0,
            "current_ki_milli": 100.0,
            "motor_resistance_mohm": 0.0,
            "motor_inductance_d_uh": 0.0,
            "motor_inductance_q_uh": 0.0,
            "motor_kv_milli": 0.0,
            "balance_adaptation_time_ms": 5.0,
            "balance_max_offset_mdeg": 2.0,
            "balance_max_rate_mdeg_s": 0.1,
        }
        for name, value in expected.items():
            with self.subTest(name=name):
                self.assertAlmostEqual(form[name], value)
        self.assertEqual(form["i2c_timeout_ms"], 20)
        self.assertEqual(form["oversampling"], 8)
        self.assertEqual(form["motor_filter_cutoff_hz"], 20)
        self.assertEqual(form["telemetry_period_ms"], 5)
        self.assertEqual(form["filter_order"], 1)
        self.assertEqual(form["command_timeout_ms"], 1000)
        self.assertEqual(form["motor_pole_pairs"], 0)
        self.assertEqual(form["motor_rate_cutoff_hz"], 20)
        self.assertEqual(form["pendulum_rate_cutoff_hz"], 10)
        for name in CHECKBOX_SETTINGS:
            self.assertIs(form[name], bool(getattr(BenchSettings(), name)))
        self.assertEqual(form["motor_adc_correction_mv"], (0,) * 31)
        self.assertEqual(form["pendulum_adc_correction_mv"], (0,) * 31)

    def test_round_trip_preserves_all_wire_fields_and_adc_curves(self):
        settings = replace(
            BenchSettings(),
            motor_period_us=8000,
            pendulum_period_us=12000,
            i2c_hz=100000,
            i2c_timeout_ms=50,
            oversampling=16,
            motor_filter_cutoff_hz=25,
            adc_vref_mv=1150,
            motor_min_mv=200,
            motor_max_mv=3000,
            motor_zero_mdeg=123456,
            motor_reverse=1,
            pendulum_min_mv=100,
            pendulum_max_mv=3200,
            pendulum_zero_mdeg=234567,
            pendulum_reverse=1,
            telemetry_enabled=0,
            telemetry_period_ms=10,
            filter_type=0,
            filter_order=2,
            motor_supply_mv=24000,
            pendulum_filter_cutoff_hz=12,
            control_period_us=6000,
            sample_timeout_us=25000,
            sample_skew_us=12000,
            pendulum_limit_mdeg=30000,
            wheel_limit_mrad_s=150000,
            lqr_angle_gain_micro=-12000,
            lqr_pendulum_rate_gain_micro=34000,
            lqr_wheel_rate_gain_micro=-56000,
            torque_limit_unm=20000,
            torque_constant_unm_a=12345,
            current_limit_ma=300,
            motor_voltage_limit_mv=5000,
            alignment_voltage_mv=1000,
            current_kp_milli=1500,
            current_ki_milli=120000,
            command_timeout_ms=2000,
            motor_pole_pairs=7,
            motor_resistance_mohm=1234,
            motor_inductance_d_uh=567,
            motor_inductance_q_uh=890,
            motor_kv_milli=1234,
            motor_adc_correction_mv=tuple((index % 5) - 2 for index in range(31)),
            pendulum_adc_correction_mv=tuple((index % 7) - 3 for index in range(31)),
            motor_rate_cutoff_hz=25,
            pendulum_rate_cutoff_hz=12,
            balance_adaptation_enabled=1,
            balance_adaptation_time_ms=7000,
            balance_max_offset_mdeg=2500,
            balance_max_rate_mdeg_s=50,
        )
        validate_settings(settings)
        form = settings_to_form(settings)
        self.assertEqual(len(WIRE_SETTINGS_FIELDS), 48)
        for name in WIRE_SETTINGS_FIELDS:
            self.assertIn(name, form)
        for name in ADC_CURVE_FIELDS:
            self.assertEqual(len(form[name]), 31)
            self.assertEqual(form[name], getattr(settings, name))
        self.assertEqual(form_to_settings(form, BenchSettings()), settings)

    def test_partial_form_preserves_hidden_fields_and_adc_curves(self):
        base = replace(
            BenchSettings(),
            read_mode="I2C",
            motor_adc_correction_mv=tuple(range(31)),
            pendulum_adc_correction_mv=tuple(range(-30, 1)),
            motor_zero_mdeg=1000,
            pendulum_reverse=1,
        )
        form = {"motor_zero_mdeg": 90.0, "motor_reverse": True}
        settings = form_to_settings(form, base)
        self.assertEqual(settings.motor_zero_mdeg, 90000)
        self.assertEqual(settings.motor_reverse, 1)
        for name in set(SETTINGS_FIELDS) - set(form):
            with self.subTest(name=name):
                self.assertEqual(getattr(settings, name), getattr(base, name))

    def test_hidden_balance_max_offset_follows_pendulum_limit_only_when_limit_changes(self):
        base = replace(BenchSettings(), pendulum_limit_mdeg=15000, balance_max_offset_mdeg=2000)
        form = settings_to_form(base)
        form.pop("balance_max_offset_mdeg")
        self.assertEqual(form_to_settings(form, base), base)
        form["pendulum_limit_mdeg"] = 30.0
        updated = form_to_settings(form, base)
        self.assertEqual(updated.pendulum_limit_mdeg, 30000)
        self.assertEqual(updated.balance_max_offset_mdeg, 30000)

    def test_zero_and_direction_are_displayed_and_restored(self):
        settings = replace(
            BenchSettings(),
            motor_zero_mdeg=123456,
            pendulum_zero_mdeg=359999,
            motor_reverse=1,
            pendulum_reverse=0,
        )
        form = settings_to_form(settings)
        self.assertAlmostEqual(form["motor_zero_mdeg"], 123.456)
        self.assertAlmostEqual(form["pendulum_zero_mdeg"], 359.999)
        self.assertIs(form["motor_reverse"], True)
        self.assertIs(form["pendulum_reverse"], False)
        self.assertEqual(form_to_settings(form, BenchSettings()), settings)

    def test_mode_and_filter_labels_round_trip(self):
        settings = replace(BenchSettings(), read_mode="I2C", filter_type=1, filter_order=4)
        validate_settings(settings)
        form = settings_to_form(settings)
        self.assertEqual(form["read_mode"], "I2C")
        self.assertEqual(form["filter_type"], "FIR · Hamming")
        self.assertEqual(form_to_settings(form, BenchSettings()), settings)

    def test_no_filter_label_round_trip(self):
        settings = replace(BenchSettings(), filter_type=2, filter_order=1)
        validate_settings(settings)
        form = settings_to_form(settings)
        self.assertEqual(form["filter_type"], "Sem filtro")
        self.assertEqual(form_to_settings(form, BenchSettings()), settings)

    def test_invalid_values_are_rejected(self):
        cases = (
            ("motor_zero_mdeg", math.inf, "Zero do ângulo"),
            ("motor_zero_mdeg", math.nan, "Zero do ângulo"),
            ("motor_period_us", -1, None),
            ("motor_period_us", True, "Intervalo do motor"),
            ("motor_period_us", "5", "Intervalo do motor"),
            ("motor_reverse", "sim", "Inverter sentido"),
            ("read_mode", "PWM", "Leitura do ângulo"),
            ("filter_type", "Butterworth", "Tipo de filtro"),
            ("motor_min_mv", 3.5, None),
            ("motor_adc_correction_mv", (0,) * 30, "Curva ADC do motor"),
            ("motor_adc_correction_mv", (121,) + (0,) * 30, None),
        )
        for name, value, expected_text in cases:
            with self.subTest(name=name, value=value):
                with self.assertRaises(ValueError) as raised:
                    form_to_settings({name: value}, BenchSettings())
                if expected_text is not None:
                    self.assertIn(expected_text, str(raised.exception))

    def test_invalid_form_container_is_rejected(self):
        for form in (None, [], "motor_period_us=5"):
            with self.subTest(form=form), self.assertRaisesRegex(ValueError, "Formulário"):
                form_to_settings(form, BenchSettings())

    def test_missing_snapshot_is_explicit_and_never_assumes_defaults(self):
        calls = (
            lambda: settings_to_form(None),
            lambda: form_to_settings({"motor_period_us": 5.0}, None),
            lambda: form_to_settings({"motor_period_us": 5.0}),
            lambda: form_to_settings(settings_to_form(BenchSettings())),
        )
        for call in calls:
            with self.subTest(call=call):
                with self.assertRaises(SnapshotUnavailableError) as raised:
                    call()
                self.assertIsInstance(raised.exception, ValueError)
                self.assertIn("ainda não recebidos", str(raised.exception))
        with self.assertRaises(ValueError) as raised:
            settings_to_form(object())
        self.assertNotIsInstance(raised.exception, AttributeError)
        self.assertIn("Ajustes ativos inválidos", str(raised.exception))


if __name__ == "__main__":
    unittest.main()
