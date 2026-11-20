"""Identificação automática, comunicação e cancelamento da calibração LQR."""

from dataclasses import replace
from collections import deque
import math
from types import SimpleNamespace
import unittest
from queue import Queue
import threading
from unittest.mock import patch

from pendulum_bench.lqr import design_settings, identify_pendulum, identify_wheel
from pendulum_bench import TelemetrySample
from pendulum_bench.control import ControlStatus, MotorDiagnostic, MotorDriveDiagnostic, MotorResult
from pendulum_bench.lqr_calibration import (
    CANCEL_LQR_CALIBRATION, START_LQR_CALIBRATION, LqrCalibration,
    calibration_motor_period_us, position_motion, stop_rest_angle_ok,
)
from pendulum_bench.protocol import COMMAND, MOTOR_COMMAND, SET_COMMAND, FrameDecoder
from pendulum_bench.settings import ACTIONS, BenchSettings, SettingsReply, settings_from_values
from serial_fixtures import read_serial


WHEEL_INERTIA = .0008566368514
PENDULUM_INERTIA = .0047312482334
WHEEL_DAMPING = .00064705791
GRAVITY = 59.3023527135
QUANTUM = math.tau / 4096


def torque_at(time_s, pulses):
    value = 0
    for pulse_s, torque in pulses:
        if pulse_s <= time_s:
            value = torque
    return value


def quantized(angle_rad):
    return round(angle_rad / QUANTUM) * QUANTUM % math.tau


def wheel_capture(bias_nm=0):
    pulses = [(0, .025), (.25, -.025), (.5, 0), (.9, .04), (1.15, -.04), (1.4, 0)]
    angle, speed = 0.0, 0.0
    readings = []
    for step in range(4401):
        t = step * .0005
        if step % 10 == 0:
            readings.append((t, quantized(angle)))
        acceleration = (torque_at(t, pulses) + bias_nm - WHEEL_DAMPING * speed) / WHEEL_INERTIA
        angle += speed * .0005
        speed += acceleration * .0005
    return readings, pulses


def pendulum_capture(direction=1):
    angle = direction * math.radians(6)
    held = angle
    speed = direction * .2
    wheel_speed = 0.0
    pulses = [(0, .02), (.08, -.02), (.16, .02), (.24, -.02), (.32, 0)]
    readings = []
    for step in range(6000):
        t = step * .0005
        if step % 10 == 0:
            readings.append((t, quantized(angle)))
        torque = torque_at(t, pulses)
        acceleration = (GRAVITY * math.sin(angle) +
                        (WHEEL_DAMPING * wheel_speed - torque) / PENDULUM_INERTIA)
        wheel_acceleration = -acceleration + (torque - WHEEL_DAMPING * wheel_speed) / WHEEL_INERTIA
        angle += speed * .0005
        speed += acceleration * .0005
        wheel_speed += wheel_acceleration * .0005
        if abs(angle - held) > math.radians(65):
            break
    return readings, pulses, held


class IdentificationTests(unittest.TestCase):
    def test_stationary_adc_noise_does_not_reset_hold_but_release_is_detected(self):
        history = deque(maxlen=64)
        qualified_s = 0
        previous_angle = 0
        noisy_differences = 0
        for index in range(601):
            t = index * .005
            angle = math.radians(.32) * math.sin(math.tau * 17 * t)
            history.append((round(t * 1e6), angle % math.tau))
            speed, still = position_motion(history)
            qualified_s = qualified_s + .005 if still else 0
            noisy_differences += abs((angle - previous_angle) / .005) > .08
            previous_angle = angle
        self.assertGreater(noisy_differences, 100)
        self.assertGreater(qualified_s, 2)
        self.assertLess(abs(speed), .08)
        moving = [(index * 5000, (.3 * index * .005) % math.tau) for index in range(64)]
        speed, still = position_motion(moving)
        self.assertAlmostEqual(speed, .3)
        self.assertFalse(still)

    def test_wheel_inertia_and_friction_from_quantized_positions(self):
        readings, pulses = wheel_capture()
        result = identify_wheel(readings, pulses)
        self.assertAlmostEqual(result["inertia_kg_m2"], WHEEL_INERTIA, delta=WHEEL_INERTIA * .05)
        self.assertAlmostEqual(result["damping_nm_s"], WHEEL_DAMPING, delta=WHEEL_DAMPING * .1)

    def test_one_release_identifies_gravity_torque_and_equilibrium(self):
        settings = replace(BenchSettings(), torque_limit_unm=75000,
                           torque_constant_unm_a=125737, motor_resistance_mohm=11278)
        wheel = {"inertia_kg_m2": WHEEL_INERTIA, "damping_nm_s": WHEEL_DAMPING}
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                readings, pulses, held = pendulum_capture(direction)
                result = identify_pendulum(readings, pulses, wheel, settings, held)
                self.assertAlmostEqual(result["b"][1], -1 / PENDULUM_INERTIA, delta=30)
                self.assertAlmostEqual(result["a"][1][0], GRAVITY, delta=8)
                self.assertLess(min(result["pendulum_zero_mdeg"], 360000 - result["pendulum_zero_mdeg"]), 1500)
                self.assertTrue(any(design_settings(result).values()))

    def test_current_bias_is_separated_from_wheel_friction(self):
        readings, pulses = wheel_capture(bias_nm=.0007)
        result = identify_wheel(readings, pulses)
        self.assertAlmostEqual(result["inertia_kg_m2"], WHEEL_INERTIA, delta=WHEEL_INERTIA * .05)
        self.assertAlmostEqual(result["damping_nm_s"], WHEEL_DAMPING, delta=WHEEL_DAMPING * .1)
        self.assertAlmostEqual(result["bias_torque_nm"], .0007, delta=.0001)

    def test_incomplete_or_constant_capture_is_rejected(self):
        readings, pulses = wheel_capture()
        with self.assertRaises(ValueError):
            identify_wheel([(t, 0) for t, _ in readings], pulses)
        wheel = {"inertia_kg_m2": WHEEL_INERTIA, "damping_nm_s": WHEEL_DAMPING}
        with self.assertRaises(ValueError):
            identify_pendulum([(t, math.radians(5)) for t, _ in readings], pulses,
                              wheel, replace(BenchSettings(), torque_limit_unm=75000,
                                             torque_constant_unm_a=125737, motor_resistance_mohm=11278), 0)

    def test_gaps_and_time_regression_cannot_produce_gains(self):
        readings, pulses = wheel_capture()
        for invalid in (readings[::20], list(reversed(readings))):
            with self.subTest(count=len(invalid)), self.assertRaises(ValueError):
                identify_wheel(invalid, pulses)


class StopRestAngleTests(unittest.TestCase):
    def test_support_range_accepts_80_to_100_degrees_only(self):
        for angle_deg in (80, 90, 100, -80, -90, -100, 270):
            with self.subTest(angle_deg=angle_deg):
                self.assertTrue(stop_rest_angle_ok(math.radians(angle_deg)))
        for angle_deg in (79, 101, -79, -101, 0, 35, -46):
            with self.subTest(angle_deg=angle_deg):
                self.assertFalse(stop_rest_angle_ok(math.radians(angle_deg)))


class CalibrationPeriodTests(unittest.TestCase):
    def test_large_wheel_limit_shortens_motor_period_below_wrap_guard(self):
        guard = math.pi / 2
        cases = (("ANALOG", 20000, 5000), ("ANALOG", 100000, 5000),
                 ("ANALOG", 500000, 2827), ("ANALOG", 1000000, 1413),
                 ("I2C", 500000, 2000), ("I2C", 100000, 2000))
        for read_mode, wheel_limit_mrad_s, expected_us in cases:
            with self.subTest(read_mode=read_mode, wheel_limit_mrad_s=wheel_limit_mrad_s):
                settings = BenchSettings(read_mode=read_mode,
                                         wheel_limit_mrad_s=wheel_limit_mrad_s)
                period_us = calibration_motor_period_us(settings)
                self.assertGreaterEqual(period_us, 1000)
                self.assertEqual(period_us, expected_us)
                self.assertLess(wheel_limit_mrad_s / 1000 * period_us / 1e6, guard)


class SimulatedBoard:
    """Planta com batentes, encoder quantizado, corrente e tensão limitadas."""

    def __init__(self):
        self.settings = replace(BenchSettings(), torque_constant_unm_a=125737, motor_resistance_mohm=11278,
                                current_limit_ma=2000, torque_limit_unm=75000,
                                motor_voltage_limit_mv=6928, motor_supply_mv=14000,
                                alignment_voltage_mv=2000, motor_pole_pairs=7, pendulum_zero_mdeg=175720)
        self.original = self.settings
        self.stored_settings = self.settings
        self.events = deque()
        self.actions = []
        self.mode = "off"
        self.calibrated = False
        self.alignment_start = None
        self.t = 0
        self.theta, self.rate, self.wheel_angle, self.wheel_rate = math.radians(-88), 0, 0, 0
        self.left_stop_rad, self.right_stop_rad = math.radians(-88), math.radians(88)
        self.torque = self.delivered = self.voltage = 0
        self.fault = 0
        self.speed_estimate = self.wheel_estimate = 0
        self.previous_theta = self.previous_wheel = None
        self.human_phase = None
        self.human_start = None
        self.human_angle = None
        self.release_given = False

    def write(self, packet):
        kind, payload = FrameDecoder().feed(packet)[0]
        request_id, action_id = COMMAND.unpack(payload[:COMMAND.size])
        action = ACTIONS[action_id]
        self.actions.append(action)
        if action == "SET":
            _, _, mode, *values = SET_COMMAND.unpack(payload)
            self.settings = settings_from_values("I2C" if mode else "ANALOG", values)
            self.mode, self.calibrated, self.fault = "off", False, 0
            self.previous_theta = self.previous_wheel = None
        elif action == "DISABLE":
            self.mode = "off"
        elif action == "SAVE":
            if self.mode != "off":
                raise AssertionError("SAVE recebido com motor ligado")
            self.stored_settings = self.settings
        elif action == "CALIBRATE":
            self.alignment_start = self.t
            self.mode = "align"
        elif action == "MOTOR":
            values = MOTOR_COMMAND.unpack(payload)
            self.torque = values[3] / 1e6
            self.mode = "torque"
        elif action == "ENABLE":
            self.mode, self.fault = "lqr", 0
        self.events.append(SettingsReply(action, request_id, "OK", self.settings))
        return len(packet)

    def step(self, index, phase):
        self.t = index * .001
        dt = .001
        if phase in ("wait_identification", "wait_validation"):
            if phase != self.human_phase:
                self.human_phase, self.human_start, self.human_angle = phase, self.t, self.theta
                self.release_given = False
            elapsed = self.t - self.human_start
            target = math.radians(6 if phase == "wait_identification" else 2)
            if elapsed < 3.5:
                weight = min(1, elapsed / .7)
                self.theta = self.human_angle + (target - self.human_angle) * weight
                self.rate = 0
                self.wheel_rate = 0
            elif not self.release_given:
                self.rate, self.release_given = .2, True
        held = phase in ("wait_identification", "wait_validation") and not self.release_given
        angle = math.remainder(self.theta + math.pi - math.radians(self.settings.pendulum_zero_mdeg / 1000),
                               math.tau)
        if index % 5 == 0:
            measured = round(angle / QUANTUM) * QUANTUM
            if self.previous_theta is not None:
                derivative = (measured - self.previous_theta) / .005
                self.speed_estimate += .005 / (.005 + 1 / (math.tau * 20)) * (derivative - self.speed_estimate)
            self.previous_theta = measured
            wheel_measured = quantized(self.wheel_angle)
            if self.previous_wheel is not None:
                derivative = math.remainder(wheel_measured - self.previous_wheel, math.tau) / .005
                self.wheel_estimate += .005 / (.005 + 1 / (math.tau * 40)) * (derivative - self.wheel_estimate)
            self.previous_wheel = wheel_measured
            if self.mode == "lqr":
                self.torque = -(self.settings.lqr_angle_gain_micro * measured +
                                self.settings.lqr_pendulum_rate_gain_micro * self.speed_estimate +
                                self.settings.lqr_wheel_rate_gain_micro * self.wheel_estimate) / 1e6
                limit = self.settings.torque_limit_unm / 1e6
                self.torque = max(-limit, min(limit, self.torque))
                if abs(angle) > math.radians(self.settings.pendulum_limit_mdeg / 1000):
                    self.mode, self.fault = "off", 5
        if self.mode in ("lqr", "torque"):
            kt = self.settings.torque_constant_unm_a / 1e6
            resistance = self.settings.motor_resistance_mohm / 1000
            limit_v = self.settings.motor_voltage_limit_mv / 1000
            self.voltage = max(-limit_v, min(limit_v, resistance * self.torque / kt + kt / 1.5 * self.wheel_rate))
            self.delivered = (self.voltage - kt / 1.5 * self.wheel_rate) / resistance * kt
        else:
            self.delivered = self.voltage = 0
        acceleration = (GRAVITY * math.sin(self.theta) +
                        (WHEEL_DAMPING * self.wheel_rate - self.delivered) / PENDULUM_INERTIA)
        wheel_acceleration = -acceleration + (self.delivered - WHEEL_DAMPING * self.wheel_rate) / WHEEL_INERTIA
        stop_rad = self.right_stop_rad if self.theta >= 0 else abs(self.left_stop_rad)
        if (not held and abs(self.theta) >= stop_rad - 1e-9
                and self.theta * acceleration > 0 and self.theta * self.rate >= 0):
            acceleration, self.rate = 0, 0
            wheel_acceleration = (self.delivered - WHEEL_DAMPING * self.wheel_rate) / WHEEL_INERTIA
        if not held:
            self.theta += self.rate * dt
            self.rate += acceleration * dt
            if abs(self.theta) > stop_rad:
                self.theta = math.copysign(stop_rad, self.theta)
                self.rate = 0
                wheel_acceleration = (self.delivered - WHEEL_DAMPING * self.wheel_rate) / WHEEL_INERTIA
        self.wheel_angle += self.wheel_rate * dt
        self.wheel_rate += wheel_acceleration * dt
        time_us = 1000000 + round(self.t * 1e6)
        if index % 5 == 0:
            pa = quantized(self.theta + math.pi - math.radians(self.settings.pendulum_zero_mdeg / 1000))
            ma = quantized(self.wheel_angle)
            self.events.append(TelemetrySample(index, index, time_us, self.settings.read_mode,
                time_us, pa, True, 0, -1, time_us, ma, True, 0, -1, 0, 0, pa, ma,
                time_us, pa, True, 0, time_us, ma, True, 0, 103, 103))
        if index % 50 == 0:
            alignment_stage = 1
            if self.mode == "align":
                if self.t - self.alignment_start > .3:
                    self.mode, self.calibrated, alignment_stage = "off", True, 5
                else:
                    alignment_stage = 2
            elif self.calibrated:
                alignment_stage = 5
            self.events.append(MotorResult(time_us, alignment_stage, 100, 0, 7, 11278, 1739, 1162, 113920, 125737))
            self.events.append(ControlStatus(time_us, int(self.mode == "lqr"), int(self.mode == "align"),
                int(self.calibrated), 1, self.fault, 0, round(angle * 1e6), round(self.speed_estimate * 1e6),
                round(self.wheel_estimate * 1e6), round(self.torque * 1e6) if self.mode == "lqr" else 0,
                round(-self.torque / .125737 * 1000) if self.mode in ("lqr", "torque") else 0,
                0, round(-self.delivered / .125737 * 1000), 0))
            enabled = int(self.mode in ("lqr", "torque", "align"))
            duty = 1024 if enabled else 0
            self.events.append(MotorDriveDiagnostic(time_us, enabled, enabled, duty, duty, duty, 0,
                round(self.voltage * 1000), time_us, 0, 0, round(self.wheel_rate * 1e6), 1))
            self.events.append(MotorDiagnostic(time_us, 0, 0, 0, 0, 0, 500, 30000, 1,
                round(abs(self.delivered / .125737) * 1e6), 0, 0, 2000000))


class AutomaticSequenceTests(unittest.TestCase):
    def test_release_detection_requires_two_seconds_still_before_arming(self):
        board = SimulatedBoard()
        board.settings = replace(board.settings, read_mode="I2C")
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.pending = None
        board.events.clear()
        calibration.original = calibration.settings = board.settings
        calibration._enter("wait_validation", 0)
        for index in range(3201):
            board.step(index, calibration.phase)
            while board.events:
                calibration.update(board.events.popleft(), board.t)
            calibration.update(None, board.t)
            if index == 2400:
                self.assertFalse(calibration.release_armed)
                self.assertNotIn("ENABLE", board.actions)
        self.assertTrue(calibration.release_armed)
        self.assertEqual(calibration.phase, "wait_validation")
        self.assertEqual(board.mode, "off")

    def run_sequence(self, intervene=None, maximum_s=60, board=None, reply_filter=None):
        board, notices = board or SimulatedBoard(), []
        calibration = LqrCalibration(board.write, notices.append, 0)
        phases = set()
        for index in range(round(maximum_s * 1000)):
            phases.add(calibration.phase)
            board.step(index, calibration.phase)
            if intervene is not None:
                intervene(board, calibration, index)
            while board.events:
                event = board.events.popleft()
                if reply_filter is not None and isinstance(event, SettingsReply):
                    event = reply_filter(event, board)
                calibration.update(event, board.t)
            calibration.update(None, board.t)
            if not calibration.active:
                return board, notices, phases
        self.fail(f"A rotina não concluiu: {calibration.phase} · {notices[-1]}")

    def test_slow_host_frame_does_not_abort_the_routine(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.pending = None
        calibration.original = calibration.settings = board.settings
        calibration._enter("offsets_wheel", 0)
        calibration.last_sample_s = 0
        # A thread da GUI segura o GIL durante um quadro lento; os eventos chegam
        # atrasados, mas a placa continuou adquirindo.
        calibration.update(None, .6)
        self.assertTrue(calibration.active)
        self.assertEqual(calibration.phase, "offsets_wheel")
        self.assertIsNone(calibration.failure)

    def test_late_motor_confirmation_tolerates_a_slow_host_frame(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.original = calibration.settings = board.settings
        calibration.pending = (1, "MOTOR", 0, None, None)
        calibration.last_sample_s = 0
        calibration._tick(.3)
        self.assertIsNotNone(calibration.pending)
        with self.assertRaisesRegex(ValueError, "Sem confirmação serial"):
            calibration._tick(.5)

    def test_tune_blocks_may_take_seconds_without_aborting(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.settings = board.settings
        calibration.model = {}
        calibration.pending = None
        calibration.phase = "tune"
        calibration.phase_started_s = 0
        calibration.last_sample_s = 0
        calibration.tuner = iter(({"progress": 1.0, "best": {
            "settings": {}, "state_weights": [1, 1, 1], "torque_weight": 1}},))
        # A sintonia roda em bloco e nenhuma amostra é processada por segundos;
        # a placa continua adquirindo e a rotina não pode abortar por isso.
        calibration._tick(3.0)
        self.assertTrue(calibration.active)
        self.assertIsNone(calibration.failure)
        self.assertEqual(calibration.phase, "tune")
        calibration.last_board_us = 12345
        calibration._tick(3.1)  # StopIteration: aplica os ganhos
        self.assertTrue(calibration.active)
        self.assertEqual(calibration.phase, "apply")
        self.assertEqual(calibration.last_board_us, 0)

    def test_tune_tolerates_truncated_or_delayed_frames(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.settings = board.settings
        calibration.phase = "tune"
        calibration.last_board_us = 1000
        calibration._sample(SimpleNamespace(time_us=10_000_000), 1.0)
        self.assertEqual(calibration.last_board_us, 10_000_000)

    def test_other_phases_still_require_fresh_samples(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.settings = board.settings
        calibration.phase = "offsets_wheel"
        calibration.phase_started_s = 0
        calibration.last_sample_s = 0
        with self.assertRaisesRegex(ValueError, "deixou de atualizar"):
            calibration._tick(1.5)

    def test_board_timestamp_gap_aborts_the_routine(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.pending = None
        calibration.original = calibration.settings = board.settings
        calibration._enter("offsets_wheel", 0)
        board.step(50, "idle")
        sample = next(event for event in board.events if isinstance(event, TelemetrySample))
        calibration.update(sample, .1)
        self.assertTrue(calibration.active)
        late = replace(sample, time_us=sample.time_us + 600000)
        calibration.update(late, .2)
        self.assertEqual(calibration.phase, "rollback_stop")
        self.assertIn("deixou de atualizar", calibration.failure)

    def _wheel_phase_calibration(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.pending = None
        calibration.original = calibration.settings = board.settings
        board.step(50, "idle")
        sample = next(event for event in board.events if isinstance(event, TelemetrySample))
        calibration.update(sample, .1)
        calibration._enter("wheel", .1)
        calibration.steps = []
        calibration.pending = None
        calibration.history.clear()
        return sample, calibration

    @staticmethod
    def _wheel_sample(sample, angle_deg, time_us):
        angle = math.radians(angle_deg)
        return replace(sample, time_us=time_us, pendulum_time_us=time_us - 1000,
                       motor_time_us=time_us - 1000, pendulum_angle_rad=angle,
                       pendulum_raw_angle_rad=angle)

    def test_small_pendulum_settling_does_not_abort_the_wheel_measurement(self):
        sample, calibration = self._wheel_phase_calibration()
        base = sample.time_us
        calibration.update(self._wheel_sample(sample, 88.0, base + 250000), .35)
        calibration.update(self._wheel_sample(sample, 89.2, base + 500000), .60)
        self.assertTrue(calibration.active)
        self.assertIsNone(calibration.failure)

    def test_wheel_measurement_aborts_when_pendulum_leaves_the_support(self):
        sample, calibration = self._wheel_phase_calibration()
        base = sample.time_us
        calibration.update(self._wheel_sample(sample, 88.0, base + 250000), .35)
        calibration.update(self._wheel_sample(sample, 70.0, base + 500000), .60)
        self.assertEqual(calibration.phase, "rollback_stop")
        self.assertIn("saiu do apoio", calibration.failure)

    def test_preparation_never_increases_the_applied_torque_limit(self):
        for torque_limit_unm in (5000, 10000, 75000, 200000):
            with self.subTest(torque_limit_unm=torque_limit_unm):
                board = SimulatedBoard()
                calibration = LqrCalibration(board.write, lambda notice: None, 0)
                calibration.original = replace(board.settings, torque_limit_unm=torque_limit_unm)
                calibration._prepare_settings()
                self.assertLessEqual(calibration.settings.torque_limit_unm, torque_limit_unm)
                self.assertEqual(calibration.settings.current_limit_ma, board.settings.current_limit_ma)
                self.assertEqual(calibration.settings.motor_voltage_limit_mv,
                                 board.settings.motor_voltage_limit_mv)

    def test_preparation_keeps_the_active_control_period(self):
        for control_period_us in (2000, 1000):
            with self.subTest(control_period_us=control_period_us):
                board = SimulatedBoard()
                board.settings = replace(board.settings, control_period_us=control_period_us)
                calibration = LqrCalibration(board.write, lambda notice: None, 0)
                calibration.original = board.settings
                calibration._prepare_settings()
                self.assertEqual(calibration.settings.control_period_us, control_period_us)

    def test_sequence_keeps_the_active_control_period_in_the_saved_gains(self):
        for control_period_us in (2000, 1000):
            with self.subTest(control_period_us=control_period_us):
                board = SimulatedBoard()
                board.settings = board.original = replace(
                    board.settings, control_period_us=control_period_us)
                board, notices, _ = self.run_sequence(board=board)
                self.assertEqual(notices[-1]["phase"], "complete", notices[-1])
                saved = board.stored_settings
                self.assertEqual(saved.control_period_us, control_period_us)
                # Para a fonte analógica o modelo do aviso já contém os pesos da
                # sintonia; os ganhos gravados são o design nesse período.
                expected = design_settings(notices[-1]["model"])
                self.assertEqual(saved.lqr_angle_gain_micro,
                                 expected["lqr_angle_gain_micro"])
                self.assertEqual(saved.lqr_pendulum_rate_gain_micro,
                                 expected["lqr_pendulum_rate_gain_micro"])
                self.assertEqual(saved.lqr_wheel_rate_gain_micro,
                                 expected["lqr_wheel_rate_gain_micro"])

    def test_complete_sequence_saves_validated_settings_and_reads_them_back(self):
        board, notices, phases = self.run_sequence()
        self.assertEqual(notices[-1]["phase"], "complete", notices[-1])
        self.assertIn("wait_identification", phases)
        self.assertIn("wait_validation", phases)
        self.assertEqual(board.actions.count("SAVE"), 1)
        self.assertEqual(board.actions[-2:], ["SAVE", "GET"])
        self.assertIn("salva na NVS", notices[-1]["message"])
        self.assertEqual(board.stored_settings, board.settings)
        self.assertEqual(board.mode, "off")
        self.assertGreater(notices[-1]["model"]["validation"]["duration_s"], 24.9)
        self.assertNotEqual(board.settings.lqr_angle_gain_micro, 0)
        self.assertEqual(board.settings.current_limit_ma, board.original.current_limit_ma)
        self.assertEqual(board.settings.motor_voltage_limit_mv, board.original.motor_voltage_limit_mv)
        self.assertLessEqual(board.settings.torque_limit_unm, board.original.torque_limit_unm)

    def test_both_sources_complete_without_using_comparison_i2c(self):
        for mode in ("ANALOG", "I2C"):
            with self.subTest(mode=mode):
                board = SimulatedBoard()
                board.settings = board.original = replace(board.settings, read_mode=mode)

                def remove_comparison(board, calibration, index):
                    board.events = deque(replace(event, pendulum_i2c_valid=False, motor_i2c_valid=False,
                                                 pendulum_i2c_angle_rad=math.pi, motor_i2c_angle_rad=math.pi,
                                                 pendulum_i2c_time_us=0, motor_i2c_time_us=0)
                                         if isinstance(event, TelemetrySample) else event for event in board.events)

                board, notices, _ = self.run_sequence(remove_comparison, board=board)
                self.assertEqual(notices[-1]["phase"], "complete", notices[-1])
                self.assertEqual(board.stored_settings.read_mode, mode)
                self.assertEqual(board.settings.read_mode, mode)
                if mode == "ANALOG":
                    self.assertEqual(board.settings.oversampling, 4)

    def test_identification_uses_primary_raw_positions_and_timestamps(self):
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        board.step(50, "idle")
        sample = next(event for event in board.events if isinstance(event, TelemetrySample))
        sample = replace(sample, pendulum_time_us=1004000, pendulum_raw_angle_rad=.25,
                         pendulum_angle_rad=.1, pendulum_i2c_angle_rad=2, pendulum_i2c_time_us=3)
        calibration.readings = [(2, sample)]
        calibration.controls = [(2, replace(next(event for event in board.events
                                                 if isinstance(event, ControlStatus)), current_q_ma=100))]
        self.assertEqual(calibration._timed_readings("pendulum")[0], [(1.004, .25)])

    def test_invalid_primary_during_actuation_stops_despite_valid_i2c(self):
        def invalidate_primary(board, calibration, index):
            if calibration.phase == "wheel":
                board.events = deque(replace(event, pendulum_valid=False, pendulum_error=264)
                                     if isinstance(event, TelemetrySample) else event for event in board.events)
        board, notices, _ = self.run_sequence(invalidate_primary)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("fonte ANALOG", notices[-1]["message"])
        self.assertEqual(board.mode, "off")
        self.assertNotIn("SAVE", board.actions)

    def test_adc_limit_after_pulses_uses_only_valid_free_fall_segment(self):
        def cross_adc_limit(board, calibration, index):
            if (calibration.phase == "identify" and calibration.probe_stopped
                    and abs(board.theta - calibration.held_angle_rad) > math.radians(40)):
                self.assertEqual(board.mode, "off")
                board.events = deque(replace(event, pendulum_valid=False, pendulum_error=264)
                                     if isinstance(event, TelemetrySample) else event for event in board.events)
        board, notices, _ = self.run_sequence(cross_adc_limit)
        self.assertEqual(notices[-1]["phase"], "complete", notices[-1])
        self.assertAlmostEqual(notices[-1]["model"]["a"][1][0], GRAVITY, delta=8)
        self.assertEqual(board.mode, "off")

    def test_invalid_adc_during_positioning_resets_release_and_keeps_bridge_off(self):
        board = SimulatedBoard()
        notices = []
        calibration = LqrCalibration(board.write, notices.append, 0)
        calibration.pending = None
        board.events.clear()
        calibration.original = calibration.settings = board.settings
        calibration._enter("wait_validation", 0)
        board.step(5, "idle")
        sample = next(event for event in board.events if isinstance(event, TelemetrySample))
        calibration.release_armed = True
        calibration.still_since_s = 0
        calibration.history.append((1, 0))
        calibration.update(replace(sample, pendulum_valid=False, pendulum_error=264), .005)
        self.assertTrue(calibration.active)
        self.assertEqual(calibration.phase, "wait_validation")
        self.assertFalse(calibration.release_armed)
        self.assertIsNone(calibration.still_since_s)
        self.assertFalse(calibration.history)
        self.assertNotIn("ENABLE", board.actions)
        self.assertEqual(board.mode, "off")

    def test_save_failure_keeps_validated_settings_and_does_not_claim_success(self):
        def reject_save(event, board):
            return replace(event, status="ERROR", settings=None) if event.action == "SAVE" else event
        board, notices, _ = self.run_sequence(reply_filter=reject_save)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("gravação na NVS sem confirmação", notices[-1]["message"])
        self.assertNotEqual(board.settings, board.original)
        self.assertEqual(board.mode, "off")

    def test_save_ack_must_match_the_validated_settings(self):
        def mismatch(event, board):
            return replace(event, settings=board.original) if event.action == "SAVE" else event
        board, notices, _ = self.run_sequence(reply_filter=mismatch)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("diferentes", notices[-1]["message"])
        self.assertEqual(board.mode, "off")

    def test_get_after_save_must_match_before_reporting_success(self):
        def mismatch(event, board):
            if event.action == "GET" and "SAVE" in board.actions:
                return replace(event, settings=board.original)
            return event
        board, notices, _ = self.run_sequence(reply_filter=mismatch)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertEqual(board.mode, "off")
        self.assertEqual(board.settings, board.stored_settings)

    def test_lost_save_ack_does_not_restore_old_ram_over_committed_settings(self):
        def lose_reply(event, board):
            return None if event.action == "SAVE" else event
        board, notices, _ = self.run_sequence(reply_filter=lose_reply)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("sem confirmação", notices[-1]["message"])
        self.assertEqual(board.settings, board.stored_settings)
        self.assertNotEqual(board.settings, board.original)
        self.assertEqual(board.mode, "off")

    def test_cancel_during_pulse_stops_and_restores_original_settings(self):
        def cancel(board, calibration, index):
            if calibration.phase == "wheel" and calibration.step_index == 1:
                calibration.cancel("Cancelado no teste.", board.t, requested=True)
        board, notices, _ = self.run_sequence(cancel)
        self.assertEqual(notices[-1]["phase"], "cancelled")
        self.assertEqual(board.mode, "off")
        self.assertEqual(board.settings, board.original)
        self.assertNotIn("SAVE", board.actions)

    def test_identification_finishes_before_a_closer_measured_stop(self):
        # A guarda de apoio exige o batente medido perto de ±90°, então um
        # ensaio integrado não alcança mais um repouso medido a menos de 65°.
        # A regra de encerramento antecipado continua verificada diretamente.
        board = SimulatedBoard()
        calibration = LqrCalibration(board.write, lambda value: None, 0)
        calibration.pending = None
        calibration.settings = board.settings
        calibration.phase = "identify"
        calibration.probe_stopped = True
        calibration.held_angle_rad = 0
        calibration.rest_angle_rad = math.radians(60)
        board.events.clear()
        board.step(50, "idle")
        sample = next(event for event in board.events if isinstance(event, TelemetrySample))
        for angle_deg, expected_phase in ((54, "identify"), (56, "identify_stop")):
            moved = replace(sample, time_us=1000000 + angle_deg,
                            pendulum_time_us=1000000 + angle_deg,
                            pendulum_angle_rad=math.radians(angle_deg))
            calibration.update(moved, .1 + angle_deg / 1000)
            self.assertEqual(calibration.phase, expected_phase)
        self.assertEqual(board.actions[-1], "DISABLE")

    def test_initial_center_position_waits_for_support_before_actuating(self):
        board = SimulatedBoard()
        board.theta = 0

        def place_on_stop(board, calibration, index):
            if board.t < 4:
                self.assertNotIn("CALIBRATE", board.actions)
                board.theta, board.rate = 0, 0
            elif calibration.phase == "offsets_wheel":
                board.theta, board.rate = board.left_stop_rad, 0
        board, notices, _ = self.run_sequence(place_on_stop, board=board)
        self.assertEqual(notices[-1]["phase"], "complete", notices[-1])

    def test_known_zero_off_support_blocks_wheel_measurement_and_guides(self):
        board = SimulatedBoard()
        # Haste parada a -46° do zero aplicado, fora da faixa de apoio de 80-100°.
        off_support_theta = math.radians(-46 - 4.28)
        notices = []
        calibration = LqrCalibration(board.write, notices.append, 0)
        for index in range(4000):
            board.theta, board.rate = off_support_theta, 0
            board.step(index, calibration.phase)
            while board.events:
                calibration.update(board.events.popleft(), board.t)
            calibration.update(None, board.t)
            if not calibration.active:
                break
        self.assertTrue(calibration.active, notices[-1])
        self.assertEqual(calibration.phase, "offsets_wheel")
        self.assertNotIn("MOTOR", board.actions)
        self.assertEqual(board.mode, "off")
        guidance = [notice["message"] for notice in notices
                    if "Apoie a haste no batente" in notice["message"]]
        self.assertTrue(guidance)
        self.assertIn("-46.0", guidance[-1])
        self.assertIn("±90°", guidance[-1])
        self.assertIn("refaça o centro dos batentes", guidance[-1])

    def test_supported_pendulum_and_stopped_wheel_start_the_wheel_steps(self):
        board = SimulatedBoard()
        board.theta, board.rate = board.right_stop_rad, 0
        notices = []
        calibration = LqrCalibration(board.write, notices.append, 0)
        for index in range(15000):
            board.step(index, calibration.phase)
            while board.events:
                calibration.update(board.events.popleft(), board.t)
            calibration.update(None, board.t)
            if not calibration.active or (calibration.phase == "wheel"
                                          and calibration.step_index == len(calibration.steps)):
                break
        self.assertTrue(calibration.active, notices[-1])
        self.assertEqual(calibration.phase, "wheel")
        self.assertEqual(board.actions.count("MOTOR"), 6)
        self.assertEqual(board.mode, "torque")

    def test_wheel_measurement_does_not_start_without_stop_support(self):
        board = SimulatedBoard()
        off_support_theta = math.radians(-46 - 4.28)
        notices = []
        calibration = LqrCalibration(board.write, notices.append, 0)
        for index in range(20000):
            if calibration.phase in ("align_wheel", "wheel_rest"):
                board.theta, board.rate = off_support_theta, 0
            board.step(index, calibration.phase)
            while board.events:
                calibration.update(board.events.popleft(), board.t)
            calibration.update(None, board.t)
            if not calibration.active:
                break
        self.assertFalse(calibration.active)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("não foi iniciada por falta de apoio nos batentes", notices[-1]["message"])
        self.assertIn("-46.0", notices[-1]["message"])
        self.assertIn("refaça o centro dos batentes", notices[-1]["message"])
        self.assertNotIn("MOTOR", board.actions)
        self.assertEqual(board.mode, "off")
        waiting = [notice["message"] for notice in notices
                   if "Aguardando a roda parar com a haste" in notice["message"]]
        self.assertTrue(waiting)

    def test_wait_for_operator_has_no_arbitrary_deadline_and_keeps_motor_off(self):
        board, notices = SimulatedBoard(), []
        calibration = LqrCalibration(board.write, notices.append, 0)
        for index in range(10000):
            board.step(index, "idle")
            while board.events:
                calibration.update(board.events.popleft(), board.t)
            calibration.update(None, board.t)
            if calibration.phase == "wait_identification":
                break
        self.assertEqual(calibration.phase, "wait_identification")
        commands_before = len(board.actions)
        for later in range(index + 100, index + 130000, 100):
            board.step(later, "idle")
            while board.events:
                calibration.update(board.events.popleft(), board.t)
            calibration.update(None, board.t)
        self.assertTrue(calibration.active)
        self.assertEqual(calibration.phase, "wait_identification")
        self.assertEqual(board.mode, "off")
        self.assertEqual(len(board.actions), commands_before)

    def test_driver_fault_stops_without_retry_and_restores(self):
        def fault(board, calibration, index):
            if calibration.phase == "wheel" and calibration.step_index == 1:
                board.events.appendleft(MotorDiagnostic(1000000 + index * 1000, 8, 0, 0x103,
                                                        0, 0, 500, 30000, 1, 2100000, 0, 0, 2000000))
        board, notices, _ = self.run_sequence(fault)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("corrente", notices[-1]["message"])
        self.assertEqual(board.settings, board.original)
        self.assertEqual(board.mode, "off")
        self.assertNotIn("SAVE", board.actions)
        self.assertEqual(board.actions.count("CALIBRATE"), 1)

    def test_stale_acquisition_cannot_leave_a_pulse_running(self):
        def stop_samples(board, calibration, index):
            if calibration.phase == "wheel":
                board.events = deque(event for event in board.events if not isinstance(event, TelemetrySample))
        board, notices, _ = self.run_sequence(stop_samples)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("aquisição", notices[-1]["message"])
        self.assertEqual(board.mode, "off")
        self.assertEqual(board.settings, board.original)

    def test_rejected_pole_measurement_retries_once_after_rest(self):
        inserted = False

        def reject_once(board, calibration, index):
            nonlocal inserted
            if calibration.phase == "align_wheel" and not inserted:
                inserted = True
                board.events.appendleft(MotorDiagnostic(1000000 + index * 1000, 10, 4, 0x108,
                                                        0, 0, 500, 30000, 1, 200000, 0, 0, 2000000))
        board, notices, phases = self.run_sequence(reject_once)
        self.assertEqual(notices[-1]["phase"], "complete", notices[-1])
        self.assertIn("retry_alignment_wait", phases)
        self.assertEqual(board.actions.count("CALIBRATE"), 3)

    def test_reset_is_not_interpreted_as_a_new_release(self):
        def reset(board, calibration, index):
            if calibration.phase == "wheel":
                for event in list(board.events):
                    if isinstance(event, TelemetrySample):
                        board.events.appendleft(replace(event, time_us=1))
                        break
        board, notices, _ = self.run_sequence(reset)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("reiniciou", notices[-1]["message"])
        self.assertEqual(board.mode, "off")

    def test_large_disturbance_fails_validation_without_rearming(self):
        def push(board, calibration, index):
            if calibration.phase == "validate" and board.t - calibration.phase_started_s > 2:
                board.theta = math.radians(25)
        board, notices, _ = self.run_sequence(push)
        self.assertEqual(notices[-1]["phase"], "error")
        self.assertIn("Validação interrompida", notices[-1]["message"])
        self.assertEqual(board.actions.count("ENABLE"), 1)
        self.assertEqual(board.settings, board.original)
        self.assertEqual(board.mode, "off")

    def test_unconfirmed_stop_is_reported_without_claiming_motor_is_off(self):
        notices = []
        calibration = LqrCalibration(lambda data: len(data), notices.append, 0)
        calibration.update(None, 3.1)
        calibration.update(None, 6.2)
        self.assertFalse(calibration.active)
        self.assertIn("Parada sem confirmação", notices[-1]["message"])
        self.assertNotIn("Motor desarmado", notices[-1]["message"])


class SerialWorkerTests(unittest.TestCase):
    def test_calibration_completes_even_when_graphical_consumer_is_paused(self):
        board, stop = SimulatedBoard(), threading.Event()
        commands, pending = Queue(), Queue(maxsize=1)

        class Messages(Queue):
            phase = "stop"
            finished = False

            def put(self, item, *args, **kwargs):
                super().put(item, *args, **kwargs)
                if item[0] == "lqr_calibration":
                    self.phase = item[1]["phase"]
                    self.finished = not item[1]["active"]

        messages = Messages()
        commands.put(START_LQR_CALIBRATION)

        def events(connection, stop_flag, raw_log=None):
            for index in range(60000):
                board.step(index, messages.phase)
                while board.events:
                    yield board.events.popleft()
                yield None
                if messages.finished:
                    stop_flag.set()
                    break

        with patch("pendulum_bench.session.read_events", events), \
                patch("pendulum_bench.session.time.monotonic", side_effect=lambda: board.t):
            read_serial(board, pending, stop, commands=commands, messages=messages)
        notices = [value for kind, value in list(messages.queue) if kind == "lqr_calibration"]
        self.assertEqual(notices[-1]["phase"], "complete", notices[-1])
        self.assertEqual(board.mode, "off")
        self.assertEqual(board.actions.count("SAVE"), 1)
        self.assertEqual(board.stored_settings, board.settings)
        self.assertGreater(board.actions.count("HEARTBEAT"), 100)

    def test_cancel_before_start_releases_the_interface(self):
        board, stop = SimulatedBoard(), threading.Event()
        commands, messages = Queue(), Queue()
        commands.put(CANCEL_LQR_CALIBRATION)

        def events(connection, stop_flag, raw_log=None):
            yield None
            stop_flag.set()

        with patch("pendulum_bench.session.read_events", events):
            read_serial(board, Queue(), stop, commands=commands, messages=messages)
        notices = [value for kind, value in list(messages.queue) if kind == "lqr_calibration"]
        self.assertFalse(notices[-1]["active"])
        self.assertEqual(notices[-1]["phase"], "cancelled")
        self.assertIn("DISABLE", board.actions)


if __name__ == "__main__":
    unittest.main()
