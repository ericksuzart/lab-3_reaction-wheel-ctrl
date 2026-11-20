"""Gêmeo digital: quadros, ao vivo, replay, simulação e comparação."""

from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys
import unittest

import dearpygui.dearpygui as dpg

from pendulum_bench import TelemetrySample
from pendulum_bench.twin_view import TwinView, _layout, _mirrored_point
from pendulum_bench.control import BalanceStatus, ControlStatus
from pendulum_bench.model import ActuatorModel, PlantModel
from pendulum_bench.recording import Recording, RecordingEvent, load_recording
from pendulum_bench.settings import BenchSettings, SettingsReply
from pendulum_bench.twin import (
    FrameBuilder, FrameSources, QUALITY_GAP, QUALITY_INVALID, QUALITY_OK,
    QUALITY_RESET, QUALITY_STALE, SOURCE_COMMANDED, SOURCE_ESTIMATED,
    SOURCE_HYPOTHESIS, SOURCE_MEASURED, SOURCE_SIMULATED,
    TwinFrame, TwinLive, TwinReplay, compare_trajectories, simulate,
)


ROOT = Path(__file__).resolve().parents[1]


_TEXT_MEASURE_CODE = """
import json
import sys
import dearpygui.dearpygui as dpg

texts = json.load(sys.stdin)
dpg.create_context()
dpg.create_viewport(width=64, height=64, vsync=False)
dpg.setup_dearpygui()
dpg.show_viewport()
for _ in range(2):
    dpg.render_dearpygui_frame()
print(json.dumps({text: list(dpg.get_text_size(text)) for text in texts}))
dpg.destroy_context()
"""


def measure_text_sizes(texts):
    """Mede o texto com a fonte do Dear PyGui em um processo isolado.

    O discover completo acumula contextos DPG; renderizar um frame no contexto
    corrente causa segfault (DPG 2.3). A medição real da fonte roda em um
    processo próprio, sem reduzir a verificação de largura/altura dos rótulos.
    """
    result = subprocess.run([sys.executable, "-c", _TEXT_MEASURE_CODE],
                            input=json.dumps(sorted(set(texts))),
                            capture_output=True, text=True, check=True,
                            timeout=120)
    return json.loads(result.stdout)


def make_plant(direction=1):
    return PlantModel.from_measurements(
        pendulum_inertia_kg_m2=.005,
        wheel_inertia_kg_m2=.001,
        gravity_torque_nm=.3,
        wheel_damping_nm_s=.0004,
        direction=direction,
    )


def make_actuator():
    return ActuatorModel(torque_constant_nm_a=.125737, resistance_ohm=11.278,
                         voltage_limit_v=6.928, current_limit_a=2,
                         torque_limit_nm=.075)


def sample(time_us, angle_rad=0.01, motor_angle_rad=0.02, valid=True):
    return TelemetrySample(
        sequence=time_us // 5000, sample_sequence=time_us // 5000,
        time_us=time_us, read_mode="ANALOG", pendulum_time_us=time_us - 100,
        pendulum_angle_rad=angle_rad, pendulum_valid=valid, pendulum_error=0,
        pendulum_voltage_mv=900, motor_time_us=time_us - 200,
        motor_angle_rad=motor_angle_rad, motor_valid=valid, motor_error=0,
        motor_voltage_mv=300, pendulum_missed_periods=0, motor_missed_periods=0,
    )


def control(time_us, torque_unm=1000, current_q_ma=200,
            pendulum_speed_urad_s=1000, wheel_speed_urad_s=-30000,
            target_current_ma=200):
    return ControlStatus(time_us, 1, 0, 1, 1, 0, 0, 20000,
                         pendulum_speed_urad_s, wheel_speed_urad_s,
                         torque_unm, target_current_ma, 0, current_q_ma, 0)


class FrameBuilderTests(unittest.TestCase):
    def test_relative_and_absolute_speeds_follow_model_direction(self):
        for direction, expected in ((1, 6.0), (-1, 4.0)):
            with self.subTest(direction=direction):
                builder = FrameBuilder(make_plant(direction))
                frame = builder.build(time_us=1000, pendulum_angle_rad=.01,
                                      wheel_angle_rad=.02, pendulum_speed_rad_s=1.0,
                                      wheel_speed_relative_rad_s=5.0)
                self.assertEqual(frame.wheel_speed_relative_rad_s, 5.0)
                self.assertAlmostEqual(frame.wheel_speed_absolute_rad_s, expected)
                self.assertEqual(frame.sources.speed, SOURCE_ESTIMATED)

    def test_unwrap_across_zero_does_not_produce_a_fake_turn(self):
        builder = FrameBuilder(make_plant())
        first = builder.build(time_us=0, pendulum_angle_rad=6.28,
                              wheel_angle_rad=6.28)
        second = builder.build(time_us=10000, pendulum_angle_rad=.01,
                               wheel_angle_rad=.02)
        self.assertAlmostEqual(first.pendulum_angle_rad, -.0031853, places=6)
        self.assertAlmostEqual(second.pendulum_angle_rad, .01, places=8)
        self.assertGreater(second.pendulum_speed_rad_s, 0)
        self.assertGreater(second.wheel_speed_relative_rad_s, 0)

    def test_quality_marks_stale_invalid_gap_and_reset(self):
        builder = FrameBuilder(make_plant(), stale_after_us=30000, max_gap_us=15000)
        fresh = builder.build(time_us=0, pendulum_angle_rad=.01)
        stale = builder.build(time_us=10000, pendulum_angle_rad=.02, age_us=40000)
        gap = builder.build(time_us=30000, pendulum_angle_rad=.03)
        invalid = builder.build(time_us=40000, pendulum_angle_rad=.04, pendulum_valid=False)
        reset = builder.build(time_us=20000, pendulum_angle_rad=.05)
        self.assertEqual(fresh.quality, QUALITY_OK)
        self.assertEqual(stale.quality, QUALITY_STALE)
        self.assertTrue(stale.stale)
        self.assertEqual(gap.quality, QUALITY_GAP)
        self.assertEqual(invalid.quality, QUALITY_INVALID)
        self.assertFalse(invalid.valid)
        self.assertEqual(reset.quality, QUALITY_RESET)

    def test_frame_carries_the_equilibrium_reference_when_available(self):
        builder = FrameBuilder(make_plant())
        frame = builder.build(time_us=1000, pendulum_angle_rad=.01,
                              wheel_angle_rad=0, reference_rad=.005)
        self.assertAlmostEqual(frame.reference_rad, .005)
        without = builder.build(time_us=2000, pendulum_angle_rad=.01)
        self.assertIsNone(without.reference_rad)

    def test_invalid_or_none_inputs_raise_value_error_or_invalid_frame(self):
        builder = FrameBuilder(make_plant())
        frame = builder.build(time_us=1000, pendulum_angle_rad=None)
        self.assertFalse(frame.valid)
        self.assertEqual(frame.quality, QUALITY_INVALID)
        with self.assertRaises(ValueError):
            builder.build(time_us=2000, pendulum_angle_rad="inválido")
        with self.assertRaises(ValueError):
            builder.build(time_us=3000, pendulum_angle_rad=.01,
                          wheel_speed_relative_rad_s="inválido")

    def test_current_estimate_is_kept_separate_from_commanded_torque(self):
        builder = FrameBuilder(make_plant())
        actuator = make_actuator()
        frame = builder.build(time_us=1000, pendulum_angle_rad=.01,
                              wheel_angle_rad=0, torque_command_nm=.01,
                              torque_current_nm=actuator.torque_from_current(.2),
                              current_q_a=.2,
                              sources=FrameSources(torque_command=SOURCE_COMMANDED,
                                                   torque_current=SOURCE_ESTIMATED,
                                                   current=SOURCE_MEASURED))
        self.assertEqual(frame.sources.torque_command, SOURCE_COMMANDED)
        self.assertEqual(frame.sources.torque_current, SOURCE_ESTIMATED)
        self.assertEqual(frame.sources.current, SOURCE_MEASURED)
        self.assertAlmostEqual(frame.torque_current_nm, .0251474)
        self.assertNotEqual(frame.torque_command_nm, frame.torque_current_nm)


class AcquisitionTimestampTests(unittest.TestCase):
    def test_each_velocity_uses_its_encoder_timestamp_and_repetition_is_unknown(self):
        live = TwinLive()
        live.feed(replace(sample(10000, .1, .2), pendulum_time_us=8000, motor_time_us=9000))
        frame = live.feed(replace(sample(20000, .12, .2), pendulum_time_us=18000, motor_time_us=9000))
        self.assertAlmostEqual(frame.pendulum_speed_rad_s, 2)
        self.assertIsNone(frame.wheel_speed_relative_rad_s)
        self.assertIsNone(frame.wheel_speed_absolute_rad_s)
        frame = live.feed(replace(sample(25000, .12, .22), pendulum_time_us=18000, motor_time_us=19000))
        self.assertIsNone(frame.pendulum_speed_rad_s)
        self.assertAlmostEqual(frame.wheel_speed_relative_rad_s, 2)

    def test_no_identified_model_needed_for_measured_angle(self):
        frame = TwinLive().feed(sample(1000))
        self.assertTrue(frame.valid)
        self.assertAlmostEqual(frame.pendulum_angle_rad, .01)
        self.assertIsNone(frame.wheel_speed_absolute_rad_s)

    def test_replay_clock_preserves_acquisition_reset_order(self):
        builder = FrameBuilder()
        frames = [builder.build(time_us=t, pendulum_angle_rad=.1) for t in (100000, 200000, 10000, 20000)]
        replay = TwinReplay.from_frames(frames)
        self.assertEqual(replay.step().time_us, 100000)
        replay.play()
        self.assertEqual(replay.advance(.1).time_us, 200000)
        self.assertEqual(replay.advance(.000001).time_us, 10000)
        self.assertEqual(replay.current_frame.quality, QUALITY_RESET)
        self.assertEqual(replay.advance(.01).time_us, 20000)
        replay.seek_elapsed(100001)
        self.assertEqual(replay.current_frame.time_us, 10000)

    def test_comparison_excludes_extrapolation_and_invalid_simulation(self):
        builder = FrameBuilder()
        first = builder.build(time_us=0, pendulum_angle_rad=.1)
        last = replace(first, time_us=1000)
        beyond = replace(first, time_us=2000)
        extrapolated = compare_trajectories((first, beyond), (first, last))
        self.assertEqual(extrapolated.compared_samples, 1)
        self.assertEqual(extrapolated.out_of_range_samples, 1)
        invalid = replace(first, valid=False, quality=QUALITY_INVALID)
        self.assertEqual(compare_trajectories((first,), (invalid, last)).compared_samples, 0)
        with self.assertRaises(ValueError):
            compare_trajectories((first,), (last, first))



class LiveTwinTests(unittest.TestCase):
    def test_live_uses_latest_control_and_labels_measured_and_estimated_values(self):
        live = TwinLive(make_plant(), BenchSettings(), make_actuator())
        self.assertIsNone(live.feed(control(1000, torque_unm=2000, current_q_ma=300)))
        frame = live.feed(sample(1000, angle_rad=.01))
        self.assertEqual(frame.time_us, 1000)
        self.assertEqual(frame.torque_command_nm, .002)
        self.assertAlmostEqual(frame.current_q_a, .3)
        self.assertAlmostEqual(frame.torque_current_nm, .125737 * .3)
        self.assertEqual(frame.sources.angle, SOURCE_MEASURED)
        self.assertEqual(frame.sources.torque_command, SOURCE_COMMANDED)
        self.assertEqual(frame.sources.torque_current, SOURCE_ESTIMATED)
        self.assertAlmostEqual(frame.pendulum_speed_rad_s, .001)
        self.assertAlmostEqual(frame.wheel_speed_relative_rad_s, -.03)
        self.assertAlmostEqual(frame.wheel_speed_absolute_rad_s, -.029)

    def test_old_or_future_control_is_not_attached_to_telemetry(self):
        settings = replace(BenchSettings(), sample_timeout_us=80000)
        live = TwinLive(make_plant(), settings, make_actuator())
        self.assertIsNone(live.feed(control(0, torque_unm=2000, current_q_ma=300)))
        recent = live.feed(sample(60000))
        self.assertEqual(recent.torque_command_nm, .002)
        old = live.feed(sample(90000))
        self.assertIsNone(old.torque_command_nm)
        self.assertIsNone(old.current_q_a)
        self.assertIn("antigo", old.note)

        future = TwinLive(make_plant(), settings, make_actuator())
        future.feed(control(5000, torque_unm=2000, current_q_ma=300))
        frame = future.feed(sample(1000))
        self.assertIsNone(frame.torque_command_nm)
        self.assertIn("futuro", frame.note)

        # A tolerância segue o ajuste, não um valor fixo maior que ele.
        strict = TwinLive(make_plant(),
                          replace(BenchSettings(), sample_timeout_us=15000),
                          make_actuator())
        strict.feed(control(0, torque_unm=2000, current_q_ma=300))
        frame = strict.feed(sample(20000))
        self.assertIsNone(frame.torque_command_nm)
        self.assertIn("antigo", frame.note)

    def test_unready_control_preserves_measurement_and_uses_encoder_derivatives(self):
        live = TwinLive(make_plant(), BenchSettings(), make_actuator())
        live.feed(replace(control(10000, pendulum_speed_urad_s=9000000,
                                  wheel_speed_urad_s=8000000), state_ready=0))
        first = live.feed(sample(10000, angle_rad=.1, motor_angle_rad=.2))
        self.assertTrue(first.valid)
        self.assertAlmostEqual(first.pendulum_angle_rad, .1)
        self.assertIsNone(first.pendulum_speed_rad_s)
        self.assertIsNone(first.wheel_speed_relative_rad_s)
        self.assertIn("não pronto", first.note)
        second = live.feed(sample(20000, angle_rad=.11, motor_angle_rad=.22))
        self.assertTrue(second.valid)
        self.assertAlmostEqual(second.pendulum_speed_rad_s, 1)
        self.assertAlmostEqual(second.wheel_speed_relative_rad_s, 2)
        self.assertEqual(second.sources.speed, SOURCE_ESTIMATED)

    def test_settings_reply_updates_the_actuator_and_drops_it_on_zero_gain(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=125737,
                           motor_resistance_mohm=11278, motor_voltage_limit_mv=6928,
                           current_limit_ma=2000, torque_limit_unm=75000)
        live = TwinLive(make_plant(), settings, make_actuator())
        live.feed(control(1000, current_q_ma=100))
        updated = replace(settings, torque_constant_unm_a=200000)
        self.assertIsNone(live.feed(SettingsReply("STATUS", None, "OK", updated)))
        frame = live.feed(sample(1000))
        self.assertAlmostEqual(frame.torque_current_nm, .2 * .1)

        without_gain = replace(settings, torque_constant_unm_a=0)
        live.feed(SettingsReply("STATUS", None, "OK", without_gain))
        frame = live.feed(sample(1100))
        self.assertIsNone(frame.torque_current_nm)

    def test_live_consumes_balance_reference(self):
        live = TwinLive(make_plant(), BenchSettings(), make_actuator())
        balance = BalanceStatus(900, 5000, 4000, 0, 0, 1, 0, 0)
        self.assertIsNone(live.feed(balance))
        frame = live.feed(sample(1000))
        self.assertAlmostEqual(frame.reference_rad, .005)

    def test_estimated_torque_follows_the_motor_direction_reported_by_control(self):
        live = TwinLive(make_plant(), BenchSettings(), make_actuator())
        # target_current = sensor_direction * torque / Kt: sinais opostos => sinal −1.
        live.feed(control(1000, torque_unm=2000, current_q_ma=-300,
                          target_current_ma=-200))
        frame = live.feed(sample(1000))
        self.assertEqual(frame.torque_command_nm, .002)
        self.assertGreater(frame.torque_current_nm, 0)
        self.assertAlmostEqual(frame.torque_current_nm, .125737 * .3)
        self.assertEqual(frame.sources.torque_current, SOURCE_ESTIMATED)

    def test_same_sign_target_current_keeps_the_direct_estimate(self):
        live = TwinLive(make_plant(), BenchSettings(), make_actuator())
        live.feed(control(1000, torque_unm=2000, current_q_ma=-300,
                          target_current_ma=200))
        frame = live.feed(sample(1000))
        self.assertLess(frame.torque_current_nm, 0)
        self.assertAlmostEqual(frame.torque_current_nm, -.125737 * .3)

    def test_live_accepts_settings_reply(self):
        live = TwinLive(make_plant(), BenchSettings())
        self.assertIsNone(live.feed(SettingsReply("STATUS", None, "OK", BenchSettings())))
        frame = live.feed(sample(1000))
        self.assertIsNotNone(frame)


class ReplayTests(unittest.TestCase):
    def make_recording(self, path, telemetry):
        events = tuple(RecordingEvent(item.time_us, "telemetry", item) for item in telemetry)
        return Recording(path=path, format="csv", settings=None,
                         telemetry=tuple(telemetry), controls=(), balances=(),
                         events=events, invalid_frames=0)

    def test_pause_step_speed_seek_and_all_frames(self):
        telemetry = [sample(time_us) for time_us in (0, 10000, 20000, 30000, 40000)]
        recording = self.make_recording(Path("fixture.csv"), telemetry)
        replay = TwinReplay(recording, make_plant())
        self.assertTrue(replay.paused)
        self.assertEqual(replay.step().time_us, 0)
        replay.play()
        replay.advance(.01)
        self.assertEqual(replay.current_frame.time_us, 10000)
        replay.set_speed(.5)
        replay.advance(.02)
        self.assertEqual(replay.current_frame.time_us, 20000)
        replay.pause()
        replay.advance(1.0)
        self.assertEqual(replay.current_frame.time_us, 20000)
        replay.play()
        replay.set_speed(4)
        replay.advance(.005)
        self.assertEqual(replay.current_frame.time_us, 40000)
        self.assertEqual(len(replay.frames), 5)
        self.assertEqual(replay.seek_elapsed(20000).time_us, 20000)
        self.assertEqual(replay.seek_elapsed(0).time_us, 0)
        for invalid in (.05, 5):
            with self.subTest(speed=invalid), self.assertRaises(ValueError):
                replay.set_speed(invalid)

    def test_control_only_recording_labels_angle_and_speeds_as_estimated(self):
        event = RecordingEvent(5000, "control", control(5000, torque_unm=3000))
        recording = Recording(path=Path("trial.json"), format="json",
                              settings=BenchSettings(), telemetry=(),
                              controls=(event.value,), balances=(), events=(event,),
                              invalid_frames=0, trial_count=1)
        replay = TwinReplay(recording, make_plant())
        frame = replay.step()
        self.assertEqual(frame.time_us, 5000)
        self.assertAlmostEqual(frame.pendulum_angle_rad, .02)
        self.assertEqual(frame.torque_command_nm, .003)
        self.assertEqual(frame.sources.angle, SOURCE_ESTIMATED)
        self.assertEqual(frame.sources.speed, SOURCE_ESTIMATED)

    def test_unready_control_only_replay_is_invalid_but_fault_alone_is_not(self):
        for ready, fault in ((0, 0), (0, 1), (1, 1)):
            with self.subTest(ready=ready, fault=fault):
                value = replace(control(5000), state_ready=ready, fault=fault)
                event = RecordingEvent(5000, "control", value)
                recording = Recording(path=Path("trial.json"), format="json",
                                      settings=BenchSettings(), telemetry=(),
                                      controls=(value,), balances=(), events=(event,),
                                      invalid_frames=0)
                frame = TwinReplay(recording, make_plant()).step()
                self.assertEqual(frame.valid, bool(ready))
                self.assertEqual(frame.quality, QUALITY_OK if ready else QUALITY_INVALID)
                if not ready:
                    self.assertIsNone(frame.pendulum_speed_rad_s)
                    self.assertIsNone(frame.wheel_speed_relative_rad_s)
                    self.assertIn("não pronto", frame.note)
                if fault:
                    self.assertIn("falha de controle", frame.note)

    def test_replay_consumes_balance_frames_as_equilibrium_reference(self):
        balance = BalanceStatus(900, 5000, 4000, 0, 0, 1, 0, 0)
        telemetry = sample(1000)
        events = (RecordingEvent(900, "balance", balance),
                  RecordingEvent(1000, "telemetry", telemetry))
        recording = Recording(path=Path("trial.json"), format="json",
                              settings=BenchSettings(), telemetry=(telemetry,),
                              controls=(), balances=(balance,), events=events,
                              invalid_frames=0, selected_trial=0)
        frame = TwinReplay(recording, make_plant()).step()
        self.assertAlmostEqual(frame.reference_rad, .005)

    def test_replay_applies_the_same_control_tolerance_as_live(self):
        event = control(0, torque_unm=2000, current_q_ma=300)
        telemetry = sample(1000000)
        events = (RecordingEvent(0, "control", event),
                  RecordingEvent(1000000, "telemetry", telemetry))
        recording = Recording(path=Path("trial.json"), format="json",
                              settings=BenchSettings(), telemetry=(telemetry,),
                              controls=(event,), balances=(), events=events,
                              invalid_frames=0, selected_trial=0)
        frame = TwinReplay(recording, make_plant()).step()
        self.assertIsNone(frame.torque_command_nm)
        self.assertIsNone(frame.current_q_a)
        self.assertIn("antigo", frame.note)

    def test_replayed_telemetry_is_invalid_when_valid_sample_fails(self):
        future = replace(sample(1000), pendulum_time_us=1500)
        bad_angle = replace(sample(2000, angle_rad=6.5), pendulum_valid=True,
                            pendulum_error=0)
        telemetry = (future, bad_angle)
        events = tuple(RecordingEvent(item.time_us, "telemetry", item) for item in telemetry)
        recording = Recording(path=Path("trial.json"), format="json",
                              settings=BenchSettings(), telemetry=telemetry,
                              controls=(), balances=(), events=events,
                              invalid_frames=2)
        replay = TwinReplay(recording, make_plant())
        for frame in (replay.step(), replay.step()):
            self.assertFalse(frame.valid)
            self.assertEqual(frame.quality, QUALITY_INVALID)
            self.assertIn("inválida", frame.note)

    def test_replay_estimated_torque_uses_the_control_frame_direction(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=125737,
                           motor_resistance_mohm=11278, motor_voltage_limit_mv=6928,
                           current_limit_ma=2000, torque_limit_unm=75000)
        value = control(5000, torque_unm=3000, current_q_ma=-100,
                        target_current_ma=-240)
        event = RecordingEvent(5000, "control", value)
        recording = Recording(path=Path("trial.json"), format="json",
                              settings=settings, telemetry=(), controls=(value,),
                              balances=(), events=(event,), invalid_frames=0)
        frame = TwinReplay(recording, make_plant()).step()
        self.assertGreater(frame.torque_current_nm, 0)
        self.assertAlmostEqual(frame.torque_current_nm, .125737 * .1)

    def test_non_finite_telemetry_angle_becomes_invalid_frame(self):
        bad = replace(sample(1000), pendulum_angle_rad=math.nan)
        recording = self.make_recording(Path("nan.csv"), (bad,))
        frame = TwinReplay(recording, make_plant()).step()
        self.assertFalse(frame.valid)
        self.assertEqual(frame.quality, QUALITY_INVALID)
        self.assertIn("não finito", frame.note)
        self.assertIn("inválida", frame.note)

    def test_real_recording_replays_without_serial(self):
        recording = load_recording(ROOT / "docs/measurements/current_stop_lift_2026-11-04.json")
        replay = TwinReplay(recording, make_plant())
        frame = replay.step()
        self.assertIsInstance(frame, TwinFrame)
        self.assertEqual(frame.time_us, recording.telemetry[0].time_us)
        self.assertGreater(len(replay.frames), 100)

    def test_real_gzip_balance_frames_supply_the_equilibrium_reference(self):
        recording = load_recording(
            ROOT / "docs/measurements/balance_adaptation_2026-11-03.json.gz")
        replay = TwinReplay(recording, make_plant())
        with_reference = [frame for frame in replay.frames
                          if frame.reference_rad is not None]
        self.assertGreater(len(with_reference), 100)
        self.assertTrue(all(math.isfinite(frame.reference_rad)
                            for frame in with_reference))


class SimulationTests(unittest.TestCase):
    def test_simulation_is_deterministic_and_uses_fixed_step_not_larger_than_control_over_ten(self):
        plant, actuator = make_plant(), make_actuator()
        first = simulate(plant, actuator, .05, .02, control_period_us=5000, torque_nm=.01)
        second = simulate(plant, actuator, .05, .02, control_period_us=5000, torque_nm=.01)
        self.assertEqual(first.frames, second.frames)
        self.assertLessEqual(first.dt_s, .0005)
        self.assertEqual(first.frames[0].time_us, 0)
        self.assertEqual(first.frames[-1].time_us, 20000)

    def test_commands_are_held_by_zoh_and_hypothesis_is_explicit(self):
        plant, actuator = make_plant(), make_actuator()
        result = simulate(plant, actuator, .01, .02, torque_sequence=[(0, .01), (10000, -.01)])
        commands = {frame.time_us: frame.torque_command_nm for frame in result.frames}
        self.assertEqual(commands[0], .01)
        self.assertEqual(commands[5000], .01)
        self.assertEqual(commands[10000], -.01)
        self.assertEqual(result.torque_source, SOURCE_COMMANDED)
        hypothesis = simulate(plant, actuator, .01, .01, torque_nm=.02)
        self.assertEqual(hypothesis.torque_source, SOURCE_HYPOTHESIS)
        self.assertTrue(all(frame.sources.torque_command == SOURCE_HYPOTHESIS
                            for frame in hypothesis.frames))
        self.assertIn("hipótese", hypothesis.note)
        with self.assertRaises(ValueError):
            simulate(plant, actuator, .01, .01)

    def test_envelope_stops_and_delivered_torque_are_explicit(self):
        plant = make_plant()
        actuator = ActuatorModel(torque_constant_nm_a=.01, resistance_ohm=10,
                                 voltage_limit_v=.1, current_limit_a=1,
                                 torque_limit_nm=1)
        result = simulate(plant, actuator, .0, .01, torque_nm=.5)
        envelope_upper = actuator.envelope(0)[1]
        self.assertLessEqual(max(frame.torque_delivered_nm for frame in result.frames),
                             envelope_upper)
        self.assertTrue(all(frame.sources.angle == SOURCE_SIMULATED
                            for frame in result.frames))
        self.assertTrue(all(frame.sources.torque_delivered == SOURCE_SIMULATED
                            for frame in result.frames))
        stopped = simulate(plant, make_actuator(), .09, .2, torque_nm=1.0,
                           stops_rad=(-.1, .1))
        self.assertEqual(stopped.stopped_reason, "stop")
        self.assertLessEqual(stopped.final_frame.pendulum_angle_rad, .1 + 1e-12)
        limited = simulate(plant, make_actuator(), .01, .2, torque_nm=1.0,
                           lqr_limit_rad=.02)
        self.assertEqual(limited.stopped_reason, "lqr_limit")

    def test_lqr_limit_is_controller_protection_not_a_physical_stop(self):
        result = simulate(make_plant(), make_actuator(), .01, .2, torque_nm=1.0,
                          lqr_limit_rad=.02)
        final = result.final_frame
        self.assertEqual(result.stopped_reason, "lqr_limit")
        self.assertEqual(final.stopped_reason, "lqr_limit")
        self.assertGreater(abs(final.pendulum_angle_rad), .02)
        self.assertNotEqual(final.pendulum_speed_rad_s, 0.0)
        self.assertNotEqual(final.wheel_speed_relative_rad_s, 0.0)
        self.assertIn("proteção", final.note.lower())
        self.assertNotIn("contato físico no batente", final.note.lower())

    def test_lqr_limit_uses_the_acquisition_angle_like_the_firmware(self):
        plant = PlantModel.from_measurements(
            pendulum_inertia_kg_m2=.005, wheel_inertia_kg_m2=.001,
            gravity_torque_nm=.3, wheel_damping_nm_s=.0004,
            equilibrium_offset_rad=.01)
        outside = simulate(plant, make_actuator(), .011, .05, torque_nm=0,
                           lqr_limit_rad=.02)
        self.assertEqual(outside.stopped_reason, "lqr_limit")
        self.assertGreater(abs(outside.final_frame.pendulum_angle_rad
                               + plant.equilibrium_offset_rad), .02)
        inside = simulate(plant, make_actuator(), -.011, .01, torque_nm=0,
                          lqr_limit_rad=.02)
        self.assertIsNone(inside.stopped_reason)

    def test_gravity_and_coupling_are_used(self):
        result = simulate(make_plant(), make_actuator(), .1, .01, torque_nm=0)
        self.assertGreater(result.final_frame.pendulum_speed_rad_s, 0)
        self.assertLess(result.final_frame.wheel_speed_relative_rad_s, 0)
        self.assertLess(result.final_frame.pendulum_angle_rad, .2)

    def test_simulation_rejects_none_initial_state_with_a_clear_error(self):
        with self.assertRaises(ValueError):
            simulate(make_plant(), make_actuator(), None, .01, torque_nm=.01)
        with self.assertRaises(ValueError):
            simulate(make_plant(), make_actuator(), .01, .01, torque_nm=None,
                     torque_sequence=None)


class ComparisonTests(unittest.TestCase):
    def frame(self, builder, time_us, angle):
        return builder.build(time_us=time_us, pendulum_angle_rad=angle, wheel_angle_rad=0)

    def test_comparison_uses_zoh_and_never_interpolates(self):
        plant = make_plant()
        measured = [self.frame(FrameBuilder(plant), 10000, .1)]
        simulated = [self.frame(FrameBuilder(plant), 0, 0.0),
                     self.frame(FrameBuilder(plant), 20000, 1.0)]
        result = compare_trajectories(measured, simulated, max_gap_us=100000)
        self.assertAlmostEqual(result.bias_rad, .1)
        self.assertAlmostEqual(result.rmse_rad, .1)
        self.assertAlmostEqual(result.max_abs_rad, .1)
        self.assertEqual(result.compared_samples, 1)

    def test_invalid_gap_and_reset_segments_are_reported(self):
        plant = make_plant()
        measured_builder = FrameBuilder(plant, max_gap_us=15000)
        measured = [
            self.frame(measured_builder, 0, 0.0),
            self.frame(measured_builder, 10000, .02),
            measured_builder.build(time_us=20000, pendulum_angle_rad=.03,
                                   wheel_angle_rad=0, pendulum_valid=False),
            self.frame(measured_builder, 30000, .04),
            self.frame(measured_builder, 40000, .06),
        ]
        simulated_builder = FrameBuilder(plant)
        simulated = [self.frame(simulated_builder, time, 0.0)
                     for time in (0, 10000, 20000, 30000, 40000)]
        result = compare_trajectories(measured, simulated)
        self.assertEqual(len(result.segments), 2)
        self.assertEqual(result.invalid_samples, 1)
        self.assertEqual(result.gaps, 1)
        self.assertEqual(result.compared_samples, 4)
        self.assertEqual([segment.samples for segment in result.segments], [2, 2])
        self.assertAlmostEqual(result.segments[1].bias_rad, .05)
        self.assertEqual([item.time_us for item in result.errors],
                         [0, 10000, 30000, 40000])

    def test_comparison_rejects_non_twin_frames_with_a_clear_error(self):
        with self.assertRaises(ValueError):
            compare_trajectories([None], [])
        with self.assertRaises(ValueError):
            compare_trajectories([], [None])

    def test_errors_series_restarts_simulated_cursor_after_reset(self):
        plant = make_plant()
        measured_builder = FrameBuilder(plant)
        measured = [
            self.frame(measured_builder, 10000, .1),
            self.frame(measured_builder, 20000, .2),
            self.frame(measured_builder, 1000, .0),
            self.frame(measured_builder, 2000, .01),
        ]
        simulated_builder = FrameBuilder(plant)
        simulated = [self.frame(simulated_builder, time, 0.0)
                     for time in (0, 1000, 2000, 10000, 20000)]
        result = compare_trajectories(measured, simulated)
        self.assertEqual(result.compared_samples, 4)
        self.assertEqual(result.resets, 1)
        self.assertEqual([item.time_us for item in result.errors],
                         [10000, 20000, 1000, 2000])
        self.assertAlmostEqual(result.errors[0].error_rad, .1)
        self.assertAlmostEqual(result.errors[1].error_rad, .2)
        self.assertAlmostEqual(result.errors[3].error_rad, .01)
        self.assertEqual([item.simulated_time_us for item in result.errors],
                         [10000, 20000, 1000, 2000])


class TwinViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dpg = dpg
        dpg.create_context()
        dpg.create_viewport(width=480, height=420, vsync=False)
        dpg.setup_dearpygui()
        dpg.show_viewport()

    @classmethod
    def tearDownClass(cls):
        cls.dpg.destroy_context()

    def test_view_formats_status_as_parameter_value_lines(self):
        dpg = self.dpg
        parent = dpg.add_window(label="twin")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        frame = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=.1, wheel_angle_rad=.2,
            pendulum_speed_rad_s=.3, wheel_speed_relative_rad_s=-2,
            torque_command_nm=.01, torque_current_nm=.012, current_q_a=.1,
            sources=FrameSources(torque_command=SOURCE_COMMANDED,
                                 torque_current=SOURCE_ESTIMATED,
                                 current=SOURCE_MEASURED))
        view.update(frame, lqr_limit_rad=.2, direction=1)
        self.assertIn("não valida a física", view.warning_text)
        self.assertIn("não identificados", view.stops_text)
        lines = [line.rstrip() for line in view.status_text.splitlines()]
        self.assertEqual([line.split(":")[0] for line in lines], [
            "θ", "ω_h", "ω_roda rel", "ω_roda abs", "τ_cmd", "τ_i", "Iq",
            "sentido", "qualidade", "τ_entregue", "rotação", "referência",
            "marcador",
        ])
        values = {label: value.strip() for label, value in
                  (line.split(": ", 1) for line in lines)}
        self.assertEqual(values["θ"], "+0005.73°")
        self.assertEqual(values["ω_h"], "+0000.300 rad/s")
        self.assertEqual(values["ω_roda rel"], "-0002.000 rad/s")
        self.assertEqual(values["ω_roda abs"], "-0001.700 rad/s")
        self.assertEqual(values["τ_cmd"], "+0010.000 mN·m")
        self.assertEqual(values["τ_i"], "+0012.000 mN·m")
        self.assertEqual(values["Iq"], "+0000.100 A")
        self.assertEqual(values["sentido"], "+1")
        self.assertEqual(values["qualidade"], "válida")
        self.assertEqual(values["τ_entregue"], "— mN·m")
        self.assertEqual(values["rotação"], "horária")
        self.assertEqual(values["referência"], "—")
        self.assertEqual(values["marcador"], "relativo + haste")
        # Origem, prosa e nota não entram no bloco de status.
        for token in ("fonte", "Nota:", "desconhecido", "vista espelhada"):
            with self.subTest(token=token):
                self.assertNotIn(token, view.status_text)
        dpg.delete_item(parent)

    def test_view_uses_reference_note_and_wraps_text_without_clipping(self):
        dpg = self.dpg
        parent = dpg.add_window(label="twin-reference")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        frame = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=.1, wheel_angle_rad=.2,
            reference_rad=.05, note="referência adaptativa de teste")
        view.update(frame, stops_rad=(-.1, .1), stops_source="medido",
                    lqr_limit_rad=.2)
        self.assertIn("2.86", view.reference_text)
        self.assertIsNotNone(view.reference_endpoint)
        self.assertNotAlmostEqual(view.reference_endpoint[0], view.width / 2)
        self.assertIn("referência: +0002.86°", view.status_text)
        self.assertEqual(view.note_text, "referência adaptativa de teste")
        self.assertNotIn("Nota:", view.status_text)
        self.assertIn("Batentes", view.stops_text)
        self.assertIn("Limite LQR", view.limit_text)
        self.assertNotEqual(view.stops_text, view.limit_text)
        self.assertEqual(dpg.get_item_configuration(view.status_tag)["wrap"],
                         view.width - 16)
        dpg.delete_item(parent)

    def test_wheel_marker_rotates_with_haste_and_encoder_direction(self):
        parent = dpg.add_window(label="twin-marker")
        view = TwinView(parent=parent)
        view.build()
        radius = _layout(view.width, view.height)[3]
        frame = FrameBuilder().build(
            time_us=1000, pendulum_angle_rad=.2, wheel_angle_rad=.3)
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                view.update(frame, direction=direction)
                model_angle = .2 + direction * .3
                self.assertAlmostEqual(view.marker_model_angle_rad, model_angle)
                self.assertAlmostEqual(view.marker_angle_rad, -model_angle)
                self.assertEqual(
                    view.marker_endpoint,
                    _mirrored_point(view.wheel_point, radius, model_angle))
        moved = replace(frame, pendulum_angle_rad=.4)
        view.update(moved, direction=1)
        self.assertAlmostEqual(view.marker_model_angle_rad, .7)
        self.assertAlmostEqual(view.marker_angle_rad, -.7)
        # Sem modelo, usa direction=+1 só para desenhar a posição relativa.
        view.update(frame, direction=None)
        self.assertAlmostEqual(view.marker_model_angle_rad, .5)
        self.assertAlmostEqual(view.marker_angle_rad, -.5)
        self.assertIn("sentido: +1 (assumido)", view.status_text)
        self.assertIn("marcador: relativo (+1 assumido)", view.status_text)
        dpg.delete_item(parent)


    def test_view_mirrors_angles_horizontally(self):
        parent = dpg.add_window(label="twin-mirror")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        frame = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=.3, wheel_angle_rad=.2,
            reference_rad=.2)
        view.update(frame, stops_rad=(-.5, .5), stops_source="medido",
                    lqr_limit_rad=.4)
        pivot_x = view.pivot_point[0]
        # θ>0 e referência/batente/limite positivos desenham à esquerda.
        self.assertLess(view.wheel_point[0], pivot_x)
        self.assertLess(view.reference_endpoint[0], pivot_x)
        self.assertGreater(view.stop_endpoints[0][0], pivot_x)
        self.assertLess(view.stop_endpoints[1][0], pivot_x)
        self.assertGreater(view.limit_endpoints[0][0], pivot_x)
        self.assertLess(view.limit_endpoints[1][0], pivot_x)
        self.assertLess(view.wheel_point[1], view.pivot_point[1])
        negative = replace(frame, pendulum_angle_rad=-.3)
        view.update(negative, lqr_limit_rad=.4)
        self.assertGreater(view.wheel_point[0], pivot_x)
        self.assertLess(view.wheel_point[1], view.pivot_point[1])
        # Haste caída além do curso (θ=+144°): continua espelhada, agora com a
        # roda abaixo do pivô, sem sair do desenho.
        fallen = replace(frame, pendulum_angle_rad=math.radians(144))
        view.update(fallen, lqr_limit_rad=.4)
        self.assertLess(view.wheel_point[0], pivot_x)
        self.assertGreater(view.wheel_point[1], view.pivot_point[1])
        dpg.delete_item(parent)

    def test_view_rotation_sense_comes_from_relative_wheel_speed(self):
        parent = dpg.add_window(label="twin-rotation")
        view = TwinView(parent=parent)
        view.build()
        positive = FrameBuilder().build(
            time_us=1000, pendulum_angle_rad=.1, wheel_angle_rad=.2,
            wheel_speed_relative_rad_s=2)
        negative = replace(positive, wheel_speed_relative_rad_s=-2)
        still = replace(positive, wheel_speed_relative_rad_s=0)
        view.update(positive, direction=1)
        self.assertEqual(view.rotation_screen_sign, -1)
        self.assertIn("anti-horária", view.status_text)
        view.update(negative, direction=1)
        self.assertEqual(view.rotation_screen_sign, 1)
        self.assertIn("horária", view.status_text)
        view.update(still, direction=1)
        self.assertIsNone(view.rotation_screen_sign)
        self.assertIn("rotação: —", view.status_text)
        view.update(positive, direction=-1)
        self.assertEqual(view.rotation_screen_sign, 1)
        view.update(positive, direction=None)
        self.assertEqual(view.rotation_screen_sign, -1)
        dpg.delete_item(parent)

    def test_status_lines_keep_fixed_width_for_different_values(self):
        parent = dpg.add_window(label="twin-stable-width")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        positive = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=.123, wheel_angle_rad=.2,
            pendulum_speed_rad_s=1.5, wheel_speed_relative_rad_s=12.25,
            torque_command_nm=.05, torque_current_nm=.04, current_q_a=.8,
            reference_rad=.01)
        negative = FrameBuilder(make_plant()).build(
            time_us=2000, pendulum_angle_rad=-.4, wheel_angle_rad=-.3,
            pendulum_speed_rad_s=-2.5, wheel_speed_relative_rad_s=-120.5,
            torque_command_nm=-.07, torque_current_nm=-.06, current_q_a=-1.2,
            reference_rad=-.02)
        view.update(positive, now_s=1.0)
        first = view.status_text.splitlines()
        view.update(negative, now_s=2.0)
        second = view.status_text.splitlines()
        self.assertEqual(len(first), 13)
        self.assertEqual(len(first), len(second))
        for before, after in zip(first, second):
            self.assertEqual(len(before), len(after), (before, after))
        self.assertNotEqual(first, second)
        dpg.delete_item(parent)

    def test_status_text_updated_at_most_4_times_per_second(self):
        parent = dpg.add_window(label="twin-throttle")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        self.assertEqual(view.status_interval_s, .25)
        frame_a = FrameBuilder().build(
            time_us=1000, pendulum_angle_rad=.1, wheel_angle_rad=.2,
            wheel_speed_relative_rad_s=1)
        frame_b = replace(frame_a, pendulum_angle_rad=.3)
        view.update(frame_a, now_s=1.0)
        self.assertEqual(view.status_updates, 1)
        written = dpg.get_value(view.status_tag)
        marker_a = view.marker_endpoint
        view.update(frame_b, now_s=1.10)
        # O desenho acompanha o quadro; o texto não é reescrito antes do intervalo.
        self.assertNotEqual(view.marker_endpoint, marker_a)
        self.assertEqual(view.status_updates, 1)
        self.assertEqual(dpg.get_value(view.status_tag), written)
        view.update(frame_b, now_s=1.30)
        self.assertEqual(view.status_updates, 2)
        self.assertNotEqual(dpg.get_value(view.status_tag), written)
        view.update(frame_b, now_s=1.80)
        # Mesmo texto: não reescreve nem conta nova atualização.
        self.assertEqual(view.status_updates, 2)
        dpg.delete_item(parent)

    def test_status_lines_fit_the_900x650_text_area(self):
        parent = dpg.add_window(label="twin-status-width")
        view = TwinView(parent=parent, width=210, height=175)
        view.build()
        frame = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=-1.5, wheel_angle_rad=-2.5,
            pendulum_speed_rad_s=-12.25, wheel_speed_relative_rad_s=-120.5,
            torque_command_nm=-.07, torque_current_nm=-.06, current_q_a=-1.2,
            reference_rad=-.02, note="x" * 200)
        view.update(frame, now_s=1.0)
        available = 900 - 70 - 210 - 35
        sizes = measure_text_sizes(tuple(view.status_text.splitlines()))
        for line in view.status_text.splitlines():
            with self.subTest(line=line):
                self.assertLessEqual(sizes[line][0], available, line)
        # 13 grandezas: uma linha por parâmetro no bloco de status.
        self.assertLessEqual(len(view.status_text.splitlines()), 13)
        dpg.delete_item(parent)

    def test_view_shows_delivered_torque_when_simulated(self):
        dpg = self.dpg
        parent = dpg.add_window(label="twin-delivered")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        frame = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=.1,
            torque_command_nm=.02, torque_delivered_nm=.01,
            sources=FrameSources(torque_command=SOURCE_SIMULATED,
                                 torque_delivered=SOURCE_SIMULATED))
        view.update(frame)
        self.assertIn("τ_entregue: +0010.000 mN·m", view.status_text)
        dpg.delete_item(parent)

    def test_layout_keeps_drawing_inside_small_and_large_areas(self):
        for width, height in ((210, 175), (280, 220), (360, 300), (380, 320)):
            with self.subTest(size=(width, height)):
                pivot_x, pivot_y, length, radius = _layout(width, height)
                # A haste pode apontar para qualquer lado: as linhas de
                # 1.1·length e a roda precisam caber nas duas margens.
                self.assertGreaterEqual(pivot_x - 1.1 * length, 0)
                self.assertLessEqual(pivot_x + 1.1 * length, width)
                self.assertGreaterEqual(pivot_x - length - radius, 0)
                self.assertLessEqual(pivot_x + length + radius, width)
                # O rótulo da referência fica acima; a roda, abaixo.
                self.assertGreaterEqual(pivot_y - 1.1 * length - 16, 0)
                self.assertGreaterEqual(pivot_y - length - radius, 0)
                self.assertLessEqual(pivot_y + length + radius, height - 46)
                self.assertLessEqual(pivot_y, height)

    def test_drawing_stays_inside_the_drawlist_for_any_angle(self):
        """A vista não assume |θ| <= 90°: roda e linhas cabem em qualquer ângulo."""
        dpg = self.dpg
        bottom_band = 46
        tolerance = 1e-9
        base = FrameBuilder().build(time_us=1000, pendulum_angle_rad=0)
        for width, height in ((360, 300), (210, 175)):
            parent = dpg.add_window(label=f"twin-any-angle-{width}")
            view = TwinView(parent=parent, width=width, height=height)
            view.build()
            radius = _layout(width, height)[3]
            try:
                for degrees in range(-180, 181, 10):
                    frame = replace(base, pendulum_angle_rad=math.radians(degrees))
                    view.update(frame, reference_rad=0.0,
                                stops_rad=(-math.pi / 2, math.pi / 2),
                                lqr_limit_rad=math.radians(15))
                    wheel_x, wheel_y = view.wheel_point
                    # A roda inteira fica em [0, width] x [0, height - 46].
                    self.assertGreaterEqual(wheel_x - radius, -tolerance,
                                            f"roda à esquerda em {degrees}°")
                    self.assertLessEqual(wheel_x + radius, width + tolerance,
                                         f"roda à direita em {degrees}°")
                    self.assertGreaterEqual(wheel_y - radius, -tolerance,
                                            f"roda no topo em {degrees}°")
                    self.assertLessEqual(wheel_y + radius,
                                         height - bottom_band + tolerance,
                                         f"roda sobre os rótulos em {degrees}°")
                    # Referência, batentes e limite LQR ficam no drawlist.
                    for point in (view.reference_endpoint, *view.stop_endpoints,
                                  *view.limit_endpoints):
                        self.assertGreaterEqual(point[0], -tolerance)
                        self.assertLessEqual(point[0], width + tolerance)
                        self.assertGreaterEqual(point[1], -tolerance)
                        self.assertLessEqual(point[1], height + tolerance)
                    # O rótulo da referência não sai pela borda superior.
                    label_x, label_y = view.reference_label_point
                    self.assertGreaterEqual(label_x, 0)
                    self.assertGreaterEqual(label_y, 0)
                    self.assertLessEqual(label_y + 16, height)
            finally:
                dpg.delete_item(parent)

    def test_warning_flags_haste_outside_the_stop_course(self):
        parent = dpg.add_window(label="twin-out-of-course")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        builder = FrameBuilder(make_plant())
        inside = builder.build(time_us=1000, pendulum_angle_rad=math.radians(46))
        view.update(inside)
        self.assertFalse(view.out_of_course)
        self.assertEqual(view.warning_text, "Animação/simulação não valida a física.")
        vertical = replace(inside, pendulum_angle_rad=0.0)
        view.update(vertical)
        self.assertFalse(view.out_of_course)
        self.assertNotIn("fora do curso", view.warning_text)
        fallen = replace(inside, pendulum_angle_rad=math.radians(144))
        view.update(fallen)
        self.assertTrue(view.out_of_course)
        self.assertIn("fora do curso dos batentes", view.warning_text)
        self.assertIn("não valida a física", view.warning_text)
        self.assertEqual(dpg.get_value(view.warning_tag), view.warning_text)
        # A conta normaliza o ângulo pelo período: 144° + 360° continua fora.
        wrapped = replace(inside, pendulum_angle_rad=math.radians(144 + 360))
        view.update(wrapped)
        self.assertTrue(view.out_of_course)
        # Voltando ao curso, o aviso antigo retorna.
        view.update(inside)
        self.assertFalse(view.out_of_course)
        self.assertEqual(view.warning_text, "Animação/simulação não valida a física.")
        dpg.delete_item(parent)

    def test_drawlist_labels_fit_the_210_px_view(self):
        dpg = self.dpg
        parent = dpg.add_window(label="twin-labels-210")
        view = TwinView(parent=parent, width=210, height=175)
        view.build()
        frame = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=.1, wheel_angle_rad=.2,
            reference_rad=.01)
        available = view.width - 16
        cases = ((None, "nominal"), ((-1.5, 1.5), "hipótese do usuário"),
                 ((-1.5, 1.5), "medido"))
        sizes = measure_text_sizes((
            "Batentes:", "não identificados", "hipótese do usuário", "medido",
            "nominal", "Limite LQR ±15.0°", "referência",
        ))
        for stops, source in cases:
            with self.subTest(stops=stops, source=source):
                view.update(frame, stops_rad=stops, stops_source=source,
                            lqr_limit_rad=math.radians(15))
                labels = (*view.stops_lines, view.limit_text)
                for index, text in enumerate(labels):
                    width, height = sizes[text]
                    self.assertLessEqual(width, available, text)
                    y = (view.height - 46 + 14 * index if index < 2
                         else view.height - 18)
                    self.assertLessEqual(y + height, view.height, text)
                self.assertIsNotNone(view.reference_label_point)
                reference_x, reference_y = view.reference_label_point
                width, height = sizes[view.reference_label]
                self.assertLessEqual(reference_x + width, view.width)
                self.assertGreaterEqual(reference_y, 0)
                self.assertLessEqual(reference_y + height, view.height)
        dpg.delete_item(parent)

    def test_view_allows_unknown_reference(self):
        dpg = self.dpg
        parent = dpg.add_window(label="twin-unknown-reference")
        view = TwinView(parent=parent, width=360, height=300)
        view.build()
        frame = FrameBuilder(make_plant()).build(
            time_us=1000, pendulum_angle_rad=.1, wheel_angle_rad=.2)
        view.update(frame)
        self.assertIn("desconhecida", view.reference_text)
        self.assertIsNone(view.reference_endpoint)
        with self.assertRaises(ValueError):
            view.update(frame, reference_rad="inválido")
        with self.assertRaises(ValueError):
            view.update(None)
        dpg.delete_item(parent)


if __name__ == "__main__":
    unittest.main()
