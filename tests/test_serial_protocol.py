"""Valida bitproto C ↔ Python, integridade, fragmentação e recuperação."""

from dataclasses import replace
from io import BytesIO
import os
from pathlib import Path
from struct import error as StructError
import subprocess
import sys
import tempfile
from queue import Queue
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from pendulum_bench import parse_telemetry
from pendulum_bench.control import (
    calibration_text, parse_burst, parse_calibration, parse_control, parse_motor,
    parse_motor_diagnostic, motor_diagnostic_text, parse_motor_drive, motor_drive_text,
)
from pendulum_bench.control import parse_current_sense, parse_inductance, inductance_text
from pendulum_bench.diagnostics import parse_encoder_status, parse_system_diagnostic, system_diagnostic_text
from pendulum_bench.protocol import FrameDecoder, MSG_TELEMETRY, TELEMETRY, MOTOR_DIAGNOSTIC, MOTOR_DRIVE, frame_message
from pendulum_bench.protocol import CURRENT_SENSE, INDUCTANCE, COMMAND, SET_COMMAND, MSG_COMMAND
from pendulum_bench.protocol import CALIBRATION, CALIBRATION_COMMAND, MSG_BURST, MSG_CALIBRATION
from pendulum_bench.telemetry_bp import BurstTelemetry, EncoderTelemetry
from scripts.generate_protocol import prepare_python_codec
from serial_fixtures import read_serial
from pendulum_bench.serial_io import read_events
from pendulum_bench.settings import (
    BenchSettings, calibration_command, parse_snapshot, settings_command,
)
from pendulum_bench.motion import MotorCommand, motor_command, parse_motion, validate_motor_command
from pendulum_bench.protocol import MOTOR_COMMAND, MOTION, MSG_MOTION


ROOT = Path(__file__).resolve().parents[1]

# Vetores fixos de contrato do fio: zeros, extremos, sinais e padrões de
# 24 bits. Qualquer mudança intencional de layout precisa atualizá-los juntos.
ENCODER_REFERENCE_BYTES = {
    "zeros": (
        "00000000000000000000000000000000"
        "00000000000000000000000000000000"
        "00000000000000000000000000000000"
        "00000000000000000000000000000000"
        "00000000000000000000000000000000"
        "00000000000000000000000000000000"
        "000000"
    ),
    "extremos": (
        "ffffffffffffffffffffffffffffffff"
        "01ffffffffffffffffffffffffffff00"
        "0000800080ffffffffffffffffffffff"
        "000000800080ffffffffffffffffffff"
        "ffffffff000000800080ffffffffffff"
        "ffffffffff000000800080ffffffffff"
        "ffffff"
    ),
    "sinais": (
        "01000000020000007be40b5402000000"
        "0032e40b540200000040420f900510fd"
        "feffffffff3ce40b5402000000308c11"
        "f8feffff330033e40b54020000008084"
        "1ed0471f0301000001003de40b540200"
        "000070ce200801000020000700000008"
        "000000"
    ),
    "uint24": (
        "01000000020000000300000000000000"
        "000400000000000000010000ff0000ff"
        "fffffffeff050000000000000000ff00"
        "06000000fdff07000000000000000000"
        "ff5634120800000009000a0000000000"
        "0000efcdabffffff00fcff0b0000000c"
        "000000"
    ),
}

BURST_REFERENCE_BYTES = {
    "zeros": (
        "00000000000000000000000000000000"
        "0000"
    ),
    "extremos": (
        "ffffffffffffffff008000000080ffff"
        "ff7f"
    ),
    "sinais": (
        "0700000040e20100fa0050c30000f824"
        "0100"
    ),
    "sinais_negativos": (
        "fffffffffeffffffffffb03cffff08db"
        "feff"
    ),
}

ENCODER_VECTORS = {
    "zeros": (0,) * 24,
    "extremos": (
        0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFFFFFFFFFF, 1,
        0xFFFFFFFFFFFFFFFF, 0xFFFFFF, 0xFFFFFF, -2147483648, -32768,
        0xFFFFFFFFFFFFFFFF, 0xFFFFFF, -2147483648, -32768,
        0xFFFFFFFFFFFFFFFF, 0xFFFFFF, 0xFFFFFF, -2147483648, -32768,
        0xFFFFFFFFFFFFFFFF, 0xFFFFFF, -2147483648, -32768,
        0xFFFFFFFF, 0xFFFFFFFF,
    ),
    "sinais": (
        1, 2, 10000000123, 0,
        10000000050, 1000000, 1050000, -259, -1,
        10000000060, 1150000, -264, 0x33,
        10000000051, 2000000, 2050000, 259, 1,
        10000000061, 2150000, 264, 0x20,
        7, 8,
    ),
    "uint24": (
        1, 2, 3, 0,
        4, 0x000001, 0x0000FF, -1, -2,
        5, 0x00FF00, 6, -3,
        7, 0xFF0000, 0x123456, 8, 9,
        10, 0xABCDEF, 0xFFFFFF, -4,
        11, 12,
    ),
}

BURST_VECTORS = {
    "zeros": (0, 0, 0, 0, 0),
    "extremos": (0xFFFFFFFF, 0xFFFFFFFF, -32768, -2147483648, 2147483647),
    "sinais": (7, 123456, 250, 50000, 75000),
    "sinais_negativos": (0xFFFFFFFF, 0xFFFFFFFE, -1, -50000, -75000),
}


def encoder_message(values):
    """Monta EncoderTelemetry a partir da tupla plana do protocolo."""
    message = EncoderTelemetry()
    message.sequence, message.sample_sequence, message.time_us, message.read_mode = values[:4]
    for name, chunk in (("pendulum", values[4:13]), ("motor", values[13:22])):
        reading = getattr(message, name)
        (reading.time_us, reading.angle_urad, reading.raw_angle_urad, reading.error,
         reading.voltage_mv) = chunk[:5]
        reference = reading.reference
        (reference.time_us, reference.angle_urad, reference.error,
         reference.magnet_status) = chunk[5:]
    message.pendulum_missed_periods, message.motor_missed_periods = values[22:]
    return message


def encoder_values(message):
    """Devolve a tupla plana do protocolo a partir de EncoderTelemetry."""
    values = [message.sequence, message.sample_sequence, message.time_us, message.read_mode]
    for name in ("pendulum", "motor"):
        reading = getattr(message, name)
        values.extend((reading.time_us, reading.angle_urad, reading.raw_angle_urad,
                       reading.error, reading.voltage_mv))
        reference = reading.reference
        values.extend((reference.time_us, reference.angle_urad, reference.error,
                       reference.magnet_status))
    values.extend((message.pendulum_missed_periods, message.motor_missed_periods))
    return tuple(values)


def burst_message(values):
    """Monta BurstTelemetry a partir da tupla plana do protocolo."""
    message = BurstTelemetry()
    (message.sequence, message.time_us, message.current_q_ma,
     message.speed_mrad_s, message.torque_unm) = values
    return message


def burst_values(message):
    """Devolve a tupla plana do protocolo a partir de BurstTelemetry."""
    return (message.sequence, message.time_us, message.current_q_ma,
            message.speed_mrad_s, message.torque_unm)


# Sonda compilada com o C gerado: codifica a partir dos mesmos valores e
# decodifica e recodifica o payload, para cruzar as duas direções com o Python.
CODEC_PROBE_SOURCE = r"""// Sonda de contrato: codifica e decodifica as mensagens geradas em C pelo
// bitproto, a partir dos mesmos valores usados no codec Python.
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "telemetry_bp.h"

namespace
{

long long signed_value(const char *text)
{
    return strtoll(text, nullptr, 10);
}

unsigned long long unsigned_value(const char *text)
{
    return strtoull(text, nullptr, 10);
}

void print_hex(const unsigned char *buffer, int size)
{
    for (int index = 0; index < size; index++)
    {
        printf("%02x", buffer[index]);
    }
    printf("\n");
}

int parse_hex(const char *text, unsigned char *buffer, int capacity)
{
    int size = 0;
    while (text[0] != '\0' && text[1] != '\0')
    {
        if (size == capacity)
        {
            return -1;
        }
        unsigned int byte = 0;
        if (sscanf(text, "%2x", &byte) != 1)
        {
            return -1;
        }
        buffer[size++] = static_cast<unsigned char>(byte);
        text += 2;
    }
    return size;
}

void fill_reading(struct EncoderReading *reading, char **argv, int *index)
{
    reading->time_us = static_cast<uint64_t>(unsigned_value(argv[(*index)++]));
    reading->angle_urad = static_cast<uint32_t>(unsigned_value(argv[(*index)++]));
    reading->raw_angle_urad = static_cast<uint32_t>(unsigned_value(argv[(*index)++]));
    reading->error = static_cast<int32_t>(signed_value(argv[(*index)++]));
    reading->voltage_mv = static_cast<int16_t>(signed_value(argv[(*index)++]));
    reading->reference.time_us = static_cast<uint64_t>(unsigned_value(argv[(*index)++]));
    reading->reference.angle_urad = static_cast<uint32_t>(unsigned_value(argv[(*index)++]));
    reading->reference.error = static_cast<int32_t>(signed_value(argv[(*index)++]));
    reading->reference.magnet_status = static_cast<int16_t>(signed_value(argv[(*index)++]));
}

int encode_encoder(int argc, char **argv)
{
    if (argc != 2 + 24)
    {
        fprintf(stderr, "encode-encoder precisa de 24 valores\n");
        return 2;
    }
    struct EncoderTelemetry message;
    memset(&message, 0, sizeof(message));
    int index = 2;
    message.sequence = static_cast<uint32_t>(unsigned_value(argv[index++]));
    message.sample_sequence = static_cast<uint32_t>(unsigned_value(argv[index++]));
    message.time_us = static_cast<uint64_t>(unsigned_value(argv[index++]));
    message.read_mode = static_cast<uint8_t>(unsigned_value(argv[index++]));
    fill_reading(&message.pendulum, argv, &index);
    fill_reading(&message.motor, argv, &index);
    message.pendulum_missed_periods = static_cast<uint32_t>(unsigned_value(argv[index++]));
    message.motor_missed_periods = static_cast<uint32_t>(unsigned_value(argv[index++]));
    unsigned char buffer[BYTES_LENGTH_ENCODER_TELEMETRY];
    EncodeEncoderTelemetry(&message, buffer);
    print_hex(buffer, BYTES_LENGTH_ENCODER_TELEMETRY);
    return 0;
}

int encode_burst(int argc, char **argv)
{
    if (argc != 2 + 5)
    {
        fprintf(stderr, "encode-burst precisa de 5 valores\n");
        return 2;
    }
    struct BurstTelemetry message;
    memset(&message, 0, sizeof(message));
    message.sequence = static_cast<uint32_t>(unsigned_value(argv[2]));
    message.time_us = static_cast<uint32_t>(unsigned_value(argv[3]));
    message.current_q_ma = static_cast<int16_t>(signed_value(argv[4]));
    message.speed_mrad_s = static_cast<int32_t>(signed_value(argv[5]));
    message.torque_unm = static_cast<int32_t>(signed_value(argv[6]));
    unsigned char buffer[BYTES_LENGTH_BURST_TELEMETRY];
    EncodeBurstTelemetry(&message, buffer);
    print_hex(buffer, BYTES_LENGTH_BURST_TELEMETRY);
    return 0;
}

int echo_encoder(const char *text)
{
    unsigned char buffer[256];
    int size = parse_hex(text, buffer, sizeof(buffer));
    if (size != BYTES_LENGTH_ENCODER_TELEMETRY)
    {
        fprintf(stderr, "payload de encoder com %d bytes\n", size);
        return 2;
    }
    struct EncoderTelemetry message;
    memset(&message, 0, sizeof(message));
    DecodeEncoderTelemetry(&message, buffer);
    unsigned char encoded[BYTES_LENGTH_ENCODER_TELEMETRY];
    EncodeEncoderTelemetry(&message, encoded);
    print_hex(encoded, BYTES_LENGTH_ENCODER_TELEMETRY);
    return 0;
}

int echo_burst(const char *text)
{
    unsigned char buffer[256];
    int size = parse_hex(text, buffer, sizeof(buffer));
    if (size != BYTES_LENGTH_BURST_TELEMETRY)
    {
        fprintf(stderr, "payload de rajada com %d bytes\n", size);
        return 2;
    }
    struct BurstTelemetry message;
    memset(&message, 0, sizeof(message));
    DecodeBurstTelemetry(&message, buffer);
    unsigned char encoded[BYTES_LENGTH_BURST_TELEMETRY];
    EncodeBurstTelemetry(&message, encoded);
    print_hex(encoded, BYTES_LENGTH_BURST_TELEMETRY);
    return 0;
}

int echo_values(const char *kind, const char *text)
{
    if (strcmp(kind, "encoder") == 0)
    {
        return echo_encoder(text);
    }
    return echo_burst(text);
}

} // namespace

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        return 2;
    }
    if (strcmp(argv[1], "encode-encoder") == 0)
    {
        return encode_encoder(argc, argv);
    }
    if (strcmp(argv[1], "encode-burst") == 0)
    {
        return encode_burst(argc, argv);
    }
    if (strcmp(argv[1], "echo-encoder") == 0 && argc == 3)
    {
        return echo_values("encoder", argv[2]);
    }
    if (strcmp(argv[1], "echo-burst") == 0 && argc == 3)
    {
        return echo_values("burst", argv[2]);
    }
    return 2;
}

"""


class BinaryProtocolTests(unittest.TestCase):
    def test_encoder_stage_codes_follow_the_bitproto_order(self):
        # A tabela do firmware é explícita; este teste prende nome->código no fio,
        # incluindo o código 0 para um nome fora da tabela.
        names = ["INIT", "OK", "CONFIG_READ", "CONFIG_WRITE", "CONFIG_VERIFY", "SETTLING",
                 "ADC", "STATUS_READ", "MAGNET", "ANGLE_READ", "ADC_RANGE", "ADC_SATURATED"]
        wire = subprocess.run([str(self.executable), "emit-stages"], check=True,
                              capture_output=True).stdout
        stages = [parse_encoder_status(payload).stage
                  for _, payload in FrameDecoder().feed(wire)]
        self.assertEqual(stages, names + ["INIT"])

    def test_manual_commands_round_trip_through_firmware_with_exact_units(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        for mode in (1, 2, 3):
            command = MotorCommand(mode, -500, -2000, 15000, 1000, 10000, 1500, 250, 2000)
            wire = motor_command(42, command, settings)
            output = subprocess.run([str(self.executable), "echo-motion"], input=wire,
                                    check=True, capture_output=True).stdout
            kind, payload = FrameDecoder().feed(output)[0]
            self.assertEqual((kind, len(payload)), (MSG_MOTION, MOTION.size))
            status = parse_motion(payload)
            self.assertEqual(status.time_us, 42)
            self.assertEqual((status.mode, status.torque_unm, status.speed_mrad_s,
                              status.position_mrad), (mode, -500, -2000, 15000))
            self.assertEqual((status.actual_position_mrad, status.actual_speed_mrad_s,
                              status.applied_torque_unm), (12500, -3500, -2000))
            self.assertEqual((status.velocity_kp_micro, status.velocity_ki_micro,
                              status.position_kp_milli), (1500, 250, 2000))

    def test_manual_commands_reject_invalid_limits_and_malformed_payloads(self):
        settings = replace(BenchSettings(), torque_constant_unm_a=100000)
        base = MotorCommand()
        for changes in ({"mode": 0}, {"mode": 4}, {"torque_unm": -2147483648},
                        {"torque_limit_unm": 10001}, {"torque_limit_unm": 0},
                        {"speed_limit_mrad_s": 100000}, {"speed_mrad_s": 10001},
                        {"position_mrad": 1000001}, {"velocity_kp_micro": 0},
                        {"velocity_ki_micro": -1}, {"position_kp_milli": 0}):
            command = replace(base, **changes)
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    validate_motor_command(command, settings)
                values = tuple(getattr(command, name) for name in command.__dataclass_fields__)
                wire = frame_message(MSG_COMMAND, MOTOR_COMMAND.pack(42, 13, *values))
                output = subprocess.run([str(self.executable), "echo-motion"], input=wire,
                                        check=True, capture_output=True).stdout
                self.assertEqual(output, b"")
        with self.assertRaises(ValueError):
            motor_command(42, base, BenchSettings())
        payload = FrameDecoder().feed(motor_command(42, base, settings))[0][1]
        for malformed in (payload[:-1], payload + b"\x00", payload[:5]):
            output = subprocess.run([str(self.executable), "echo-motion"],
                                    input=frame_message(MSG_COMMAND, malformed),
                                    check=True, capture_output=True).stdout
            self.assertEqual(output, b"")

    def test_adc_tables_round_trip_python_to_firmware_and_back(self):
        settings = replace(BenchSettings(), motor_adc_correction_mv=tuple(range(-15, 16)),
                           pendulum_adc_correction_mv=tuple(range(15, -16, -1)))
        wire = subprocess.run([str(self.executable), "echo"],
                              input=settings_command(100, "SET", settings),
                              capture_output=True, check=True).stdout
        frames = FrameDecoder().feed(wire)
        self.assertEqual(len(frames), 1)
        self.assertEqual(parse_snapshot(frames[0][1]).settings, settings)

    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.directory.cleanup)
        folder = Path(cls.directory.name)
        (folder / "esp_err.h").write_text('#include "esp_idf.h"\n')
        cls.executable = folder / "protocol"
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                f"-I{folder}",
                f"-I{ROOT / 'src'}", f"-I{ROOT / 'include'}",
                f"-I{ROOT / 'tests/fakes'}",
                str(ROOT / "tests/test_serial_commands.cpp"),
                str(ROOT / "src/telemetry/serial_protocol.cpp"),
                str(ROOT / "src/telemetry/serial_commands.cpp"),
                str(ROOT / "src/config/bench_settings.cpp"),
                str(ROOT / "src/config/encoder_settings.cpp"),
                str(ROOT / "src/telemetry/generated/telemetry_bp.c"),
                str(ROOT / "src/filters/low_pass_filter.cpp"),
                "-o",
                str(cls.executable),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        probe_source = folder / "codec_probe.cpp"
        probe_source.write_text(CODEC_PROBE_SOURCE)
        cls.codec_probe_executable = folder / "codec_probe"
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                f"-I{ROOT / 'src/telemetry/generated'}",
                str(probe_source),
                str(ROOT / "src/telemetry/generated/telemetry_bp.c"),
                "-o",
                str(cls.codec_probe_executable),
            ],
            check=True,
            capture_output=True,
            text=True,
        )

    def emitted_frames(self):
        wire = subprocess.run([str(self.executable), "emit"], check=True, capture_output=True).stdout
        return wire, FrameDecoder().feed(wire)

    def run_codec_probe(self, *arguments):
        output = subprocess.run([str(self.codec_probe_executable), *arguments],
                                check=True, capture_output=True, text=True)
        return bytes.fromhex(output.stdout.strip())

    def test_c_encoder_preserves_units_timestamps_raw_angles_and_diagnostics(self):
        _, frames = self.emitted_frames()
        sample = parse_telemetry(frames[0][1])
        self.assertEqual(sample.sequence, 0xFFFFFFFF)
        self.assertEqual(sample.time_us, 10000000123)
        self.assertEqual(sample.pendulum_angle_rad, 1.0)
        self.assertEqual(sample.pendulum_raw_angle_rad, 1.05)
        self.assertFalse(sample.motor_valid)
        self.assertEqual(sample.motor_error, 259)
        self.assertEqual(sample.motor_voltage_mv, -1)
        self.assertEqual(sample.pendulum_i2c_time_us, 10000000050)
        self.assertEqual(sample.pendulum_i2c_angle_rad, 1.15)
        self.assertTrue(sample.pendulum_i2c_valid)
        self.assertEqual(sample.pendulum_i2c_magnet_status, 0x33)
        self.assertEqual(sample.pendulum_i2c_error, 0)
        self.assertFalse(sample.motor_i2c_valid)
        self.assertEqual(sample.motor_i2c_error, 264)
        diagnostic = parse_encoder_status(frames[1][1])
        self.assertEqual((diagnostic.stage, diagnostic.config_register), ("CONFIG_READ", -1))
        settings = parse_snapshot(frames[2][1]).settings
        self.assertEqual((settings.motor_supply_mv, settings.motor_filter_cutoff_hz), (24000, 60))

    def test_control_and_identification_preserve_signs_units_and_results(self):
        _, frames = self.emitted_frames()
        control = parse_control(frames[3][1])
        self.assertEqual((control.enabled, control.calibrated, control.state_ready), (1, 1, 1))
        self.assertEqual((control.pendulum_angle_urad, control.wheel_speed_urad_s), (-50000, -3000000))
        self.assertEqual((control.torque_unm, control.target_current_ma, control.current_q_ma), (4000, 40, 39))
        motor = parse_motor(frames[4][1])
        self.assertEqual((motor.stage, motor.pole_pairs, motor.resistance_mohm), (10, 7, 5300))
        self.assertEqual((motor.inductance_d_uh, motor.inductance_q_uh), (1200, 1300))
        self.assertEqual((motor.kv_milli, motor.torque_constant_unm_a), (140000, 102300))

    def test_motor_fault_preserves_trigger_currents_and_timing(self):
        _, frames = self.emitted_frames()
        diagnostic = parse_motor_diagnostic(frames[5][1])
        self.assertEqual((diagnostic.time_us, diagnostic.fault, diagnostic.stage), (10000000111, 8, 2))
        self.assertEqual((diagnostic.sample_age_us, diagnostic.sample_limit_us), (5200, 7500))
        self.assertEqual((diagnostic.phase_a_ua, diagnostic.phase_b_ua, diagnostic.phase_c_ua),
                         (270000, -160000, -110000))
        self.assertEqual((diagnostic.error, diagnostic.current_limit_ua), (0x103, 250000))
        text = motor_diagnostic_text(diagnostic)
        self.assertIn("corrente de fase acima do limite", text)
        self.assertIn("0.2700 A", text)
        self.assertIn("0.2500 A", text)
        self.assertIsNone(parse_motor_diagnostic(bytes(10)))
        fields = list(MOTOR_DIAGNOSTIC.unpack(frames[5][1]))
        for index, value in ((1, 28), (2, 17), (7, -1), (8, 2), (12, -1)):
            changed = fields.copy()
            changed[index] = value
            self.assertIsNone(parse_motor_diagnostic(MOTOR_DIAGNOSTIC.pack(*changed)))

    def test_alignment_failure_labels_window_averages(self):
        _, frames = self.emitted_frames()
        diagnostic = replace(parse_motor_diagnostic(frames[5][1]), fault=25,
                             phase_a_ua=-60000, phase_b_ua=30000, phase_c_ua=30000)
        text = motor_diagnostic_text(diagnostic)
        self.assertIn("Correntes médias do alinhamento", text)
        self.assertIn("maior média em módulo 0.0600 A", text)
        self.assertNotIn("Correntes no disparo", text)

    def test_bridge_snapshot_reaches_gui_message_queue(self):
        _, frames = self.emitted_frames()
        diagnostic = parse_motor_drive(frames[6][1])
        pending, messages = Queue(), Queue()
        with patch("pendulum_bench.session.read_events", return_value=iter([diagnostic])):
            read_serial(None, pending, Event(), messages=messages)
        self.assertEqual(messages.get_nowait(), ("motor_drive", diagnostic))
        self.assertTrue(pending.empty())

    def test_bridge_snapshot_preserves_enable_pwm_angles_and_signed_speed(self):
        _, frames = self.emitted_frames()
        diagnostic = parse_motor_drive(frames[6][1])
        self.assertEqual((diagnostic.time_us, diagnostic.previous_sample_time_us), (10000000111, 9999995000))
        self.assertEqual((diagnostic.enable_requested, diagnostic.enable_level), (1, 1))
        self.assertEqual((diagnostic.duty_a, diagnostic.duty_b, diagnostic.duty_c), (1100, 986, 986))
        self.assertEqual((diagnostic.voltage_d_mv, diagnostic.voltage_q_mv), (500, -20))
        self.assertEqual((diagnostic.previous_angle_urad, diagnostic.sample_angle_urad, diagnostic.speed_urad_s),
                         (200000, 100000, -20000000))
        self.assertIn("EN solicitado/lido 1/1", motor_drive_text(diagnostic))
        self.assertIsNone(parse_motor_drive(bytes(10)))
        fields = list(MOTOR_DRIVE.unpack(frames[6][1]))
        for index, value in ((1, 2), (2, 2), (3, 2048), (12, 2)):
            changed = fields.copy()
            changed[index] = value
            self.assertIsNone(parse_motor_drive(MOTOR_DRIVE.pack(*changed)))

    def test_system_reset_reason_memory_and_stacks_reach_the_gui(self):
        _, frames = self.emitted_frames()
        diagnostic = parse_system_diagnostic(frames[7][1])
        self.assertEqual((diagnostic.reset_reason, diagnostic.cpu_0_reset_reason), (5, 7))
        self.assertEqual((diagnostic.free_heap_bytes, diagnostic.minimum_heap_bytes), (200000, 180000))
        self.assertEqual(diagnostic.control_stack_free_bytes, 3072)
        self.assertEqual((diagnostic.control_work_us, diagnostic.control_work_max_us), (42, 88))
        self.assertEqual((diagnostic.foc_work_us, diagnostic.foc_work_max_us), (17, 25))
        text = system_diagnostic_text(diagnostic)
        self.assertIn("watchdog de interrupção", text)
        self.assertIn("Trabalho da task de controle 42 µs (máx. 88)", text)
        self.assertIn("FOC 17 µs (máx. 25)", text)
        self.assertIsNone(parse_system_diagnostic(bytes(10)))
        pending, messages = Queue(), Queue()
        with patch("pendulum_bench.session.read_events", return_value=iter([diagnostic])):
            read_serial(None, pending, Event(), messages=messages)
        self.assertEqual(messages.get_nowait(), ("system_diagnostic", diagnostic))
        self.assertTrue(pending.empty())

    def test_current_sense_preserves_adc_offsets(self):
        _, frames = self.emitted_frames()
        diagnostic = parse_current_sense(frames[8][1])
        self.assertEqual((diagnostic.adc_voltage_a_mv, diagnostic.adc_voltage_b_mv), (1785, 1730))
        self.assertEqual((diagnostic.offset_a_mv, diagnostic.offset_b_mv), (1650, 1650))
        self.assertIsNone(parse_current_sense(bytes(10)))
        values = list(CURRENT_SENSE.unpack(frames[8][1]))
        for index, value in ((1, 2), (2, -2), (3, 5001)):
            changed = values.copy()
            changed[index] = value
            self.assertIsNone(parse_current_sense(CURRENT_SENSE.pack(*changed)))
        pending, messages = Queue(), Queue()
        with patch("pendulum_bench.session.read_events", return_value=iter([diagnostic])):
            read_serial(None, pending, Event(), messages=messages)
        self.assertEqual(messages.get_nowait(), ("current_sense", diagnostic))

    def test_inductance_context_preserves_rejection_and_reaches_interface(self):
        _, frames = self.emitted_frames()
        pulse = parse_inductance(frames[9][1])
        self.assertEqual((pulse.axis, pulse.status, pulse.attempts, pulse.batches), (1, 4, 8, 0))
        self.assertEqual((pulse.delay_us, pulse.pulse_us), (100, 108))
        self.assertEqual((pulse.baseline_ua, pulse.response_ua, pulse.ratio_ppm), (-2000, 150000, 930000))
        text = inductance_text(pulse)
        self.assertIn("corrente estabilizada", text)
        self.assertIn("108 µs", text)
        self.assertIn("0.930", text)
        self.assertIsNone(parse_inductance(bytes(10)))
        values = list(INDUCTANCE.unpack(frames[9][1]))
        for index, value in ((1, 3), (2, 9), (3, 97), (4, 5), (5, 201)):
            changed = values.copy()
            changed[index] = value
            self.assertIsNone(parse_inductance(INDUCTANCE.pack(*changed)))
        pending, messages = Queue(), Queue()
        with patch("pendulum_bench.session.read_events", return_value=iter([pulse])):
            read_serial(None, pending, Event(), messages=messages)
        self.assertEqual(messages.get_nowait(), ("inductance", pulse))
        self.assertTrue(pending.empty())

    def test_burst_telemetry_round_trip_and_size_validation(self):
        _, frames = self.emitted_frames()
        kind, payload = frames[10]
        self.assertEqual((kind, len(payload)), (MSG_BURST, BurstTelemetry.BYTES_LENGTH))
        self.assertEqual(BurstTelemetry.BYTES_LENGTH, 18)
        self.assertEqual(payload.hex(), BURST_REFERENCE_BYTES["sinais"])
        burst = parse_burst(payload)
        self.assertEqual((burst.sequence, burst.time_us, burst.current_q_ma,
                          burst.speed_mrad_s, burst.torque_unm), (7, 123456, 250, 50000, 75000))
        for malformed in (payload[:-1], payload + b"\x00"):
            self.assertIsNone(parse_burst(malformed))

    def test_raw_capture_preserves_panic_text_and_corrupt_bytes_before_decoding(self):
        wire, _ = self.emitted_frames()
        received = b"Guru Meditation Error: Core 0 panic\n\x00\xff\x00" + wire
        stop = Event()
        def read(size):
            stop.set()
            return received[:size]
        connection = SimpleNamespace(in_waiting=len(received), read=read)
        raw_log = BytesIO()
        events = list(read_events(connection, stop, raw_log=raw_log))
        self.assertEqual(raw_log.getvalue(), received)
        frames = FrameDecoder().feed(wire)
        self.assertEqual(parse_system_diagnostic(frames[7][1]), events[-5])
        self.assertEqual(parse_current_sense(frames[8][1]), events[-4])
        self.assertEqual(parse_inductance(frames[9][1]), events[-3])
        self.assertEqual(parse_burst(frames[10][1]), events[-2])
        self.assertEqual(parse_calibration(frames[11][1]), events[-1])

    def test_python_commands_decode_in_c_and_return_matching_snapshot(self):
        wanted = replace(
            BenchSettings(),
            read_mode="I2C",
            motor_supply_mv=24000,
            motor_zero_mdeg=359999,
            motor_filter_cutoff_hz=60,
            pendulum_filter_cutoff_hz=12,
            motor_min_mv=-50,
            motor_max_mv=3040,
            pendulum_min_mv=-35,
            pendulum_max_mv=3360,
        )
        actions = ("GET", "SET", "SAVE", "ENABLE", "DISABLE", "CALIBRATE", "HEARTBEAT",
                   "MEASURE_RL", "MEASURE_KV", "TEST_DRIVE", "ARM", "SPIN")
        for action in actions:
            wire = settings_command(0xFFFFFFFF, action, wanted if action == "SET" else None)
            output = subprocess.run([str(self.executable), "echo"], input=wire, check=True, capture_output=True).stdout
            reply = parse_snapshot(FrameDecoder().feed(output)[0][1])
            self.assertEqual((reply.action, reply.request_id, reply.status), (action, 0xFFFFFFFF, "OK"))
            self.assertEqual(reply.settings, wanted if action == "SET" else BenchSettings())

    def test_fragmentation_noise_crc_corruption_truncation_and_oversized_chunks(self):
        wire, expected = self.emitted_frames()
        decoder = FrameDecoder()
        received = []
        for byte in b"boot logs\n" + wire:
            received.extend(decoder.feed(bytes((byte,))))
        self.assertEqual(received, expected)
        packet = frame_message(MSG_TELEMETRY, expected[0][1])
        damaged = bytearray(packet)
        damaged[12] ^= 1
        for rejected in (bytes(damaged), packet[:20], b"\x55" * 5000, b"\x00\xff\x55\x00"):
            self.assertEqual(FrameDecoder().feed(rejected + packet), [expected[0]])
        self.assertEqual(len(packet), 107)
        self.assertEqual(len(expected[0][1]), TELEMETRY.size)

    def test_crc_and_invalid_samples_are_rejected(self):
        _, frames = self.emitted_frames()
        fields = list(TELEMETRY.unpack(frames[0][1]))
        for index, value in (
            (3, 2), (4, 10000000124), (5, 7000000), (6, 7000000),
            (9, 10000000124), (10, 7000000),
            (12, -2), (12, 256), (12, 0),
        ):
            changed = fields.copy()
            changed[index] = value
            self.assertIsNone(parse_telemetry(TELEMETRY.pack(*changed)))

    def test_c_parser_recovers_without_executing_damaged_commands(self):
        subprocess.run([str(self.executable)], check=True)

    def test_simple_commands_have_no_settings_and_set_requires_full_payload(self):
        for action in ("GET", "SAVE", "ENABLE", "DISABLE", "CALIBRATE", "HEARTBEAT",
                       "MEASURE_RL", "MEASURE_KV", "TEST_DRIVE", "ARM", "SPIN"):
            wire = settings_command(42, action)
            kind, payload = FrameDecoder().feed(wire)[0]
            self.assertEqual((kind, len(payload), len(wire)), (MSG_COMMAND, 5, 13))
        set_payload = FrameDecoder().feed(settings_command(42, "SET", BenchSettings()))[0][1]
        self.assertEqual(len(set_payload), SET_COMMAND.size)
        malformed = [COMMAND.pack(1, 1), COMMAND.pack(2, 3), COMMAND.pack(3, 255),
                     set_payload[:-1], set_payload + b"\x00"]
        for action in (0, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12):
            malformed.append(COMMAND.pack(4, action) + set_payload[COMMAND.size:])
        valid = settings_command(123, "DISABLE")
        for payload in malformed:
            output = subprocess.run([str(self.executable), "echo"],
                                    input=frame_message(MSG_COMMAND, payload) + valid,
                                    capture_output=True, check=True).stdout
            replies = FrameDecoder().feed(output)
            self.assertEqual(len(replies), 1)
            self.assertEqual(parse_snapshot(replies[0][1]).request_id, 123)

    def test_invalid_firmware_samples_without_error_do_not_become_valid(self):
        output = subprocess.run([str(self.executable), "emit-invalid"],
                                capture_output=True, check=True).stdout
        sample = parse_telemetry(FrameDecoder().feed(output)[0][1])
        self.assertFalse(sample.pendulum_valid)
        self.assertFalse(sample.pendulum_i2c_valid)
        self.assertEqual(sample.pendulum_error, 0x103)
        self.assertEqual(sample.pendulum_i2c_error, 0x103)

    def test_telemetry_integer_widths_preserve_full_timestamps_errors_and_counters(self):
        _, frames = self.emitted_frames()
        values = list(TELEMETRY.unpack(frames[0][1]))
        values[2] = 0x7FFFFFFFFFFFFFFF
        for index in (4, 9, 13, 18):
            values[index] = values[2] - 1
        for index in (5, 6, 10, 14, 15, 19):
            values[index] = 6283185
        for index in (7, 11, 16, 20):
            values[index] = -0x80000000
        values[22:] = [0xFFFFFFFF, 0xFFFFFFFF]
        payload = TELEMETRY.pack(*values)
        wire = subprocess.run([str(self.executable), "echo-telemetry"],
                              input=frame_message(MSG_TELEMETRY, payload),
                              capture_output=True, check=True).stdout
        self.assertEqual(FrameDecoder().feed(wire), [(MSG_TELEMETRY, payload)])
        sample = parse_telemetry(payload)
        self.assertEqual(len(payload), 99)
        self.assertEqual(sample.time_us, values[2])
        self.assertEqual(sample.motor_i2c_error, -0x80000000)
        self.assertEqual(sample.motor_missed_periods, 0xFFFFFFFF)
        self.assertEqual(sample.motor_raw_angle_rad, 6.283185)
        self.assertFalse(sample.pendulum_valid)
        for angle in (-1, 1 << 24):
            values[5] = angle
            with self.assertRaises(StructError):
                TELEMETRY.pack(*values)


    def test_calibration_command_and_status_preserve_encoder_mode_progress_and_error(self):
        wire = calibration_command(77, 1, 1, 1)
        kind, payload = FrameDecoder().feed(wire)[0]
        self.assertEqual((kind, len(payload)), (MSG_COMMAND, CALIBRATION_COMMAND.size))
        output = subprocess.run([str(self.executable), "echo"], input=wire,
                                check=True, capture_output=True).stdout
        reply = parse_snapshot(FrameDecoder().feed(output)[0][1])
        self.assertEqual((reply.action, reply.request_id, reply.status),
                         ("CALIBRATION", 77, "OK"))
        # A ação 2 conclui a coleta e é aceita; só 3 ou mais é inválida.
        finish_wire = calibration_command(82, 1, 0, 2)
        finish_output = subprocess.run([str(self.executable), "echo"], input=finish_wire,
                                       check=True, capture_output=True).stdout
        self.assertEqual(parse_snapshot(FrameDecoder().feed(finish_output)[0][1]).action,
                         "CALIBRATION")
        for values in ((78, 14, 2, 0, 1), (79, 14, 1, 2, 1),
                       (80, 14, 1, 0, 3), (81, 14, 3, 0, 1)):
            invalid = frame_message(MSG_COMMAND, CALIBRATION_COMMAND.pack(*values))
            output = subprocess.run([str(self.executable), "echo"], input=invalid,
                                    check=True, capture_output=True).stdout
            self.assertEqual(output, b"")

        _, frames = self.emitted_frames()
        self.assertEqual(frames[11][0], MSG_CALIBRATION)
        status = parse_calibration(frames[11][1])
        self.assertEqual((status.encoder, status.mode, status.state), (1, 1, 1))
        self.assertEqual((status.progress, status.coverage_deg, status.samples), (42, 31, 883))
        self.assertEqual(status.error, 0)
        self.assertIn("refino central", calibration_text(status))
        self.assertIn("883 amostras", calibration_text(status))
        self.assertIsNone(parse_calibration(bytes(10)))
        values = list(CALIBRATION.unpack(frames[11][1]))
        for index, value in ((1, 2), (2, 3), (3, 5), (4, 101), (5, 361)):
            changed = values.copy()
            changed[index] = value
            self.assertIsNone(parse_calibration(CALIBRATION.pack(*changed)))
    def test_generated_python_codec_matches_the_reference_bytes(self):
        # Encode, decode e re-encode para levar os vetores pelos dois sentidos.
        for name, values in ENCODER_VECTORS.items():
            with self.subTest(message="EncoderTelemetry", vector=name):
                message = encoder_message(values)
                payload = bytes(message.encode())
                self.assertEqual(payload.hex(), ENCODER_REFERENCE_BYTES[name])
                decoded = EncoderTelemetry()
                decoded.decode(payload)
                self.assertEqual(encoder_values(decoded), values)
                self.assertEqual(bytes(decoded.encode()), payload)
        for name, values in BURST_VECTORS.items():
            with self.subTest(message="BurstTelemetry", vector=name):
                message = burst_message(values)
                payload = bytes(message.encode())
                self.assertEqual(payload.hex(), BURST_REFERENCE_BYTES[name])
                decoded = BurstTelemetry()
                decoded.decode(payload)
                self.assertEqual(burst_values(decoded), values)
                self.assertEqual(bytes(decoded.encode()), payload)

    def test_generated_c_codec_matches_python_in_both_directions(self):
        for name, values in ENCODER_VECTORS.items():
            with self.subTest(message="EncoderTelemetry", vector=name):
                python_payload = bytes(encoder_message(values).encode())
                native_payload = self.run_codec_probe("encode-encoder", *map(str, values))
                self.assertEqual(native_payload, python_payload)
                self.assertEqual(native_payload.hex(), ENCODER_REFERENCE_BYTES[name])
                # O C decodifica e recodifica o payload do Python sem alterá-lo.
                self.assertEqual(self.run_codec_probe("echo-encoder", python_payload.hex()),
                                 python_payload)
        for name, values in BURST_VECTORS.items():
            with self.subTest(message="BurstTelemetry", vector=name):
                python_payload = bytes(burst_message(values).encode())
                native_payload = self.run_codec_probe("encode-burst", *map(str, values))
                self.assertEqual(native_payload, python_payload)
                self.assertEqual(native_payload.hex(), BURST_REFERENCE_BYTES[name])
                self.assertEqual(self.run_codec_probe("echo-burst", python_payload.hex()),
                                 python_payload)

    def test_flat_telemetry_codec_uses_the_generated_encoder_telemetry(self):
        # telemetry.py, serial_fixtures e benchmark_bench usam a tupla plana;
        # ela precisa codificar exatamente como o codec gerado.
        self.assertEqual(TELEMETRY.size, EncoderTelemetry.BYTES_LENGTH)
        for name, values in ENCODER_VECTORS.items():
            with self.subTest(vector=name):
                generated = bytes(encoder_message(values).encode())
                self.assertEqual(TELEMETRY.pack(*values), generated)
                self.assertEqual(TELEMETRY.unpack(generated), values)

    def test_generated_codecs_match_the_schema_and_reproduce(self):
        schema = ROOT / "proto/telemetry.bitproto"
        with tempfile.TemporaryDirectory() as first, tempfile.TemporaryDirectory() as second:
            for folder in (first, second):
                subprocess.run(["bitproto", "-O", "--endian=little", "c", str(schema), folder],
                               check=True, capture_output=True)
                subprocess.run(["bitproto", "py", str(schema), folder],
                               check=True, capture_output=True)
            first, second = Path(first), Path(second)
            for name in ("telemetry_bp.h", "telemetry_bp.c"):
                self.assertEqual((first / name).read_bytes(), (second / name).read_bytes())
                self.assertEqual((first / name).read_bytes(),
                                 (ROOT / "src/telemetry/generated" / name).read_bytes())
            first_codec = prepare_python_codec((first / "telemetry_bp.py").read_bytes())
            self.assertEqual(first_codec,
                             prepare_python_codec((second / "telemetry_bp.py").read_bytes()))
            self.assertEqual(first_codec,
                             (ROOT / "pendulum_bench/telemetry_bp.py").read_bytes())

    def test_installed_package_loads_the_generated_codec_outside_the_repository(self):
        code = ("import pendulum_bench.telemetry_bp as codec\n"
                "from pendulum_bench.telemetry_bp import BurstTelemetry, EncoderTelemetry\n"
                "print(codec.__file__)\n"
                "print(BurstTelemetry.BYTES_LENGTH, EncoderTelemetry.BYTES_LENGTH)")
        environment = {name: value for name, value in os.environ.items() if name != "PYTHONPATH"}
        with tempfile.TemporaryDirectory() as folder:
            output = subprocess.run([sys.executable, "-c", code], cwd=folder,
                                    env=environment, capture_output=True, text=True)
        if output.returncode != 0:
            self.fail(f"o pacote instalado não importou o codec fora do repositório: "
                      f"{output.stderr.strip()}")
        module_path, sizes = output.stdout.splitlines()[:2]
        self.assertEqual(Path(module_path).name, "telemetry_bp.py")
        self.assertEqual(Path(module_path).parent.name, "pendulum_bench")
        self.assertEqual(sizes, "18 99")


if __name__ == "__main__":
    unittest.main()
