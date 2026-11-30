"""Quadros seriais de teste com o mesmo esquema usado pelo firmware."""

from dataclasses import fields, replace
import math
from queue import Empty
from struct import error as StructError
import time

from pendulum_bench import parse_telemetry
from pendulum_bench.diagnostics import STAGES, parse_encoder_status
from pendulum_bench.protocol import (
    DIAGNOSTIC,
    COMMAND,
    FrameDecoder,
    MSG_DIAGNOSTIC,
    MSG_SETTINGS,
    MSG_TELEMETRY,
    SNAPSHOT,
    TELEMETRY,
    frame_message,
)
from pendulum_bench.session import BenchSession, _Command
from pendulum_bench.settings import ACTIONS, BenchSettings, parse_snapshot, WIRE_SETTINGS_FIELDS
from pendulum_bench.stream import put_latest
from pendulum_bench.lqr_calibration import CANCEL_LQR_CALIBRATION, START_LQR_CALIBRATION


def read_serial(connection, pending, stop, csv_writer=None, commands=None, messages=None, raw_log=None):
    """Adapta fixtures de filas ao worker real; não implementa outro receptor."""
    class QueueSession(BenchSession):
        def _next_command(self):
            if commands is None:
                return None
            try:
                packet = commands.get_nowait()
            except Empty:
                return None
            if packet in (START_LQR_CALIBRATION, CANCEL_LQR_CALIBRATION):
                return _Command(None, packet, None)
            _, payload = FrameDecoder().feed(packet)[0]
            request_id, action = COMMAND.unpack(payload[:COMMAND.size])
            return _Command(request_id, ACTIONS[action], packet)

        def _publish(self, kind, value, time_s):
            if messages is None or kind in ("heartbeat", "request_sent", "request_cancelled"):
                return
            if kind == "calibration":
                value = {item.name: getattr(value, item.name) for item in fields(value)}
                kind = "lqr_calibration"
            if kind == "encoder_diagnostic":
                kind = "diagnostic"
            messages.put((kind, value))

        def _publish_sample(self, sample, stats, time_s):
            put_latest(pending, (sample, stats))

    class EmptyConnection:
        def write(self, packet):
            return len(packet)

    session = QueueSession(clock=lambda: time.monotonic())
    session._stop = stop
    try:
        session._read_loop(connection if connection is not None else EmptyConnection(), csv_writer, raw_log)
    except Exception as error:
        put_latest(pending, error)


def parse_line(line):
    # Notação compacta das fixtures; a validação é feita pelo parser binário real.
    fields = line.strip().split(",")
    if len(fields) != 18 or fields[:2] != ["T", "1"] or fields[5] not in ("ANALOG", "I2C"):
        return None
    try:
        payload = TELEMETRY.pack(
            int(fields[2]),
            int(fields[3]),
            int(fields[4]),
            int(fields[5] == "I2C"),
            int(fields[6]),
            round(float(fields[7]) * 1e6),
            round(float(fields[7]) * 1e6),
            int(fields[9]),
            int(fields[10]),
            int(fields[6]),
            round(float(fields[7]) * 1e6) if fields[5] == "I2C" else 0,
            int(fields[9]) if fields[5] == "I2C" else 0x103,
            0x20 if fields[5] == "I2C" and int(fields[8]) else -1,
            int(fields[11]),
            round(float(fields[12]) * 1e6),
            round(float(fields[12]) * 1e6),
            int(fields[14]),
            int(fields[15]),
            int(fields[11]),
            round(float(fields[12]) * 1e6) if fields[5] == "I2C" else 0,
            int(fields[14]) if fields[5] == "I2C" else 0x103,
            0x20 if fields[5] == "I2C" and int(fields[13]) else -1,
            int(fields[16]),
            int(fields[17]),
        )
        sample = parse_telemetry(payload)
        if sample is not None and (int(fields[8]) != sample.pendulum_valid or
                                   int(fields[13]) != sample.motor_valid):
            return None
        return sample
    except (ValueError, OverflowError, StructError):
        return None


def settings_values(settings):
    values = (settings.read_mode, *(getattr(settings, name) for name in WIRE_SETTINGS_FIELDS),
              *settings.motor_adc_correction_mv, *settings.pendulum_adc_correction_mv)
    return ",".join(map(str, values))


def parse_settings_reply(line):
    fields = line.strip().split(",")
    if fields[:3] == ["S", "6", "CONFIG"]:
        action, request, status, values = "STATUS", 0, "OK", fields[3:]
    elif fields[:2] == ["A", "6"] and len(fields) >= 5:
        action, request, status, values = fields[2], fields[3], fields[4], fields[5:]
    else:
        return None
    try:
        numeric_values = values[1:] if values else settings_values(BenchSettings()).split(",")[1:]
        numbers = [int(value) for value in numeric_values]
        payload = SNAPSHOT.pack(
            int(request),
            ("GET", "SET", "SAVE", "STATUS").index(action),
            ("OK", "BUSY", "INVALID", "ERROR").index(status),
            int(bool(values) and values[0] == "I2C"),
            *numbers,
        )
        return parse_snapshot(payload)
    except (ValueError, OverflowError, StructError):
        return None


def parse_diagnostic(line):
    fields = line.strip().split(",")
    if len(fields) != 9 or fields[:2] != ["D", "1"] or fields[2] not in ("MOTOR", "PENDULUM"):
        return None
    try:
        if fields[4] not in ("ANALOG", "I2C"):
            return None
        payload = DIAGNOSTIC.pack(
            int(fields[2] == "MOTOR"),
            int(fields[3]),
            int(fields[4] == "I2C"),
            tuple(STAGES).index(fields[5]),
            *(int(value) for value in fields[6:]),
        )
        return parse_encoder_status(payload)
    except (ValueError, OverflowError, StructError):
        return None


def binary_sample(sample):
    return replace(sample, pendulum_raw_angle_rad=sample.pendulum_angle_rad, motor_raw_angle_rad=sample.motor_angle_rad)


def telemetry_frame(sample):
    if isinstance(sample, str):
        sample = binary_sample(parse_line(sample))
    readings = []
    for name in ("pendulum", "motor"):
        readings.extend(
            (
                getattr(sample, f"{name}_time_us"),
                round(getattr(sample, f"{name}_angle_rad") * 1e6),
                round(getattr(sample, f"{name}_raw_angle_rad") * 1e6),
                getattr(sample, f"{name}_error"),
                getattr(sample, f"{name}_voltage_mv"),
                getattr(sample, f"{name}_i2c_time_us"),
                round(getattr(sample, f"{name}_i2c_angle_rad") * 1e6),
                getattr(sample, f"{name}_i2c_error"),
                getattr(sample, f"{name}_i2c_magnet_status"),
            )
        )
    return frame_message(
        MSG_TELEMETRY,
        TELEMETRY.pack(
            sample.sequence,
            sample.sample_sequence,
            sample.time_us,
            int(sample.read_mode == "I2C"),
            *readings,
            sample.pendulum_missed_periods,
            sample.motor_missed_periods,
        ),
    )


def diagnostic_frame(line):
    event = parse_diagnostic(line)
    return frame_message(
        MSG_DIAGNOSTIC,
        DIAGNOSTIC.pack(
            int(event.sensor == "MOTOR"),
            event.time_us,
            int(event.read_mode == "I2C"),
            tuple(STAGES).index(event.stage),
            event.error,
            event.config_register,
            event.magnet_status,
        ),
    )


def settings_frame(line):
    event = parse_settings_reply(line)
    settings = event.settings
    return frame_message(
        MSG_SETTINGS,
        SNAPSHOT.pack(
            event.request_id or 0,
            ("GET", "SET", "SAVE", "STATUS").index(event.action),
            ("OK", "BUSY", "INVALID", "ERROR").index(event.status),
            int(settings.read_mode == "I2C"),
            *(getattr(settings, name) for name in WIRE_SETTINGS_FIELDS),
            *settings.motor_adc_correction_mv, *settings.pendulum_adc_correction_mv,
        ),
    )


def calibration_samples(name, settings, minimum_mv=-35, maximum_mv=3350, sweep_deg=340, speed_rad_s=0.6):
    """Movimento conhecido com atraso I2C, ruído ADC e zero/sentido configuráveis."""
    base = parse_line("T,1,1,1,11000,ANALOG,10500,1.0,1,0,525,10000,2.0,1,0,1050,0,0")
    period_us = getattr(settings, f"{name}_period_us")
    count = math.ceil(math.radians(sweep_deg) / speed_rad_s * 1e6 / period_us)
    zero_rad = getattr(settings, f"{name}_zero_mdeg") * math.tau / 360000
    direction = -1 if getattr(settings, f"{name}_reverse") else 1
    for index in range(count + 1):
        time_us = 1000000 + index * period_us
        adc_angle_rad = math.radians(30) + min(math.radians(sweep_deg), speed_rad_s * index * period_us / 1e6)
        i2c_angle_rad = (direction * (adc_angle_rad + speed_rad_s * 0.001 - zero_rad)) % math.tau
        fraction = (adc_angle_rad % math.tau) / math.tau
        voltage_mv = round(minimum_mv + (maximum_mv - minimum_mv) * fraction) + index % 5 - 2
        yield replace(base, sequence=index + 1, sample_sequence=index + 1, time_us=time_us + 2000, **{
            f"{name}_time_us": time_us,
            f"{name}_voltage_mv": voltage_mv,
            f"{name}_i2c_time_us": time_us + 1000,
            f"{name}_i2c_angle_rad": i2c_angle_rad,
            f"{name}_i2c_valid": True,
            f"{name}_i2c_error": 0,
            f"{name}_i2c_magnet_status": 0x20,
        })


def static_samples(name, offset_deg=0.0, drift_deg=0.0, noise_deg=0.1, count=420, period_us=5000):
    """Pose parada: ADC desviado da referência I2C, com ruído e deriva opcionais."""
    base = parse_line("T,1,1,1,11000,ANALOG,10500,1.0,1,0,525,10000,2.0,1,0,1050,0,0")
    i2c_angle_rad = math.radians(88.0)
    for index in range(count):
        time_us = 1000000 + index * period_us
        noise_rad = math.radians(noise_deg) * math.sin(index * 2.399963)
        angle_rad = (i2c_angle_rad + math.radians(offset_deg + drift_deg * index / count)
                     + noise_rad) % math.tau
        yield replace(base, sequence=index + 1, sample_sequence=index + 1, time_us=time_us + 2000, **{
            f"{name}_time_us": time_us,
            f"{name}_raw_angle_rad": angle_rad,
            f"{name}_i2c_time_us": time_us + 1000,
            f"{name}_i2c_angle_rad": i2c_angle_rad,
            f"{name}_i2c_valid": True,
            f"{name}_i2c_error": 0,
            f"{name}_i2c_magnet_status": 0x20,
        })
