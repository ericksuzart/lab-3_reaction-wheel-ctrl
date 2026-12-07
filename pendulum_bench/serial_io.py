"""Abertura da serial e leitura de quadros, compartilhadas com a descoberta."""

import time

import serial

from .telemetry import parse_telemetry
from .control import (
    parse_balance, parse_burst, parse_calibration, parse_control, parse_current_sense,
    parse_inductance, parse_motor, parse_motor_diagnostic, parse_motor_drive,
)
from .diagnostics import parse_encoder_status, parse_system_diagnostic
from .motion import parse_motion
from .protocol import (
    FrameDecoder, MSG_DIAGNOSTIC, MSG_SETTINGS, MSG_TELEMETRY, MSG_CONTROL, MSG_MOTOR,
    MSG_MOTOR_DIAGNOSTIC, MSG_MOTOR_DRIVE, MSG_SYSTEM_DIAGNOSTIC, MSG_CURRENT_SENSE,
    MSG_INDUCTANCE, MSG_MOTION, MSG_BALANCE, MSG_BURST, MSG_CALIBRATION,
)
from .settings import parse_snapshot


def open_serial(port: str, baud: int):
    connection = serial.serial_for_url(port, baudrate=baud, timeout=0.01, write_timeout=0.1, do_not_open=True)
    # Liberar os sinais antes de abrir reduz resets durante a descoberta e a conexão.
    connection.dtr = False
    connection.rts = False
    connection.open()
    return connection


def read_events(connection, stop, deadline_s=None, raw_log=None):
    decoder = FrameDecoder()
    parsers = {
        MSG_TELEMETRY: parse_telemetry,
        MSG_SETTINGS: parse_snapshot,
        MSG_DIAGNOSTIC: parse_encoder_status,
        MSG_CONTROL: parse_control,
        MSG_MOTOR: parse_motor,
        MSG_MOTOR_DIAGNOSTIC: parse_motor_diagnostic,
        MSG_MOTOR_DRIVE: parse_motor_drive,
        MSG_SYSTEM_DIAGNOSTIC: parse_system_diagnostic,
        MSG_CURRENT_SENSE: parse_current_sense,
        MSG_INDUCTANCE: parse_inductance,
        MSG_MOTION: parse_motion,
        MSG_BALANCE: parse_balance,
        MSG_BURST: parse_burst,
        MSG_CALIBRATION: parse_calibration,
    }
    while not stop.is_set() and (deadline_s is None or time.monotonic() < deadline_s):
        # Atende comandos antes de esperar bytes novos (timeout de 10 ms).
        yield None
        data = connection.read(min(connection.in_waiting or 1, 4096))
        if raw_log is not None:
            # Preservar também panic/backtrace, boot e bytes que não formam quadros.
            raw_log.write(data)
            raw_log.flush()
        for kind, payload in decoder.feed(data):
            parser = parsers.get(kind)
            event = parser(payload) if parser is not None else None
            if event is not None:
                yield event
