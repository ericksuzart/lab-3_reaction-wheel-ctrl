"""Abertura da serial e leitura de quadros, compartilhadas com a descoberta."""

import time

import serial

from . import parse_telemetry
from .diagnostics import parse_encoder_status
from .protocol import FrameDecoder, MSG_DIAGNOSTIC, MSG_SETTINGS, MSG_TELEMETRY
from .settings import parse_snapshot


def open_serial(port: str, baud: int):
    connection = serial.serial_for_url(port, baudrate=baud, timeout=0.01, write_timeout=0.1, do_not_open=True)
    # Liberar os sinais antes de abrir reduz resets durante a descoberta e a conexão.
    connection.dtr = False
    connection.rts = False
    connection.open()
    return connection


def read_events(connection, stop, deadline_s=None):
    decoder = FrameDecoder()
    parsers = {MSG_TELEMETRY: parse_telemetry, MSG_SETTINGS: parse_snapshot, MSG_DIAGNOSTIC: parse_encoder_status}
    while not stop.is_set() and (deadline_s is None or time.monotonic() < deadline_s):
        # Atende comandos antes de esperar bytes novos (timeout de 10 ms).
        yield None
        for kind, payload in decoder.feed(connection.read(min(connection.in_waiting or 1, 4096))):
            parser = parsers.get(kind)
            event = parser(payload) if parser is not None else None
            if event is not None:
                yield event
