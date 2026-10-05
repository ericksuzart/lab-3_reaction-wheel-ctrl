"""Abertura da serial e leitura de quadros, compartilhadas com a descoberta."""

import time

import serial

from . import parse_line
from .diagnostics import parse_diagnostic
from .settings import parse_settings_reply


def open_serial(port: str, baud: int):
    connection = serial.serial_for_url(port, baudrate=baud, timeout=0.1, write_timeout=0.5, do_not_open=True)
    # Liberar os sinais antes de abrir reduz resets durante a descoberta e a conexão.
    connection.dtr = False
    connection.rts = False
    connection.open()
    return connection


def read_events(connection, stop, deadline_s=None):
    buffer = bytearray()
    while not stop.is_set() and (deadline_s is None or time.monotonic() < deadline_s):
        buffer.extend(connection.read(min(connection.in_waiting or 1, 4096)))
        while b"\n" in buffer:
            line, _, remaining = buffer.partition(b"\n")
            buffer = bytearray(remaining)
            decoded = line.decode("ascii", errors="replace")
            event = parse_line(decoded) or parse_settings_reply(decoded) or parse_diagnostic(decoded)
            if event is not None:
                yield event
        if len(buffer) > 4096:
            buffer.clear()
        # Permite enviar comandos mesmo se o dispositivo parar de transmitir.
        yield None
