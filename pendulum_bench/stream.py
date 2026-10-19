"""Recepção da telemetria e registro em CSV."""

import csv
from contextlib import ExitStack
from dataclasses import astuple, replace
from queue import Empty, Full

from . import CSV_COLUMNS, StreamStats, TelemetrySample
from .diagnostics import EncoderDiagnostic
from .discovery import SCAN_RETRY_S, scan_ports
from .serial_io import open_serial, read_events
from .settings import SettingsReply


def put_latest(pending, item):
    try:
        pending.put_nowait(item)
    except Full:
        try:
            pending.get_nowait()
        except Empty:
            pass
        pending.put_nowait(item)


def read_serial(connection, pending, stop, csv_writer=None, commands=None, messages=None):
    """Concentra a leitura e a escrita da serial em uma thread."""
    stats = StreamStats()
    try:
        for event in read_events(connection, stop):
            if commands is not None:
                try:
                    command = commands.get_nowait()
                except Empty:
                    pass
                else:
                    if connection.write(command) != len(command):
                        raise OSError("O comando serial não foi enviado por completo")
            if isinstance(event, EncoderDiagnostic):
                if messages is not None:
                    messages.put(("diagnostic", event))
            elif isinstance(event, SettingsReply):
                if messages is not None:
                    messages.put(("reply", event))
            elif isinstance(event, TelemetrySample):
                stats.update(event)
                if csv_writer is not None:
                    csv_writer.writerow(astuple(event))
                put_latest(pending, (event, replace(stats)))
    except (OSError, ValueError) as error:
        put_latest(pending, error)


def status_text(sample, stats):
    pendulum_state = "OK" if sample.pendulum_valid else f"FALHA 0x{sample.pendulum_error:x}"
    motor_state = "OK" if sample.motor_valid else f"FALHA 0x{sample.motor_error:x}"
    return (
        f"Modo ativo: {sample.read_mode} | Haste: {sample.pendulum_angle_rad:.3f} rad, {pendulum_state}, "
        f"idade {sample.pendulum_age_ms:.1f} ms | "
        f"Motor: {sample.motor_angle_rad:.3f} rad, {motor_state}, idade {sample.motor_age_ms:.1f} ms\n"
        f"Quadros: {stats.received_frames} | Ausentes: {stats.missing_frames} | Reinícios: {stats.restarts} | "
        f"Períodos perdidos: haste {sample.pendulum_missed_periods}, motor {sample.motor_missed_periods}"
    )


def run_session(args, pending, commands, messages, selected_port, stop):
    """Busca a placa e recebe dados fora da thread da interface."""
    try:
        port = args.port
        while port is None and not stop.is_set():
            messages.put(("search", "Procurando o firmware nas portas USB..."))
            results = scan_ports(args.baud, stop=stop)
            if stop.is_set():
                return
            messages.put(("ports", results))
            compatible = [result for result in results if result.status == "firmware"]
            if len(compatible) == 1:
                port = compatible[0].device
            elif compatible:
                while not stop.is_set():
                    try:
                        device = selected_port.get(timeout=0.1)
                    except Empty:
                        continue
                    if device == "__rescan__":
                        break
                    if device in {result.device for result in compatible}:
                        port = device
                        break
            else:
                stop.wait(SCAN_RETRY_S)
        if stop.is_set():
            return
        with ExitStack() as stack:
            csv_writer = None
            if args.csv:
                output = stack.enter_context(args.csv.open("x", newline="", encoding="utf-8", buffering=1))
                csv_writer = csv.writer(output)
                csv_writer.writerow(CSV_COLUMNS)
            connection = stack.enter_context(open_serial(port, args.baud))
            messages.put(("connected", port))
            read_serial(connection, pending, stop, csv_writer, commands, messages)
    except (OSError, ValueError) as error:
        put_latest(pending, error)
