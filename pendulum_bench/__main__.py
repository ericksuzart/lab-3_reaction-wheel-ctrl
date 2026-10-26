"""Acompanha os encoders em tempo real e registra os quadros recebidos em CSV."""

import argparse
from contextlib import ExitStack
import csv
import math
from pathlib import Path
from queue import Empty, Queue
import sys
import threading
import time

from . import CSV_COLUMNS
from .discovery import SCAN_RETRY_S, scan_ports
from .gui_process import run_gui
from .serial_io import open_serial
from .protocol import DEFAULT_BAUD
from .stream import read_serial, status_text


def watch_text(pending: Queue):
    last_output = 0.0
    waiting_since = time.monotonic()
    while True:
        try:
            item = pending.get(timeout=0.2)
        except Empty:
            if time.monotonic() - waiting_since > 2:
                print("Aguardando telemetria válida...", file=sys.stderr)
                waiting_since = time.monotonic()
            continue
        if isinstance(item, Exception):
            raise item
        sample, stats = item
        waiting_since = time.monotonic()
        if waiting_since - last_output >= 0.5:
            print(status_text(sample, stats).replace("\n", " | "), flush=True)
            last_output = waiting_since


def print_ports(results):
    labels = {
        "firmware": "Firmware do pêndulo detectado",
        "empty": "Sem telemetria compatível",
        "busy": "Ocupada ou indisponível",
    }
    for result in results:
        print(f"{result.device}: {result.description} — {labels[result.status]}", flush=True)
    if not results:
        print("Nenhuma porta serial USB encontrada.", flush=True)


def select_port(results):
    for index, result in enumerate(results, start=1):
        print(f"{index}: {result.device} — {result.description}")
    while True:
        try:
            choice = int(input("Selecione a placa pelo número: "))
        except ValueError:
            continue
        except EOFError:
            raise ValueError("Não foi possível selecionar uma placa neste terminal") from None
        if 1 <= choice <= len(results):
            return results[choice - 1].device


def discover_port(baud: int):
    while True:
        print("Procurando o firmware do pêndulo nas portas USB...", flush=True)
        results = scan_ports(baud)
        print_ports(results)
        compatible = [result for result in results if result.status == "firmware"]
        if len(compatible) == 1:
            return compatible[0].device
        if compatible:
            return select_port(compatible)
        print(
            "Conecte a placa com a telemetria habilitada e feche outros monitores seriais. "
            f"Nova busca automática em {SCAN_RETRY_S:g} s.",
            flush=True,
        )
        time.sleep(SCAN_RETRY_S)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="Usar uma porta específica; por padrão, detectar o firmware nas portas USB")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"Velocidade serial (padrão: {DEFAULT_BAUD})")
    parser.add_argument("--window", type=float, default=10, help="Janela inicial do gráfico em segundos (até 300)")
    parser.add_argument("--csv", type=Path, help="Gravar os quadros em um novo arquivo CSV")
    parser.add_argument(
        "--raw-log", type=Path, help="Gravar toda a serial recebida, incluindo boot e mensagens de falha"
    )
    parser.add_argument("--no-plot", action="store_true", help="Acompanhar pelo terminal, sem janela gráfica")
    parser.add_argument(
        "--list-ports", action="store_true", help="Verificar as portas USB e listar quais têm o firmware"
    )
    args = parser.parse_args(argv)
    if args.baud <= 0 or not math.isfinite(args.window) or not 0 < args.window <= 300:
        parser.error("--baud deve ser positivo; --window deve estar entre 0 e 300 s")
    try:
        if args.list_ports:
            print_ports(scan_ports(args.baud))
            return
        if not args.no_plot:
            print("Inicializando a interface gráfica...", flush=True)
            run_gui(args)
            return
        port = args.port or discover_port(args.baud)
        print(f"Conectando a {port}...", flush=True)
        pending = Queue(maxsize=256)
        stop = threading.Event()
        with ExitStack() as stack:
            csv_writer = None
            if args.csv:
                output = stack.enter_context(args.csv.open("x", newline="", encoding="utf-8", buffering=1))
                csv_writer = csv.writer(output)
                csv_writer.writerow(CSV_COLUMNS)
            raw_log = stack.enter_context(args.raw_log.open("xb")) if args.raw_log else None
            connection = stack.enter_context(open_serial(port, args.baud))
            worker = threading.Thread(target=read_serial, args=(connection, pending, stop, csv_writer),
                                      kwargs={"raw_log": raw_log}, daemon=True)
            worker.start()
            try:
                watch_text(pending)
            finally:
                stop.set()
                connection.close()
                worker.join(timeout=0.3)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"Falha na bancada: {error}\n")


if __name__ == "__main__":
    main()
