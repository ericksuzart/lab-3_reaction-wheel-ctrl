"""Ponto de entrada da bancada: encontra a placa, abre a GUI e registra o CSV.

Sem display ou com --no-plot, acompanha os encoders pelo terminal. A descoberta
USB é a mesma usada pela sessão; --port e --list-ports encurtam o caminho.
"""

import argparse
import math
from pathlib import Path
from queue import Empty, Queue
import sys
import threading
import time

from .agent_bridge import DEFAULT_AGENT_PORT
from .discovery import CHOOSE, CONNECT, SCAN_RETRY_S, scan_decision, scan_ports
from .gui_process import run_gui
from .protocol import DEFAULT_BAUD
from .serial_io import open_serial
from .session import BenchSession
from .stream import put_latest, status_text


def watch_text(pending: Queue):
    """Consumidor de terminal; a sessão continua sendo a origem dos dados."""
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


def _feed_text(session: BenchSession, pending: Queue, stop: threading.Event):
    last_sample = None
    while not stop.is_set():
        state = session.poll()
        if state.link_error is not None:
            put_latest(pending, RuntimeError(state.link_error))
            return
        if state.latest_sample is not None and state.latest_sample is not last_sample:
            last_sample = state.latest_sample
            put_latest(pending, (last_sample, state.stats))
        stop.wait(0.02)


def watch_session(session: BenchSession):
    pending = Queue(maxsize=16)
    stop = threading.Event()
    feeder = threading.Thread(target=_feed_text, args=(session, pending, stop), daemon=True)
    feeder.start()
    try:
        watch_text(pending)
    finally:
        stop.set()
        feeder.join(timeout=0.5)


def wait_connected(session: BenchSession, timeout_s: float = 5.0):
    deadline_s = time.monotonic() + timeout_s
    while time.monotonic() < deadline_s:
        state = session.poll()
        if state.connection == "connected":
            return
        if state.link_error is not None:
            raise RuntimeError(state.link_error)
        time.sleep(0.01)
    raise RuntimeError("Tempo esgotado ao abrir a conexão serial")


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
        decision, compatible = scan_decision(results)
        if decision == CONNECT:
            return compatible[0].device
        if decision == CHOOSE:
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
    parser.add_argument(
        "--agent-port", type=int, default=DEFAULT_AGENT_PORT,
        help=f"Porta local da ponte do agente (padrão: {DEFAULT_AGENT_PORT})",
    )
    parser.add_argument("--no-agent", action="store_true", help="Não abrir a ponte local do agente")
    args = parser.parse_args(argv)
    if args.baud <= 0 or not math.isfinite(args.window) or not 0 < args.window <= 300:
        parser.error("--baud deve ser positivo; --window deve estar entre 0 e 300 s")
    if not 1 <= args.agent_port <= 65535:
        parser.error("--agent-port deve estar entre 1 e 65535")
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
        session = BenchSession(port=port, baud=args.baud, csv_path=args.csv,
                               raw_log_path=args.raw_log, open_connection=open_serial)
        try:
            session.start()
            wait_connected(session)
            watch_session(session)
        finally:
            session.close()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"Falha na bancada: {error}\n")


if __name__ == "__main__":
    main()
