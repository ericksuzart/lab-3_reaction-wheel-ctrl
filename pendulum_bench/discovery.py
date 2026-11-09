"""Procura dispositivos seriais USB e verifica a telemetria do pêndulo."""

from dataclasses import dataclass
import re
import threading
import time

from serial.tools import list_ports

from .telemetry import TelemetrySample
from .serial_io import open_serial, read_events
from .protocol import DEFAULT_BAUD
from .settings import SettingsReply


PROBE_WINDOW_S = 4.5
SCAN_RETRY_S = 4.0

CONNECT = "connect"
CHOOSE = "choose"
RETRY = "retry"


@dataclass(frozen=True)
class PortResult:
    device: str
    description: str
    status: str


def scan_decision(results):
    """Classifica uma varredura: conectar à única placa, escolher entre várias ou repetir."""
    compatible = tuple(result for result in results if result.status == "firmware")
    if len(compatible) == 1:
        return CONNECT, compatible
    return (CHOOSE if compatible else RETRY), compatible


def list_candidate_ports():
    candidates = []
    for port in list_ports.comports():
        description = port.description or "Dispositivo serial USB"
        usb_name = re.search(r"ttyUSB\d+|ttyACM\d+|usbserial|usbmodem", port.device)
        windows_name = re.fullmatch(r"COM\d+", port.device)
        if "bluetooth" not in description.lower() and (port.vid is not None or usb_name or windows_name):
            candidates.append((port.device, description))
    return sorted(candidates)


def probe_port(device: str, baud: int, timeout_s: float = PROBE_WINDOW_S, stop=None) -> bool:
    # O firmware transmite espontaneamente. Não enviar comandos a dispositivos desconhecidos.
    with open_serial(device, baud) as connection:
        deadline_s = time.monotonic() + timeout_s
        stop_event = stop if stop is not None else threading.Event()
        for event in read_events(connection, stop_event, deadline_s):
            if isinstance(event, TelemetrySample) or (isinstance(event, SettingsReply) and event.action == "STATUS"):
                return True
        return False


def scan_ports(baud: int = DEFAULT_BAUD, stop=None):
    results = []
    for device, description in list_candidate_ports():
        if stop is not None and stop.is_set():
            break
        try:
            status = "firmware" if probe_port(device, baud, stop=stop) else "empty"
        except (OSError, ValueError):
            status = "busy"
        results.append(PortResult(device, description, status))
    return results
