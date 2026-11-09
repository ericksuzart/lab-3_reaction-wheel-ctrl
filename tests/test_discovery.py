"""Verifica a identificação do firmware e a conexão sem informar uma porta."""

from contextlib import redirect_stdout
import io
from itertools import count
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import serial

from pendulum_bench.__main__ import discover_port, main, select_port
from pendulum_bench.discovery import (CHOOSE, CONNECT, RETRY, PortResult, list_candidate_ports,
                                      probe_port, scan_decision, scan_ports)
from pendulum_bench.serial_io import open_serial
from serial_fixtures import parse_line, settings_values, binary_sample, telemetry_frame, settings_frame
from pendulum_bench.settings import BenchSettings
from dataclasses import replace


LINE = b"T,1,1,1,11000,ANALOG,10500,1.000000,1,0,525,10000,2.000000,1,0,1050,0,0\n"


class ProbeConnection:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.closed = False

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, size):
        return self.chunks.pop(0) if self.chunks else b""

    def write(self, data):
        raise AssertionError("A descoberta não deve transmitir comandos")

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.closed = True


class DiscoveryTests(unittest.TestCase):
    def test_disabled_telemetry_is_discovered_by_fragmented_settings_announcement(self):
        settings = replace(BenchSettings(), telemetry_enabled=0)
        announcement = settings_frame(f"S,6,CONFIG,{settings_values(settings)}")
        connection = ProbeConnection([announcement[:31], announcement[31:]])
        with (
            patch("pendulum_bench.discovery.open_serial", return_value=connection),
            patch("pendulum_bench.serial_io.time.monotonic", side_effect=count(step=0.1)),
        ):
            self.assertTrue(probe_port("/dev/ttyUSB0", 115200, timeout_s=1))
        self.assertTrue(connection.closed)

    def test_malformed_settings_announcement_does_not_identify_firmware(self):
        values = settings_values(BenchSettings())
        connection = ProbeConnection([f"S,1,CONFIG,{values}\nS,6,CONFIG,{values},extra\n".encode()])
        with (
            patch("pendulum_bench.discovery.open_serial", return_value=connection),
            patch("pendulum_bench.serial_io.time.monotonic", side_effect=count(step=0.1)),
        ):
            self.assertFalse(probe_port("/dev/ttyUSB0", 115200, timeout_s=1))

    def test_filters_native_and_bluetooth_ports(self):
        ports = [
            SimpleNamespace(device="/dev/ttyS0", description="n/a", vid=None),
            SimpleNamespace(device="COM8", description="Bluetooth Serial", vid=None),
            SimpleNamespace(device="/dev/ttyUSB1", description="USB serial", vid=0x1A86),
            SimpleNamespace(device="/dev/ttyACM0", description="ESP32", vid=None),
            SimpleNamespace(device="/dev/cu.usbmodem123", description="USB", vid=None),
            SimpleNamespace(device="COM4", description="USB serial", vid=None),
        ]
        with patch("pendulum_bench.discovery.list_ports.comports", return_value=ports):
            found = [device for device, _ in list_candidate_ports()]
        self.assertEqual(found, sorted(["/dev/ttyUSB1", "/dev/ttyACM0", "/dev/cu.usbmodem123", "COM4"]))

    def test_probe_requires_a_complete_frame_and_closes_connection(self):
        connection = ProbeConnection(
            [
                b"boot:0x13 (SPI_FAST_FLASH_BOOT)\n",
                telemetry_frame(LINE.decode())[:25],
                telemetry_frame(LINE.decode())[25:],
            ]
        )
        with (
            patch("pendulum_bench.discovery.open_serial", return_value=connection),
            patch("pendulum_bench.serial_io.time.monotonic", side_effect=count(step=0.1)),
        ):
            self.assertTrue(probe_port("/dev/ttyUSB0", 115200, timeout_s=1))
        self.assertTrue(connection.closed)

    def test_probe_rejects_boot_logs_wrong_version_and_invalid_frames(self):
        connection = ProbeConnection(
            [
                b"Bin version(Wroom32):1.1.2\n",
                LINE.replace(b"T,1,", b"T,2,", 1),
                LINE.replace(b"1.000000", b"nan"),
                LINE[:25],
            ]
        )
        with (
            patch("pendulum_bench.discovery.open_serial", return_value=connection),
            patch("pendulum_bench.serial_io.time.monotonic", side_effect=count(step=0.1)),
        ):
            self.assertFalse(probe_port("/dev/ttyUSB0", 115200, timeout_s=1))
        self.assertTrue(connection.closed)

    def test_busy_port_does_not_stop_other_probes(self):
        candidates = [("COM1", "Busy"), ("COM2", "Other firmware"), ("COM3", "Pendulum")]
        with (
            patch("pendulum_bench.discovery.list_candidate_ports", return_value=candidates),
            patch("pendulum_bench.discovery.probe_port", side_effect=[serial.SerialException("busy"), False, True]),
        ):
            results = scan_ports()
        self.assertEqual([result.status for result in results], ["busy", "empty", "firmware"])

    def test_serial_releases_modem_signals_before_opening(self):
        observed = []
        connection = SimpleNamespace(dtr=True, rts=True, open=lambda: observed.append((connection.dtr, connection.rts)))
        with patch("pendulum_bench.serial_io.serial.serial_for_url", return_value=connection) as factory:
            self.assertIs(open_serial("COM3", 115200), connection)
        self.assertEqual(observed, [(False, False)])
        self.assertTrue(factory.call_args.kwargs["do_not_open"])

    def test_waits_for_plugged_board_and_selects_only_compatible_firmware(self):
        found = [PortResult("COM2", "Other device", "empty"), PortResult("COM3", "ESP32", "firmware")]
        with (
            patch("pendulum_bench.__main__.scan_ports", side_effect=[[], found]),
            patch("pendulum_bench.__main__.time.sleep") as pause,
            redirect_stdout(io.StringIO()) as output,
        ):
            self.assertEqual(discover_port(115200), "COM3")
        self.assertEqual(pause.call_count, 1)
        self.assertIn("Firmware do pêndulo detectado", output.getvalue())

    def test_multiple_boards_require_selection_and_exclude_unknown_devices(self):
        matching = [PortResult("COM3", "First", "firmware"), PortResult("COM4", "Second", "firmware")]
        with (
            patch("pendulum_bench.__main__.scan_ports", return_value=[*matching, PortResult("COM5", "Other", "empty")]),
            patch("pendulum_bench.__main__.select_port", return_value="COM4") as picker,
            redirect_stdout(io.StringIO()),
        ):
            self.assertEqual(discover_port(115200), "COM4")
        picker.assert_called_once_with(tuple(matching))

    def test_text_selection_uses_a_number_without_typing_port_name(self):
        matching = [PortResult("COM3", "First", "firmware"), PortResult("COM4", "Second", "firmware")]
        with patch("builtins.input", side_effect=["invalid", "0", "2"]), redirect_stdout(io.StringIO()):
            self.assertEqual(select_port(matching), "COM4")


class ScanDecisionTests(unittest.TestCase):
    def test_single_firmware_connects(self):
        firmware = PortResult("COM3", "ESP32", "firmware")
        decision, compatible = scan_decision([PortResult("COM2", "Other", "empty"), firmware])
        self.assertEqual(decision, CONNECT)
        self.assertEqual(compatible, (firmware,))

    def test_multiple_boards_require_selection(self):
        results = [PortResult("COM3", "First", "firmware"), PortResult("COM4", "Second", "firmware")]
        decision, compatible = scan_decision([*results, PortResult("COM5", "Other", "empty")])
        self.assertEqual(decision, CHOOSE)
        self.assertEqual(compatible, tuple(results))

    def test_no_firmware_retries_the_scan(self):
        decision, compatible = scan_decision([PortResult("COM2", "Other", "empty")])
        self.assertEqual(decision, RETRY)
        self.assertEqual(compatible, ())


class ScanStopTests(unittest.TestCase):
    def test_stop_is_forwarded_to_probe_and_breaks_scan(self):
        stop = threading.Event()
        candidates = [("COM1", "One"), ("COM2", "Two")]
        calls = []

        def fake_probe(device, baud, stop=None):
            calls.append((device, baud, stop))
            stop.set()
            return True

        with (
            patch("pendulum_bench.discovery.list_candidate_ports", return_value=candidates),
            patch("pendulum_bench.discovery.probe_port", side_effect=fake_probe),
        ):
            results = scan_ports(115200, stop=stop)
        self.assertEqual([result.device for result in results], ["COM1"])
        self.assertEqual(calls, [("COM1", 115200, stop)])

    def test_stop_before_scan_skips_probes(self):
        stop = threading.Event()
        stop.set()
        with (
            patch("pendulum_bench.discovery.list_candidate_ports", return_value=[("COM1", "One")]),
            patch("pendulum_bench.discovery.probe_port") as probe,
        ):
            results = scan_ports(stop=stop)
        self.assertEqual(results, [])
        probe.assert_not_called()


class CliDiscoveryTests(unittest.TestCase):
    def test_no_port_argument_discovers_and_reads_telemetry(self):
        found = [PortResult("COM3", "ESP32", "firmware")]
        connection = serial.serial_for_url("loop://", timeout=0.05)
        connection.write(telemetry_frame(LINE.decode()))

        def consume(pending):
            sample, stats = pending.get(timeout=2)
            self.assertEqual(sample, binary_sample(parse_line(LINE.decode())))
            self.assertEqual(stats.received_frames, 1)
            raise KeyboardInterrupt

        with (
            patch("pendulum_bench.__main__.scan_ports", return_value=found),
            patch("pendulum_bench.__main__.open_serial", return_value=connection) as opener,
            patch("pendulum_bench.__main__.watch_text", side_effect=consume),
            redirect_stdout(io.StringIO()),
        ):
            main(["--no-plot"])
        opener.assert_called_once_with("COM3", 921600)
        self.assertFalse(connection.is_open)

    def test_list_ports_checks_firmware_without_starting_reader(self):
        found = [PortResult("COM3", "ESP32", "firmware"), PortResult("COM4", "Other", "empty")]
        with (
            patch("pendulum_bench.__main__.scan_ports", return_value=found),
            patch("pendulum_bench.__main__.open_serial") as opener,
            redirect_stdout(io.StringIO()) as output,
        ):
            main(["--list-ports"])
        opener.assert_not_called()
        self.assertIn("Firmware do pêndulo detectado", output.getvalue())
        self.assertIn("Sem telemetria compatível", output.getvalue())

    def test_explicit_port_bypasses_discovery(self):
        connection = serial.serial_for_url("loop://", timeout=0.05)
        with (
            patch("pendulum_bench.__main__.scan_ports") as scanner,
            patch("pendulum_bench.__main__.open_serial", return_value=connection) as opener,
            patch("pendulum_bench.__main__.watch_text", side_effect=KeyboardInterrupt),
            redirect_stdout(io.StringIO()),
        ):
            main(["--port", "loop://", "--no-plot"])
        scanner.assert_not_called()
        opener.assert_called_once_with("loop://", 921600)
        self.assertFalse(connection.is_open)


if __name__ == "__main__":
    unittest.main()
