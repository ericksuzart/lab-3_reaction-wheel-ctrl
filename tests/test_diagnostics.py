"""Distingue falha de comunicação, configuração de OUT e estado do ímã."""

import csv
import io
from queue import Queue
import threading
import unittest

import serial

from pendulum_bench.diagnostics import diagnostic_summary, diagnostic_text, magnet_warning
from serial_fixtures import read_serial
from serial_fixtures import parse_diagnostic, diagnostic_frame


LINE = "D,1,MOTOR,10000,I2C,CONFIG_READ,259,-1,-1"


class DiagnosticTests(unittest.TestCase):
    def test_communication_failure_does_not_claim_output_mode_or_magnet_fault(self):
        result = parse_diagnostic(LINE + "\r\n")
        text = diagnostic_text(result)
        self.assertIn("Falha ao ler CONF por I2C", text)
        self.assertIn("OUT não usado na leitura I2C", text)
        self.assertIn("STATUS não lido", text)

    def test_magnet_states_are_distinguished_from_bus_failure(self):
        for status, message in (
            (0, "Ímã não detectado"),
            (48, "Ímã fraco"),
            (51, "Ímã fraco"),
            (40, "Ímã forte demais"),
        ):
            with self.subTest(status=status):
                stage, error = ("OK", 0) if status & 0x20 else ("MAGNET", 264)
                result = parse_diagnostic(f"D,1,PENDULUM,10000,I2C,{stage},{error},0,{status}")
                self.assertIn(message.lower(), diagnostic_text(result).lower())
                self.assertIn("OUT FULL (esperado REDUCED)", diagnostic_text(result))
                if error == 0:
                    self.assertIn("aviso", diagnostic_text(result))
                    self.assertIn("aviso", diagnostic_summary(result))

    def test_warning_requires_magnet_detection_and_does_not_claim_transport_failure(self):
        for status in (-1, 0, 0x10, 0x08, 0x20, 0x67):
            self.assertEqual(magnet_warning(status), "")
        self.assertEqual(magnet_warning(0x38), "Campo magnético fora da faixa")
        result = parse_diagnostic("D,1,PENDULUM,10000,I2C,OK,0,0,51")
        self.assertIn("aviso", diagnostic_text(result))
        self.assertNotIn("erro", diagnostic_text(result))

    def test_full_is_observed_when_the_reduced_write_fails(self):
        result = parse_diagnostic("D,1,MOTOR,10000,ANALOG,CONFIG_WRITE,259,207,-1")
        text = diagnostic_text(result)
        self.assertIn("Falha ao configurar", text)
        self.assertIn("OUT FULL (esperado REDUCED)", text)
        result = parse_diagnostic("D,1,MOTOR,10000,ANALOG,OK,0,223,-1")
        self.assertIn("OUT REDUCED (esperado REDUCED)", diagnostic_text(result))
        result = parse_diagnostic("D,1,PENDULUM,10000,ANALOG,OK,0,16,-1")
        self.assertIn("OUT REDUCED (esperado REDUCED)", diagnostic_text(result))
        result = parse_diagnostic("D,1,MOTOR,10000,I2C,OK,0,16,103")
        self.assertIn("Aquisição válida", diagnostic_text(result))
        self.assertIn("STATUS=0x67", diagnostic_text(result))

    def test_invalid_frames_are_rejected(self):
        for index, value in (
            (0, "T"),
            (1, "2"),
            (2, "OTHER"),
            (3, "-1"),
            (3, "9" * 5000),
            (4, "PWM"),
            (5, "OTHER"),
            (6, "0"),
            (6, "bad"),
            (7, "256"),
            (8, "-2"),
        ):
            fields = LINE.split(",")
            fields[index] = value
            with self.subTest(index=index, value=value):
                self.assertIsNone(parse_diagnostic(",".join(fields)))
        self.assertIsNone(parse_diagnostic(LINE + ",extra"))
        self.assertIsNone(parse_diagnostic(LINE.rsplit(",", 1)[0]))

    def test_adc_range_and_saturation_are_distinguished(self):
        for stage, message in (("ADC_RANGE", "fora da faixa calibrada"),
                               ("ADC_SATURATED", "ADC saturado")):
            result = parse_diagnostic(f"D,1,MOTOR,10000,ANALOG,{stage},264,16,32")
            self.assertIsNotNone(result)
            self.assertIn(message, diagnostic_text(result))

    def test_fragmented_diagnostics_reach_gui_without_being_recorded_as_angles(self):
        connection = serial.serial_for_url("loop://", timeout=0.02)
        stop = threading.Event()
        pending, messages = Queue(), Queue()
        output = io.StringIO()
        worker = threading.Thread(
            target=read_serial, args=(connection, pending, stop, csv.writer(output), None, messages)
        )
        worker.start()
        try:
            frame = diagnostic_frame(LINE)
            connection.write(frame[:20])
            connection.write(frame[20:])
            self.assertEqual(messages.get(timeout=2), ("diagnostic", parse_diagnostic(LINE)))
            self.assertTrue(pending.empty())
            self.assertEqual(output.getvalue(), "")
        finally:
            stop.set()
            worker.join(timeout=2)
            connection.close()
        self.assertFalse(worker.is_alive())


if __name__ == "__main__":
    unittest.main()
