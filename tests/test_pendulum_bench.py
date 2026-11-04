"""Valida o protocolo e a leitura serial sem depender de uma placa conectada."""

from dataclasses import replace
import csv
import io
import math
from queue import Queue
import threading
import unittest

import serial

from pendulum_bench import CSV_COLUMNS, StreamStats
from pendulum_bench.stream import read_serial
from pendulum_bench.gui import curve_data
from serial_fixtures import parse_line, binary_sample, telemetry_frame


LINE = "T,1,1,1,11000,ANALOG,10500,1.000000,1,0,525,10000,2.000000,1,0,1050,0,0"


class ProtocolTests(unittest.TestCase):
    def test_angles_timestamps_and_units(self):
        sample = parse_line(LINE + "\r\n")
        self.assertEqual(sample.pendulum_angle_rad, 1.0)
        self.assertEqual(sample.motor_angle_rad, 2.0)
        self.assertEqual(sample.pendulum_age_ms, 0.5)
        self.assertEqual(sample.motor_age_ms, 1.0)
        self.assertEqual(sample.pendulum_voltage_mv, 525)

    def test_logs_unknown_versions_and_incomplete_lines(self):
        for line in ("", "I (42) MAIN: iniciando", LINE[:20], LINE.replace("T,1,", "T,2,", 1)):
            with self.subTest(line=line):
                self.assertIsNone(parse_line(line))

    def test_invalid_fields(self):
        for index, value in (
            (2, "-1"),
            (3, "4294967296"),
            (5, "PWM"),
            (6, "12000"),
            (7, "nan"),
            (7, "inf"),
            (7, "6.4"),
            (8, "2"),
            (9, "259"),
            (16, "-1"),
        ):
            fields = LINE.split(",")
            fields[index] = value
            with self.subTest(index=index, value=value):
                self.assertIsNone(parse_line(",".join(fields)))

    def test_invalid_sensor_still_produces_a_frame(self):
        fields = LINE.split(",")
        fields[5] = "I2C"
        fields[7:11] = ["0.000000", "0", "264", "-1"]
        fields[15] = "-1"
        sample = parse_line(",".join(fields))
        self.assertIsNotNone(sample)
        self.assertFalse(sample.pendulum_valid)
        self.assertEqual(sample.pendulum_error, 264)
        self.assertTrue(sample.motor_valid)

    def test_gaps_repeats_and_restarts(self):
        first = parse_line(LINE)
        stats = StreamStats()
        stats.update(first)
        stats.update(replace(first, sequence=4, time_us=20000))
        self.assertEqual(stats.missing_frames, 2)
        stats.update(replace(first, sequence=4, time_us=20000))
        self.assertEqual(stats.missing_frames, 2)
        self.assertTrue(stats.update(first))
        self.assertEqual(stats.restarts, 1)
        self.assertEqual(stats.missing_frames, 2)

    def test_sequence_rollover(self):
        first = parse_line(LINE)
        stats = StreamStats()
        stats.update(replace(first, sequence=0xFFFFFFFF))
        stats.update(replace(first, sequence=1, time_us=20000))
        self.assertEqual(stats.missing_frames, 1)
        self.assertEqual(stats.restarts, 0)


class SerialTests(unittest.TestCase):
    def setUp(self):
        self.connection = serial.serial_for_url("loop://", timeout=0.05)
        self.pending = Queue(maxsize=2)
        self.stop = threading.Event()
        self.output = io.StringIO()
        writer = csv.writer(self.output)
        writer.writerow(CSV_COLUMNS)
        self.worker = threading.Thread(target=read_serial, args=(self.connection, self.pending, self.stop, writer))
        self.worker.start()

    def tearDown(self):
        self.stop.set()
        self.worker.join(timeout=2)
        self.connection.close()
        self.assertFalse(self.worker.is_alive())

    def test_fragments_boot_logs_and_csv(self):
        frame = telemetry_frame(LINE)
        self.connection.write(b"I (100) MAIN: iniciando\n" + frame[:19])
        self.connection.write(frame[19:])
        sample, stats = self.pending.get(timeout=2)
        self.assertEqual(sample, binary_sample(parse_line(LINE)))
        self.assertEqual(stats.received_frames, 1)
        rows = list(csv.DictReader(io.StringIO(self.output.getvalue())))
        self.assertEqual(rows[0]["motor_angle_rad"], "2.0")
        self.assertEqual(rows[0]["pendulum_valid"], "True")

    def test_slow_plot_keeps_csv_frames(self):
        for sequence in range(1, 9):
            fields = LINE.split(",")
            fields[2] = str(sequence)
            self.connection.write(telemetry_frame(",".join(fields)))
        self.connection.write(b"I (200) MAIN: fim\n")
        # O último quadro indica que todos já foram processados, sem esperar por sleep.
        while True:
            sample, stats = self.pending.get(timeout=2)
            if sample.sequence == 8:
                break
        rows = list(csv.DictReader(io.StringIO(self.output.getvalue())))
        self.assertEqual(len(rows), 8)
        self.assertEqual(stats.missing_frames, 0)
        self.assertEqual(stats.received_frames, 8)

    def test_serial_failure_reaches_consumer(self):
        self.connection.close()
        error = self.pending.get(timeout=2)
        self.assertIsInstance(error, OSError)


class PlotTests(unittest.TestCase):
    def test_wrap_invalid_samples_and_repeated_timestamps(self):
        first = parse_line(LINE)
        points = [
            replace(first, pendulum_angle_rad=6.2),
            replace(first, sequence=2, time_us=12000),
            replace(first, sequence=3, time_us=20000, pendulum_time_us=19500, pendulum_angle_rad=0.1),
            replace(first, sequence=4, time_us=30000, pendulum_time_us=29500, pendulum_valid=False, pendulum_error=264),
        ]
        times, angles = curve_data(points, "pendulum")
        self.assertEqual(angles[0], 6.2)
        self.assertTrue(math.isnan(angles[1]))
        self.assertEqual(angles[2], 0.1)
        self.assertTrue(math.isnan(angles[3]))
        self.assertEqual(len(times), 4)


if __name__ == "__main__":
    unittest.main()
