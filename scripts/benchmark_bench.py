"""Benchmark reproduzível da recepção serial e da montagem das curvas.

Use sempre o mesmo roteiro antes e depois de uma alteração. O script mede apenas
processamento local: a conexão é sintética e nenhuma porta serial é aberta.

Exemplo:
    python -m scripts.benchmark_bench --frames 20000 --curve-points 20000
"""

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import statistics
import sys
import tempfile
import time

from pendulum_bench import TelemetrySample
from pendulum_bench.protocol import MSG_TELEMETRY, TELEMETRY, frame_message
from pendulum_bench.session import BenchSession
from pendulum_bench.plot_data import curve_data as plot_curve_data
from pendulum_bench.plot_data import curves_data as plot_curves_data


BASE_SAMPLE = TelemetrySample(
    sequence=1,
    sample_sequence=1,
    time_us=10000,
    read_mode="ANALOG",
    pendulum_time_us=9800,
    pendulum_angle_rad=1.0,
    pendulum_valid=True,
    pendulum_error=0,
    pendulum_voltage_mv=525,
    motor_time_us=9900,
    motor_angle_rad=2.0,
    motor_valid=True,
    motor_error=0,
    motor_voltage_mv=1050,
    pendulum_missed_periods=0,
    motor_missed_periods=0,
    pendulum_raw_angle_rad=1.0,
    motor_raw_angle_rad=2.0,
)


def make_frame(sequence, time_us, mode=0):
    """Um quadro telemétrico válido, sem depender de fixtures de teste."""
    angle = (sequence % 1000) / 1000 * math.tau
    raw_angle = (angle + 0.01) % math.tau
    i2c_time = time_us - 50
    return frame_message(
        MSG_TELEMETRY,
        TELEMETRY.pack(
            sequence,
            sequence,
            time_us,
            mode,
            time_us - 200,
            round(angle * 1e6),
            round(raw_angle * 1e6),
            0,
            525,
            i2c_time,
            round(angle * 1e6),
            0,
            0x20,
            time_us - 100,
            round((angle + 0.5) % math.tau * 1e6),
            round((raw_angle + 0.5) % math.tau * 1e6),
            0,
            1050,
            i2c_time,
            round((angle + 0.5) % math.tau * 1e6),
            0,
            0x20,
            0,
            0,
        ),
    )


class SyntheticConnection:
    """Entrega um quadro por leitura e ignora a escrita do heartbeat."""

    def __init__(self, frames):
        self.frames = frames
        self.index = 0
        self.written = 0
        self.is_open = True
        self.in_waiting = 1

    def read(self, _size):
        if self.index >= len(self.frames):
            return b""
        data = self.frames[self.index]
        self.index += 1
        self.in_waiting = 1
        return data

    def write(self, data):
        self.written += len(data)
        return len(data)

    def close(self):
        self.is_open = False


def _read_serial_once(frames, csv_path):
    connection = SyntheticConnection(frames)
    session = BenchSession(port="sintetica", csv_path=csv_path,
                           sample_queue_size=len(frames) + 16,
                           open_connection=lambda *_args: connection,
                           scan=lambda *_args, **_kwargs: [])
    started_s = time.perf_counter()
    session.start()
    try:
        while time.perf_counter() - started_s < 60:
            state = session.poll()
            if state.link_error:
                raise RuntimeError(state.link_error)
            if state.stats.received_frames >= len(frames):
                if state.stats.missing_frames or state.dropped_samples:
                    raise RuntimeError("a recepção sintética perdeu amostras")
                return time.perf_counter() - started_s
            time.sleep(.001)
        raise RuntimeError("a recepção sintética não terminou")
    finally:
        session.close()


def bench_read_serial(frames_count, iterations):
    frames = [make_frame(index + 1, 10000 + index * 5000) for index in range(frames_count)]
    results = {"frames": frames_count, "iterations": iterations,
               "implementation": "BenchSession", "csv_target": "temporary_file",
               "no_csv": [], "csv": []}
    with tempfile.TemporaryDirectory(prefix="bench-metrics-") as directory:
        for iteration in range(iterations):
            results["no_csv"].append(_read_serial_once(frames, None))
            results["csv"].append(_read_serial_once(frames, Path(directory) / f"capture_{iteration}.csv"))
    for variant in ("no_csv", "csv"):
        times = results[variant]
        results[variant] = {
            "times_s": times,
            "best_s": min(times),
            "median_s": statistics.median(times),
            "best_frames_s": frames_count / min(times),
            "median_frames_s": frames_count / statistics.median(times),
        }
    return results


def make_history(points):
    history = []
    for index in range(points):
        time_us = 10000 + index * 5000
        mode = "I2C" if (index // 1000) % 2 else "ANALOG"
        valid = index % 500 != 0
        angle = (index % 1000) / 1000 * math.tau
        i2c_valid = index % 7 != 0
        history.append(replace(
            BASE_SAMPLE,
            sequence=index + 1,
            sample_sequence=index + 1,
            time_us=time_us,
            read_mode=mode,
            pendulum_time_us=time_us - 200,
            pendulum_angle_rad=angle,
            pendulum_valid=valid,
            pendulum_error=0 if valid else 264,
            pendulum_raw_angle_rad=(angle + 0.02) % math.tau,
            motor_time_us=time_us - 100,
            motor_angle_rad=(angle + 0.5) % math.tau,
            motor_valid=valid,
            motor_error=0 if valid else 264,
            motor_raw_angle_rad=(angle + 0.52) % math.tau,
            pendulum_i2c_time_us=time_us - 50 if index % 3 else 0,
            pendulum_i2c_angle_rad=(angle + 0.05) % math.tau,
            pendulum_i2c_valid=i2c_valid,
            pendulum_i2c_error=0 if i2c_valid else 0x108,
            pendulum_i2c_magnet_status=0x20 if i2c_valid else -1,
            motor_i2c_time_us=time_us - 40 if index % 3 else 0,
            motor_i2c_angle_rad=(angle + 0.55) % math.tau,
            motor_i2c_valid=i2c_valid,
            motor_i2c_error=0 if i2c_valid else 0x108,
            motor_i2c_magnet_status=0x20 if i2c_valid else -1,
        ))
    return history


def _timed(function, iterations):
    times = []
    for _ in range(iterations):
        started_s = time.perf_counter()
        result = function()
        times.append(time.perf_counter() - started_s)
        if result is None:
            raise RuntimeError("a montagem das curvas não retornou dados")
    return times


def bench_curves(points, iterations):
    history = make_history(points)
    single = plot_curve_data
    names = ("pendulum", "motor")
    sources = ("filtered", "raw", "i2c")

    def six_individual():
        for name in names:
            for source in sources:
                single(history, name, source)
        return True

    def six_combined():
        return plot_curves_data(history, names, sources)

    def two_visible():
        return plot_curves_data(history, names, ("filtered",))

    results = {
        "points": points,
        "iterations": iterations,
        "implementation": "plot_data",
        "production_function": f"{single.__module__}.{single.__name__}",
        "six_individual": _timed(six_individual, iterations),
        "six_combined": _timed(six_combined, iterations),
        "two_visible": _timed(two_visible, iterations),
    }
    for key in ("six_individual", "six_combined", "two_visible"):
        results[key] = {
            "times_s": results[key],
            "best_ms": min(results[key]) * 1000,
            "median_ms": statistics.median(results[key]) * 1000,
        }
    return results


def run_benchmark(frames=20000, points=20000, iterations=3):
    return {
        "read_serial": bench_read_serial(frames, iterations),
        "curves": bench_curves(points, iterations),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=20000, help="Quadros sintéticos por execução serial")
    parser.add_argument("--curve-points", type=int, default=20000, help="Pontos do histórico das curvas")
    parser.add_argument("--iterations", type=int, default=3, help="Repetições de cada medição")
    parser.add_argument("--json", type=Path, help="Também gravar o resultado em JSON")
    args = parser.parse_args(argv)
    if args.frames < 1 or args.curve_points < 1 or args.iterations < 1:
        parser.error("os tamanhos e as iterações devem ser positivos")
    result = run_benchmark(args.frames, args.curve_points, args.iterations)
    text = json.dumps(result, indent=2, ensure_ascii=False)
    print(text)
    if args.json:
        args.json.write_text(text + "\n", encoding="utf-8")
    serial = result["read_serial"]
    print(
        f"read_serial: sem CSV {serial['no_csv']['best_frames_s']:.1f} quadros/s; "
        f"com CSV {serial['csv']['best_frames_s']:.1f} quadros/s",
        file=sys.stderr,
    )
    curves = result["curves"]
    print(
        f"curvas ({curves['implementation']}, {curves['points']} pontos): "
        f"6 individuais {curves['six_individual']['best_ms']:.1f} ms; "
        f"6 combinadas {curves['six_combined']['best_ms']:.1f} ms; "
        f"2 visíveis {curves['two_visible']['best_ms']:.1f} ms",
        file=sys.stderr,
    )
    return result


if __name__ == "__main__":
    main()
