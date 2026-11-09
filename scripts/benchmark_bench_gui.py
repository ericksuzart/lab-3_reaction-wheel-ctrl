"""Mede a recepção com a GUI real e uma placa sintética, sem abrir serial.

Execute no Devcontainer com xvfb-run. As variantes usam a mesma sessão, os
mesmos quadros a 200 Hz e o mesmo desenho da bancada; a variante sem gêmeo
desativa apenas feed/update do painel no roteiro de medição.
"""

import argparse
import json
from pathlib import Path
import statistics
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import dearpygui.dearpygui as dpg

from pendulum_bench.gui import BenchWindow
from pendulum_bench.protocol import (
    COMMAND, FrameDecoder, MSG_COMMAND, MSG_SETTINGS, SNAPSHOT, frame_message,
)
from pendulum_bench.session import BenchSession
from pendulum_bench.settings import ACTIONS, BenchSettings, WIRE_SETTINGS_FIELDS
from scripts.benchmark_bench import make_frame


class SyntheticBoard:
    """Publica telemetria no relógio local e confirma apenas GET/DISABLE."""

    def __init__(self, frames, rate_hz):
        self.frames = frames
        self.rate_hz = rate_hz
        self.index = 0
        self.started_s = None
        self.sent_at = {}
        self.heartbeat_times = []
        self.commands = []
        self._buffer = bytearray()
        self._lock = threading.Lock()
        self.is_open = True

    @property
    def in_waiting(self):
        return max(1, len(self._buffer))

    def read(self, size):
        with self._lock:
            if self._buffer:
                result = bytes(self._buffer[:size])
                del self._buffer[:size]
                return result
        now_s = time.monotonic()
        if (self.started_s is not None and self.index < self.frames
                and now_s >= self.started_s + self.index / self.rate_hz):
            self.index += 1
            self.sent_at[self.index] = now_s
            return make_frame(self.index, 10000 + self.index * round(1e6 / self.rate_hz))
        time.sleep(.001)
        return b""

    def write(self, packet):
        for kind, payload in FrameDecoder().feed(packet):
            if kind != MSG_COMMAND:
                continue
            request_id, action_id = COMMAND.unpack(payload)
            action = ACTIONS[action_id]
            if action == "HEARTBEAT":
                self.heartbeat_times.append(time.monotonic())
                continue
            self.commands.append(action)
            if action not in ("GET", "DISABLE"):
                raise RuntimeError(f"O roteiro de medição não permite {action}")
            settings = BenchSettings()
            reply = frame_message(MSG_SETTINGS, SNAPSHOT.pack(
                request_id, action_id, 0, 0,
                *(getattr(settings, name) for name in WIRE_SETTINGS_FIELDS),
                *settings.motor_adc_correction_mv, *settings.pendulum_adc_correction_mv,
            ))
            with self._lock:
                self._buffer.extend(reply)
        return len(packet)

    def close(self):
        self.is_open = False


def percentile(values, fraction):
    if not values:
        return None
    return sorted(values)[min(len(values) - 1, int((len(values) - 1) * fraction))]


def run_once(duration_s, rate_hz, twin_enabled, capture_dir=None):
    frames = round(duration_s * rate_hz)
    board = SyntheticBoard(frames, rate_hz)
    session = BenchSession(port="sintetica", open_connection=lambda *_args: board,
                           scan=lambda *_args, **_kwargs: [])
    dpg.create_context()
    dpg.configure_app(manual_callback_management=True)
    dpg.create_viewport(width=1280, height=800, vsync=False)
    bench = BenchWindow(SimpleNamespace(window=10, csv=None), session=session)
    bench.build()
    dpg.setup_dearpygui()
    dpg.set_primary_window("bench", True)
    dpg.show_viewport()
    if not twin_enabled:
        bench.twin_panel.feed = lambda *_args: None
        bench.twin_panel.update = lambda *_args: None
        dpg.configure_item("twin_panel", show=False)
    durations_ms = []
    display_age_ms = []
    last_sequence = None
    session.start()
    try:
        deadline_s = time.monotonic() + 3
        while session.state.active_settings is None and time.monotonic() < deadline_s:
            bench.update()
            dpg.render_dearpygui_frame()
            time.sleep(.005)
        if session.state.active_settings is None:
            raise RuntimeError("A placa sintética não confirmou GET")
        board.started_s = time.monotonic()
        while time.monotonic() < board.started_s + duration_s + .15:
            started_s = time.monotonic()
            bench.update()
            dpg.render_dearpygui_frame()
            elapsed_s = time.monotonic() - started_s
            durations_ms.append(elapsed_s * 1000)
            latest = session.state.latest_sample
            if latest is not None and latest.sequence != last_sequence:
                display_age_ms.append((time.monotonic() - board.sent_at[latest.sequence]) * 1000)
                last_sequence = latest.sequence
            time.sleep(max(0, 1 / 60 - elapsed_s))
        state = session.poll()
        if capture_dir is not None:
            capture_dir.mkdir(parents=True, exist_ok=True)
            for width, height in ((1280, 800), (900, 650)):
                dpg.set_viewport_width(width)
                dpg.set_viewport_height(height)
                for _ in range(8):
                    bench.resize_layout()
                    dpg.render_dearpygui_frame()
                dpg.output_frame_buffer(file=str(capture_dir / f"final_{width}x{height}.png"))
                dpg.render_dearpygui_frame()
                dpg.render_dearpygui_frame()
        heartbeats = board.heartbeat_times
        intervals_ms = [(after - before) * 1000
                        for before, after in zip(heartbeats, heartbeats[1:])]
        return {
            "twin_enabled": twin_enabled,
            "duration_s": duration_s,
            "rate_hz": rate_hz,
            "sent_frames": board.index,
            "received_frames": state.stats.received_frames,
            "missing_frames": state.stats.missing_frames,
            "dropped_samples": state.dropped_samples,
            "heartbeat_count": state.heartbeats_sent,
            "heartbeat_max_interval_ms": max(intervals_ms) if intervals_ms else None,
            "frame_median_ms": statistics.median(durations_ms),
            "frame_p95_ms": percentile(durations_ms, .95),
            "display_age_p95_ms": percentile(display_age_ms, .95),
            "commands_before_close": list(board.commands),
        }
    finally:
        bench.twin_panel.close()
        session.close()
        dpg.destroy_context()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=5)
    parser.add_argument("--rate", type=int, default=200)
    parser.add_argument("--iterations", type=int, default=3)
    parser.add_argument("--json", type=Path)
    parser.add_argument("--capture-dir", type=Path)
    parser.add_argument("--single", choices=("on", "off"), help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.duration <= 0 or args.rate <= 0 or args.iterations < 1:
        parser.error("Duração, frequência e repetições devem ser positivas")
    if args.single is not None:
        print(json.dumps(run_once(args.duration, args.rate, args.single == "on", args.capture_dir),
                         ensure_ascii=False), flush=True)
        return
    results = []
    for iteration in range(args.iterations):
        for twin_enabled in (False, True):
            capture = args.capture_dir if twin_enabled and iteration == args.iterations - 1 else None
            # Cada viewport tem seu processo nativo. Recriar contextos DPG no
            # mesmo processo não é equivalente a abrir e fechar a aplicação.
            command = [sys.executable, "-m", "scripts.benchmark_bench_gui",
                       "--duration", str(args.duration), "--rate", str(args.rate),
                       "--single", "on" if twin_enabled else "off"]
            if capture is not None:
                command.extend(("--capture-dir", str(capture)))
            result = json.loads(subprocess.check_output(command, text=True))
            results.append(result)
            print(json.dumps(result, ensure_ascii=False), flush=True)
    output = {"synthetic_only": True, "hardware_opened": False,
              "render_hz_target": 60, "runs": results}
    if args.json is not None:
        args.json.write_text(json.dumps(output, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
