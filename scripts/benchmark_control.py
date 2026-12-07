"""Benchmark de bancada por serial: jitter, ruído e taxa de controle.

Mede a taxa real de amostragem, as lacunas, o jitter do ângulo antes/depois do
filtro, o ruído da velocidade estimada e das correntes/tensões do driver, além
dos contadores de timing do firmware. Não abre a GUI e não grava a NVS: os
ajustes comparados são aplicados com SET na sessão e permanecem ativos em RAM
até nova configuração ou reinício.

Uso na bancada (nunca rode com a GUI aberta; feche outros monitores seriais):

    # Uma captura, roda parada
    python3 -m scripts.benchmark_control capture --port /dev/ttyUSB0 \
        --scenario idle --duration 5 --output .cache/bench_control/idle

    # Compara filtros; a tabela ordena pelo ganho do filtro na haste
    python3 -m scripts.benchmark_control compare --port /dev/ttyUSB0 \
        --scenario idle --duration 5 --preset filters \
        --sort-by pendulum_gain_db --descending \
        --output .cache/bench_control/filtros

    # Compara períodos de controle com a roda girando em 20 rad/s
    python3 -m scripts.benchmark_control compare --port /dev/ttyUSB0 \
        --scenario spin --duration 5 --preset timing \
        --output .cache/bench_control/timing

    # Sem hardware (CI/smoke): usa uma placa sintética, não abre serial
    python3 -m scripts.benchmark_control capture --synthetic --scenario idle \
        --duration 2 --output .cache/bench_control/sintetico

    # Rajada de 2 kHz por 2 s (espectros do acionamento); grava burst.csv
    python3 -m scripts.benchmark_control capture --port /dev/ttyUSB0 \
        --scenario spin --duration 2 --burst --output .cache/bench_control/burst

Cenários: idle (roda parada), spin (giro em velocidade fixa), position
(posição manual) e lqr (controle LQR ligado). O script envia DISABLE ao
terminar. O CSV de amostras tem o mesmo schema do registro da GUI; o
control.csv guarda os quadros de controle da janela.

Segurança: spin/position exigem torque_constant_unm_a > 0 (motor identificado
e alinhado). No cenário lqr, segure a haste perto do equilíbrio antes de rodar;
o script liga o controle e desliga ao terminar. Nenhum ajuste é gravado na NVS:
o SET vale até o próximo boot, então reaplique pela GUI os ajustes desejados
depois do benchmark.
"""

import argparse
import csv
from dataclasses import asdict, astuple, dataclass, field, fields, replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import random
import sys
import time

from pendulum_bench.bench_metrics import comparison_table, markdown_tables, summarize_capture
from pendulum_bench.control import (
    BurstSample, ControlStatus, CurrentSenseDiagnostic, MotorDiagnostic, MotorDriveDiagnostic,
)
from pendulum_bench.diagnostics import SystemDiagnostic
from pendulum_bench.discovery import scan_ports
from pendulum_bench.motion import MotorCommand, available_torque_unm
from pendulum_bench.protocol import (
    COMMAND, CONTROL, CURRENT_SENSE, DEFAULT_BAUD, FrameDecoder, MOTOR_COMMAND,
    MOTOR_DIAGNOSTIC, MOTOR_DRIVE, MSG_COMMAND, MSG_CONTROL, MSG_CURRENT_SENSE,
    MSG_MOTOR_DIAGNOSTIC, MSG_MOTOR_DRIVE, MSG_SETTINGS, MSG_SYSTEM_DIAGNOSTIC,
    MSG_TELEMETRY, SET_COMMAND, SNAPSHOT, SYSTEM_DIAGNOSTIC, MSG_BURST, frame_message,
)
from pendulum_bench.serial_io import open_serial
from pendulum_bench.session import CONNECTION_CONNECTED, BenchSession
from pendulum_bench.settings import (
    ACTIONS, BenchSettings, SETTINGS_FIELDS, WIRE_SETTINGS_FIELDS, settings_from_values,
    validate_settings,
)
from pendulum_bench.telemetry import CSV_COLUMNS, TelemetrySample
from pendulum_bench.telemetry_bp import BurstTelemetry, EncoderTelemetry


SCHEMA = "benchmark_control/1"
POLL_INTERVAL_S = 0.005
CONNECT_TIMEOUT_S = 15.0
REQUEST_TIMEOUT_S = 6.0
SCENARIOS = ("idle", "spin", "position", "lqr")
CONTROL_COLUMNS = tuple(item.name for item in fields(ControlStatus))
BURST_COLUMNS = tuple(item.name for item in fields(BurstSample))
BURST_DURATION_S = 2.0
BURST_SAMPLE_PERIOD_S = 1.0 / 2000.0
STATE_FRAME_ATTRS = {
    "control": "control_status",
    "motor_drive": "motor_drive",
    "motor_diagnostic": "motor_diagnostic",
    "current_sense": "current_sense",
    "system_diagnostic": "system_diagnostic",
}

PRESETS = {
    "filters": (
        {"label": "IIR 1 (padrão)", "settings": {"filter_type": 0, "filter_order": 1}},
        {"label": "IIR 2", "settings": {"filter_type": 0, "filter_order": 2}},
        {"label": "IIR 3", "settings": {"filter_type": 0, "filter_order": 3}},
        {"label": "FIR 16", "settings": {"filter_type": 1, "filter_order": 16}},
        {"label": "FIR 64", "settings": {"filter_type": 1, "filter_order": 64}},
    ),
    "cutoffs": (
        {"label": "haste 5 Hz", "settings": {"pendulum_filter_cutoff_hz": 5}},
        {"label": "haste 10 Hz (padrão)", "settings": {"pendulum_filter_cutoff_hz": 10}},
        {"label": "haste 20 Hz", "settings": {"pendulum_filter_cutoff_hz": 20}},
        {"label": "haste 40 Hz", "settings": {"pendulum_filter_cutoff_hz": 40}},
    ),
    "timing": (
        {"label": "controle 100 Hz", "settings": {"control_period_us": 10000}},
        {"label": "controle 200 Hz (padrão)", "settings": {"control_period_us": 5000}},
        {"label": "controle 500 Hz", "settings": {"control_period_us": 2000}},
        {"label": "controle 1 kHz", "settings": {"control_period_us": 1000}},
        {"label": "controle 2 kHz", "settings": {"control_period_us": 500}},
        {"label": "controle 4 kHz (mínimo do ajuste)", "settings": {"control_period_us": 250}},
    ),
    # Ganhos calculados para cada período com o modelo identificado e os pesos
    # de docs/measurements/lqr_model_2026-11-03.json (latest_validated_analog:
    # state [131.312, 0.5, 0.000625], R 711.111). A 5 ms reproduzem o conjunto
    # padrão de 200 Hz. A proporção muda pouco com o período; o que muda é a
    # estabilidade discretizada. Até 4 kHz (250 us) o Riccati converge e certifica
    # a estabilidade discreta com esses pesos (2 kHz ~27 mil iterações, 4 kHz
    # ~42 mil); o menor período aceito pelo ajuste é 250 us.
    "lqr-rates": (
        {"label": "LQR 200 Hz (NVS)",
         "settings": {"control_period_us": 5000, "lqr_angle_gain_micro": -960298,
                      "lqr_pendulum_rate_gain_micro": -113227,
                      "lqr_wheel_rate_gain_micro": -1292}},
        {"label": "LQR 500 Hz",
         "settings": {"control_period_us": 2000, "lqr_angle_gain_micro": -977314,
                      "lqr_pendulum_rate_gain_micro": -115032,
                      "lqr_wheel_rate_gain_micro": -1320}},
        {"label": "LQR 1 kHz",
         "settings": {"control_period_us": 1000, "lqr_angle_gain_micro": -983095,
                      "lqr_pendulum_rate_gain_micro": -115644,
                      "lqr_wheel_rate_gain_micro": -1329}},
        {"label": "LQR 2 kHz",
         "settings": {"control_period_us": 500, "lqr_angle_gain_micro": -986006,
                      "lqr_pendulum_rate_gain_micro": -115953,
                      "lqr_wheel_rate_gain_micro": -1334}},
        {"label": "LQR 4 kHz (mínimo do ajuste)",
         "settings": {"control_period_us": 250, "lqr_angle_gain_micro": -987467,
                      "lqr_pendulum_rate_gain_micro": -116108,
                      "lqr_wheel_rate_gain_micro": -1336}},
    ),
    "acquisition": (
        {"label": "motor 5 ms / haste 10 ms (padrão)", "settings": {}},
        {"label": "motor 2 ms / haste 5 ms",
         "settings": {"motor_period_us": 2000, "pendulum_period_us": 5000}},
        {"label": "motor 1 ms / haste 2 ms",
         "settings": {"motor_period_us": 1000, "pendulum_period_us": 2000}},
        {"label": "motor 1 ms / haste 1 ms (1 kHz)",
         "settings": {"motor_period_us": 1000, "pendulum_period_us": 1000}},
    ),
    # Candidatos do ensaio de taxa: filtro da haste em 10 Hz (rate 10),
    # aquisição 2 ms e controle em 500 Hz/1 kHz com os ganhos calculados para
    # cada período (mesmo modelo e pesos de "lqr-rates"). O envio de telemetria
    # acompanha a aquisição de 2 ms para a captura enxergar a taxa real.
    "candidatos": (
        {"label": "A atual (NVS)", "settings": {}},
        {"label": "B controle 500 Hz",
         "settings": {"filter_order": 1, "pendulum_filter_cutoff_hz": 10,
                      "pendulum_rate_cutoff_hz": 10, "motor_rate_cutoff_hz": 20,
                      "control_period_us": 2000, "lqr_angle_gain_micro": -977314,
                      "lqr_pendulum_rate_gain_micro": -115032,
                      "lqr_wheel_rate_gain_micro": -1320}},
        {"label": "C controle 1 kHz",
         "settings": {"filter_order": 1, "pendulum_filter_cutoff_hz": 10,
                      "pendulum_rate_cutoff_hz": 10, "motor_rate_cutoff_hz": 20,
                      "control_period_us": 1000, "lqr_angle_gain_micro": -983095,
                      "lqr_pendulum_rate_gain_micro": -115644,
                      "lqr_wheel_rate_gain_micro": -1329}},
        {"label": "D aquisição 2 ms + 500 Hz",
         "settings": {"filter_order": 1, "pendulum_filter_cutoff_hz": 10,
                      "pendulum_rate_cutoff_hz": 10, "motor_rate_cutoff_hz": 20,
                      "motor_period_us": 2000, "pendulum_period_us": 2000,
                      "telemetry_period_ms": 2, "control_period_us": 2000,
                      "lqr_angle_gain_micro": -977314,
                      "lqr_pendulum_rate_gain_micro": -115032,
                      "lqr_wheel_rate_gain_micro": -1320}},
        {"label": "E aquisição 2 ms + 1 kHz",
         "settings": {"filter_order": 1, "pendulum_filter_cutoff_hz": 10,
                      "pendulum_rate_cutoff_hz": 10, "motor_rate_cutoff_hz": 20,
                      "motor_period_us": 2000, "pendulum_period_us": 2000,
                      "oversampling": 2, "telemetry_period_ms": 2,
                      "control_period_us": 1000, "lqr_angle_gain_micro": -983095,
                      "lqr_pendulum_rate_gain_micro": -115644,
                      "lqr_wheel_rate_gain_micro": -1329}},
    ),
    "rate-cutoffs": (
        {"label": "roda 10 / haste 5 Hz",
         "settings": {"motor_rate_cutoff_hz": 10, "pendulum_rate_cutoff_hz": 5}},
        {"label": "roda 20 / haste 10 Hz (padrão)",
         "settings": {"motor_rate_cutoff_hz": 20, "pendulum_rate_cutoff_hz": 10}},
        {"label": "roda 40 / haste 20 Hz",
         "settings": {"motor_rate_cutoff_hz": 40, "pendulum_rate_cutoff_hz": 20}},
    ),
    "telemetry": (
        {"label": "envio 5 ms (padrão)", "settings": {"telemetry_period_ms": 5}},
        {"label": "envio 10 ms", "settings": {"telemetry_period_ms": 10}},
        {"label": "envio 20 ms", "settings": {"telemetry_period_ms": 20}},
    ),
}


@dataclass
class Capture:
    """Janela capturada: amostras de telemetria e o último quadro de cada tipo."""

    samples: list = field(default_factory=list)
    control: list = field(default_factory=list)
    motor_drive: list = field(default_factory=list)
    motor_diagnostic: list = field(default_factory=list)
    current_sense: list = field(default_factory=list)
    system_diagnostic: list = field(default_factory=list)
    burst: list = field(default_factory=list)
    dropped_samples: int = 0

    def absorb(self, state):
        self.samples.extend(record.sample for record in state.samples)
        self.burst.extend(state.burst_samples)
        for kind, attribute in STATE_FRAME_ATTRS.items():
            value = getattr(state, attribute)
            if value is None:
                continue
            frames = getattr(self, kind)
            if not frames or frames[-1].time_us != value.time_us:
                frames.append(value)
        # ''dropped_samples'' da sessão é cumulativo desde a conexão; manter o
        # maior valor lido em vez de somar a cada poll.
        self.dropped_samples = max(self.dropped_samples, state.dropped_samples)


def _fill_encoder_reading(reading, sample, name):
    """Preenche a leitura gerada com os campos da amostra do encoder."""
    reading.time_us = getattr(sample, f"{name}_time_us")
    reading.angle_urad = round(getattr(sample, f"{name}_angle_rad") * 1e6)
    reading.raw_angle_urad = round(getattr(sample, f"{name}_raw_angle_rad") * 1e6)
    reading.error = getattr(sample, f"{name}_error")
    reading.voltage_mv = getattr(sample, f"{name}_voltage_mv")
    reading.reference.time_us = getattr(sample, f"{name}_i2c_time_us")
    reading.reference.angle_urad = round(getattr(sample, f"{name}_i2c_angle_rad") * 1e6)
    reading.reference.error = getattr(sample, f"{name}_i2c_error")
    reading.reference.magnet_status = getattr(sample, f"{name}_i2c_magnet_status")


def telemetry_frame(sample):
    """Quadro binário de telemetria a partir de uma amostra."""
    message = EncoderTelemetry()
    message.sequence = sample.sequence
    message.sample_sequence = sample.sample_sequence
    message.time_us = sample.time_us
    message.read_mode = int(sample.read_mode == "I2C")
    _fill_encoder_reading(message.pendulum, sample, "pendulum")
    _fill_encoder_reading(message.motor, sample, "motor")
    message.pendulum_missed_periods = sample.pendulum_missed_periods
    message.motor_missed_periods = sample.motor_missed_periods
    return frame_message(MSG_TELEMETRY, message.encode())


class SyntheticBoard:
    """Placa sintética: telemetria ruidosa e respostas reais de comando.

    Não abre serial. Gera quadros no relógio local com o mesmo protocolo da
    placa; serve para testes de CI e para conferir o roteiro do benchmark.
    """

    def __init__(self, settings=None, seed=7, noise_rad=0.004, speed_noise_rad_s=0.2,
                 current_noise_ma=4.0, voltage_noise_mv=8.0):
        self.settings = settings or replace(
            BenchSettings(), torque_constant_unm_a=125737, current_limit_ma=250,
            motor_pole_pairs=7,
        )
        self.commands = []
        self.heartbeats = 0
        self.is_open = True
        self._closed = False
        self._random = random.Random(seed)
        self._noise_rad = noise_rad
        self._speed_noise_rad_s = speed_noise_rad_s
        self._current_noise_ma = current_noise_ma
        self._voltage_noise_mv = voltage_noise_mv
        self._buffer = bytearray()
        self._started_s = time.monotonic()
        self._base_time_us = 10_000_000
        self._next_telemetry_us = self._base_time_us
        self._next_control_us = self._base_time_us
        self._next_motor_drive_us = self._base_time_us
        self._next_motor_diagnostic_us = self._base_time_us
        self._next_current_sense_us = self._base_time_us
        self._next_system_diagnostic_us = self._base_time_us
        self._next_pendulum_us = self._base_time_us
        self._next_motor_us = self._base_time_us
        self._pendulum_sample_us = self._base_time_us
        self._motor_sample_us = self._base_time_us
        self._frame_index = 0
        self._pendulum_angle_rad = 0.4
        self._pendulum_previous_rad = 0.4
        self._pendulum_raw_rad = 0.4
        self._pendulum_speed_rad_s = 0.0
        self._wheel_angle_rad = 0.0
        self._wheel_raw_rad = 0.0
        self._wheel_filtered_rad = 0.0
        self._wheel_speed_rad_s = 0.0
        self._current_q_ma = 0.0
        self._motion_mode = 0
        self._motion_speed_mrad_s = 0
        self._motion_position_mrad = 0
        self._enabled = False
        self._pendulum_missed = 0
        self._motor_missed = 0
        self._control_missed = 0
        self._burst_until_us = 0
        self._burst_sequence = 0
        self._next_burst_us = 0

    @property
    def in_waiting(self):
        # Propriedade com efeito: a sessão só chama read() depois de perguntar
        # quantos bytes há; gerar aqui evita entregar o quadro byte a byte.
        self._generate_frames()
        return len(self._buffer)

    def read(self, size):
        if self._closed:
            return b""
        self._generate_frames()
        if not self._buffer:
            time.sleep(0.001)
            return b""
        data = bytes(self._buffer[:size])
        del self._buffer[:size]
        return data

    def write(self, data):
        for kind, payload in FrameDecoder().feed(data):
            if kind == MSG_COMMAND:
                self._handle_command(payload)
        return len(data)

    def close(self):
        self._closed = True
        self.is_open = False

    def _now_us(self):
        return self._base_time_us + int((time.monotonic() - self._started_s) * 1e6)

    def _generate_frames(self):
        now_us = self._now_us()
        if self.settings.telemetry_enabled:
            while self._next_telemetry_us <= now_us:
                self._emit_telemetry(self._next_telemetry_us)
                self._next_telemetry_us += max(1, self.settings.telemetry_period_ms) * 1000
        if now_us < self._burst_until_us:
            if self._next_burst_us < now_us - 1_000_000:
                self._next_burst_us = now_us
            while self._next_burst_us <= now_us and self._next_burst_us < self._burst_until_us:
                self._emit_burst(self._next_burst_us)
                self._next_burst_us += round(BURST_SAMPLE_PERIOD_S * 1e6)
        schedules = (
            ("control", 50_000), ("motor_drive", 50_000),
            ("motor_diagnostic", 1_000_000), ("current_sense", 1_000_000),
            ("system_diagnostic", 1_000_000),
        )
        for kind, period_us in schedules:
            attribute = f"_next_{kind}_us"
            while getattr(self, attribute) <= now_us:
                self._emit(kind, getattr(self, attribute))
                setattr(self, attribute, getattr(self, attribute) + period_us)

    def _emit(self, kind, time_us):
        if kind == "control":
            self._emit_control(time_us)
        elif kind == "motor_drive":
            self._emit_motor_drive(time_us)
        elif kind == "motor_diagnostic":
            self._emit_motor_diagnostic(time_us)
        elif kind == "current_sense":
            self._emit_current_sense(time_us)
        elif kind == "system_diagnostic":
            self._emit_system_diagnostic(time_us)

    def _emit_telemetry(self, time_us):
        while self._next_pendulum_us <= time_us:
            self._advance_pendulum()
            self._pendulum_sample_us = self._next_pendulum_us
            self._next_pendulum_us += self.settings.pendulum_period_us
        while self._next_motor_us <= time_us:
            self._advance_motor()
            self._motor_sample_us = self._next_motor_us
            self._next_motor_us += self.settings.motor_period_us
        self._frame_index += 1
        sample = TelemetrySample(
            sequence=self._frame_index,
            sample_sequence=self._frame_index,
            time_us=time_us,
            read_mode="ANALOG",
            pendulum_time_us=self._pendulum_sample_us,
            pendulum_angle_rad=self._pendulum_angle_rad % math.tau,
            pendulum_valid=True,
            pendulum_error=0,
            pendulum_voltage_mv=1500,
            motor_time_us=self._motor_sample_us,
            motor_angle_rad=self._wheel_filtered_rad % math.tau,
            motor_valid=True,
            motor_error=0,
            motor_voltage_mv=1500,
            pendulum_missed_periods=self._pendulum_missed,
            motor_missed_periods=self._motor_missed,
            pendulum_raw_angle_rad=self._pendulum_raw_rad % math.tau,
            motor_raw_angle_rad=self._wheel_raw_rad % math.tau,
        )
        self._buffer.extend(telemetry_frame(sample))

    def _advance_pendulum(self):
        elapsed_s = (self._next_pendulum_us - self._base_time_us) / 1e6
        true_angle = 0.4 + 0.05 * math.sin(math.tau * 0.3 * elapsed_s)
        noise = self._random.gauss(0.0, self._noise_rad)
        self._pendulum_raw_rad = true_angle + noise
        cutoff_hz = self.settings.pendulum_filter_cutoff_hz
        alpha = 1 - math.exp(-math.tau * cutoff_hz * self.settings.pendulum_period_us / 1e6)
        step = (self._pendulum_raw_rad - self._pendulum_angle_rad + math.pi) % math.tau - math.pi
        self._pendulum_angle_rad += alpha * step
        interval_s = self.settings.pendulum_period_us / 1e6
        self._pendulum_speed_rad_s = (
            (self._pendulum_angle_rad - self._pendulum_previous_rad) / interval_s
        )
        self._pendulum_previous_rad = self._pendulum_angle_rad

    def _advance_motor(self):
        interval_s = self.settings.motor_period_us / 1e6
        if self._motion_mode == 2:
            self._wheel_speed_rad_s = self._motion_speed_mrad_s / 1000
        elif self._motion_mode == 3:
            error = self._motion_position_mrad / 1000 - self._wheel_angle_rad
            self._wheel_speed_rad_s = max(-20.0, min(20.0, 4.0 * error))
        else:
            self._wheel_speed_rad_s = 0.0
        self._wheel_angle_rad += self._wheel_speed_rad_s * interval_s
        noise = self._random.gauss(0.0, self._noise_rad)
        self._wheel_raw_rad = self._wheel_angle_rad + noise
        cutoff_hz = self.settings.motor_filter_cutoff_hz
        alpha = 1 - math.exp(-math.tau * cutoff_hz * interval_s)
        step = (self._wheel_raw_rad - self._wheel_filtered_rad + math.pi) % math.tau - math.pi
        self._wheel_filtered_rad += alpha * step

    def _emit_control(self, time_us):
        self._current_q_ma = max(-250.0, min(250.0, 2.0 * self._wheel_speed_rad_s
                                             + self._random.gauss(0.0, self._current_noise_ma)))
        status = ControlStatus(
            time_us=time_us,
            enabled=int(self._enabled),
            calibrating=0,
            calibrated=1,
            state_ready=1,
            fault=0,
            driver_error=0,
            pendulum_angle_urad=round(self._pendulum_angle_rad * 1e6),
            pendulum_speed_urad_s=round((self._pendulum_speed_rad_s
                                         + self._random.gauss(0.0, self._speed_noise_rad_s)) * 1e6),
            wheel_speed_urad_s=round((self._wheel_speed_rad_s
                                      + self._random.gauss(0.0, self._speed_noise_rad_s)) * 1e6),
            torque_unm=round(0.125737 * self._current_q_ma) if self._enabled else 0,
            target_current_ma=round(self._current_q_ma),
            current_d_ma=round(self._random.gauss(0.0, self._current_noise_ma)),
            current_q_ma=round(self._current_q_ma),
            missed_periods=self._control_missed,
        )
        self._buffer.extend(frame_message(MSG_CONTROL, CONTROL.pack(*astuple(status))))

    def _emit_motor_drive(self, time_us):
        duty = max(0, min(2047, round(abs(self._current_q_ma) * 8)))
        angle_urad = round((self._wheel_filtered_rad % math.tau) * 1e6)
        diagnostic = MotorDriveDiagnostic(
            time_us=time_us,
            enable_requested=int(self._enabled),
            enable_level=int(self._enabled),
            duty_a=duty,
            duty_b=duty,
            duty_c=duty,
            voltage_d_mv=round(self._random.gauss(0.0, self._voltage_noise_mv)),
            voltage_q_mv=round(2.4 * self._current_q_ma
                               + self._random.gauss(0.0, self._voltage_noise_mv)),
            previous_sample_time_us=time_us - self.settings.motor_period_us,
            previous_angle_urad=angle_urad,
            sample_angle_urad=angle_urad,
            speed_urad_s=round(self._wheel_speed_rad_s * 1e6),
            sample_valid=1,
        )
        self._buffer.extend(frame_message(
            MSG_MOTOR_DRIVE, MOTOR_DRIVE.pack(*astuple(diagnostic))))

    def _emit_motor_diagnostic(self, time_us):
        diagnostic = MotorDiagnostic(
            time_us=time_us,
            fault=0,
            stage=1,
            error=0,
            sample_age_us=self.settings.motor_period_us // 2,
            sample_interval_us=self.settings.motor_period_us,
            control_interval_us=self.settings.control_period_us,
            sample_limit_us=self.settings.sample_timeout_us,
            currents_valid=1,
            phase_a_ua=round(self._random.gauss(0.0, 500)),
            phase_b_ua=round(self._random.gauss(0.0, 500)),
            phase_c_ua=round(self._random.gauss(0.0, 500)),
            current_limit_ua=self.settings.current_limit_ma * 1000,
        )
        self._buffer.extend(frame_message(
            MSG_MOTOR_DIAGNOSTIC, MOTOR_DIAGNOSTIC.pack(*astuple(diagnostic))))

    def _emit_current_sense(self, time_us):
        diagnostic = CurrentSenseDiagnostic(
            time_us=time_us,
            currents_valid=1,
            adc_voltage_a_mv=round(self._random.gauss(1650.0, 2.0)),
            adc_voltage_b_mv=round(self._random.gauss(1650.0, 2.0)),
            offset_a_mv=1650,
            offset_b_mv=1650,
        )
        self._buffer.extend(frame_message(
            MSG_CURRENT_SENSE, CURRENT_SENSE.pack(*astuple(diagnostic))))

    def _emit_burst(self, time_us):
        self._burst_sequence += 1
        current_q_ma = round(max(-32767.0, min(32767.0,
            self._current_q_ma + self._random.gauss(0.0, self._current_noise_ma))))
        speed_mrad_s = round(max(-32767.0, min(32767.0, self._wheel_speed_rad_s * 1000)))
        torque_unm = round(max(-32767.0, min(32767.0, 125.737 * current_q_ma)))
        message = BurstTelemetry()
        message.sequence = self._burst_sequence
        message.time_us = time_us & 0xFFFFFFFF
        message.current_q_ma = current_q_ma
        message.speed_mrad_s = speed_mrad_s
        message.torque_unm = torque_unm
        self._buffer.extend(frame_message(MSG_BURST, message.encode()))

    def _emit_system_diagnostic(self, time_us):
        diagnostic = SystemDiagnostic(
            time_us=time_us,
            reset_reason=1,
            cpu_0_reset_reason=1,
            cpu_1_reset_reason=1,
            free_heap_bytes=200000,
            minimum_heap_bytes=180000,
            control_stack_free_bytes=3000,
            acquisition_stack_free_bytes=3000,
            bench_stack_free_bytes=3000,
            control_work_us=120,
            control_work_max_us=180,
            foc_work_us=90,
            foc_work_max_us=140,
        )
        self._buffer.extend(frame_message(
            MSG_SYSTEM_DIAGNOSTIC, SYSTEM_DIAGNOSTIC.pack(*astuple(diagnostic))))

    def _handle_command(self, payload):
        if len(payload) == SET_COMMAND.size:
            request_id, action_id, mode, *values = SET_COMMAND.unpack(payload)
            action = ACTIONS[action_id]
            wanted = settings_from_values("ANALOG" if mode == 0 else "I2C", values)
            try:
                validate_settings(wanted)
            except ValueError:
                self._reply(action, request_id, status=2)
                return
            self.settings = wanted
            self.commands.append(action)
            self._reply(action, request_id)
            return
        if len(payload) == MOTOR_COMMAND.size:
            request_id, action_id, mode, *values = MOTOR_COMMAND.unpack(payload)
            action = ACTIONS[action_id]
            command = MotorCommand(mode, *values)
            self._motion_mode = command.mode
            self._motion_speed_mrad_s = command.speed_mrad_s
            self._motion_position_mrad = command.position_mrad
            self.commands.append(action)
            self._reply(action, request_id)
            return
        request_id, action_id = COMMAND.unpack(payload)
        action = ACTIONS[action_id]
        if action == "HEARTBEAT":
            self.heartbeats += 1
            return
        self.commands.append(action)
        if action == "DISABLE":
            self._enabled = False
            self._motion_mode = 0
            self._motion_speed_mrad_s = 0
        elif action == "ENABLE":
            self._enabled = True
        elif action == "SPIN":
            self._motion_mode = 2
            self._motion_speed_mrad_s = 5000
        elif action == "BURST":
            # Mesma janela de 2 s do firmware, amostras a 2 kHz.
            self._burst_until_us = self._now_us() + round(BURST_DURATION_S * 1e6)
            self._burst_sequence = 0
            self._next_burst_us = self._now_us()
        self._reply(action, request_id)

    def _reply(self, action, request_id, status=0):
        settings = self.settings
        self._buffer.extend(frame_message(MSG_SETTINGS, SNAPSHOT.pack(
            request_id, ACTIONS.index(action), status, int(settings.read_mode == "I2C"),
            *(getattr(settings, name) for name in WIRE_SETTINGS_FIELDS),
            *settings.motor_adc_correction_mv, *settings.pendulum_adc_correction_mv,
        )))


def _validate_run_args(duration_s, settle_s, speed_rad_s, position_rad, scenario):
    if scenario not in SCENARIOS:
        raise ValueError(f"cenário inválido: {scenario!r}")
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("--duration deve ser positivo")
    if not math.isfinite(settle_s) or settle_s < 0:
        raise ValueError("--settle não pode ser negativo")
    if not math.isfinite(speed_rad_s) or speed_rad_s <= 0:
        raise ValueError("--speed deve ser positivo")
    if not math.isfinite(position_rad) or abs(position_rad) > 1000:
        raise ValueError("--position deve estar entre -1000 e 1000 rad")


def _validate_overrides(overrides):
    unknown = sorted(set(overrides) - set(SETTINGS_FIELDS))
    if unknown:
        raise ValueError(f"ajuste desconhecido: {', '.join(unknown)}")
    for name, value in overrides.items():
        if name != "read_mode" and type(value) is not int:
            raise ValueError(f"{name}: use um inteiro")
        if name == "read_mode" and value not in ("ANALOG", "I2C"):
            raise ValueError("read_mode deve ser ANALOG ou I2C")
    # Confere cedo contra os padrões para não abrir a serial com ajuste óbvio
    # inválido; a validação definitiva usa o conjunto ativo da placa no SET.
    try:
        validate_settings(replace(BenchSettings(), **overrides))
    except ValueError as error:
        raise ValueError(f"ajustes inválidos: {error}") from error


def _parse_overrides(items):
    overrides = {}
    for item in items:
        name, separator, raw = item.partition("=")
        if not separator or not name:
            raise ValueError(f"ajuste inválido: {item!r}; use CAMPO=VALOR")
        if name not in SETTINGS_FIELDS:
            raise ValueError(f"ajuste desconhecido: {name}")
        if name == "read_mode":
            value = raw.strip().upper()
        else:
            try:
                value = int(raw)
            except ValueError as error:
                raise ValueError(f"{name}: valor inteiro inválido: {raw!r}") from error
        overrides[name] = value
    _validate_overrides(overrides)
    return overrides


def _load_configs(args):
    if args.config is not None:
        payload = json.loads(Path(args.config).read_text(encoding="utf-8"))
        configs = payload if isinstance(payload, list) else [payload]
    elif args.preset is not None:
        configs = list(PRESETS[args.preset])
    else:
        raise ValueError("informe --preset ou --config para comparar configurações")
    if not configs:
        raise ValueError("a comparação precisa de ao menos uma configuração")
    normalized = []
    for index, config in enumerate(configs):
        if not isinstance(config, dict):
            raise ValueError(f"configuração {index + 1} não é um objeto JSON")
        settings = dict(config.get("settings") or {})
        _validate_overrides(settings)
        label = str(config.get("label") or f"configuração {index + 1}")
        normalized.append({"label": label, "settings": settings})
    return normalized


def _connect(port, baud, synthetic, board=None):
    if synthetic:
        board = board or SyntheticBoard()
        session = BenchSession(port="sintetica", baud=baud,
                               open_connection=lambda *_args: board,
                               scan=lambda *_args, **_kwargs: [])
    else:
        session = BenchSession(port=port, baud=baud, open_connection=open_serial,
                               scan=scan_ports)
    session.start()
    try:
        _wait_connected(session)
    except Exception:
        session.close()
        raise
    return session, board


def _wait_connected(session, timeout_s=CONNECT_TIMEOUT_S):
    deadline_s = time.monotonic() + timeout_s
    while time.monotonic() < deadline_s:
        state = session.poll()
        if state.link_error is not None:
            raise RuntimeError(state.link_error)
        if state.connection == CONNECTION_CONNECTED and state.active_settings is not None:
            return state
        time.sleep(0.01)
    raise RuntimeError("tempo esgotado ao conectar e ler os ajustes da placa")


def _wait_request(session, timeout_s=REQUEST_TIMEOUT_S):
    # O prazo do SET já considera as transações I2C; respeite o maior dos dois.
    deadline_s = time.monotonic() + timeout_s
    while True:
        state = session.poll()
        if state.link_error is not None:
            raise RuntimeError(state.link_error)
        pending = state.pending_request
        if pending is not None and pending.deadline_s:
            deadline_s = max(deadline_s, pending.deadline_s)
        if pending is None and state.request_outcome is not None:
            return state.request_outcome
        if time.monotonic() >= deadline_s:
            break
        time.sleep(POLL_INTERVAL_S)
    raise RuntimeError("a placa não confirmou o comando no prazo")


def _send(session, action, motor=None):
    session.send_request(action, motor=motor)
    outcome = _wait_request(session)
    if outcome.status != "OK":
        raise RuntimeError(f"{action} recusado pela placa: {outcome.message}")
    return {"action": action, "status": outcome.status, "message": outcome.message}


def _set_settings(session, settings):
    """Envia SET e espera a confirmação; devolve os ajustes ativos da placa."""
    session.send_request("SET", settings)
    outcome = _wait_request(session)
    if outcome.status != "OK":
        raise RuntimeError(f"SET recusado pela placa: {outcome.message}")
    return session.state.active_settings


def _apply_overrides(session, overrides):
    base = session.state.active_settings
    if base is None:
        raise RuntimeError("a placa não informou os ajustes ativos")
    if not overrides:
        return base
    wanted = replace(base, **overrides)
    validate_settings(wanted)
    session.send_request("SET", wanted)
    outcome = _wait_request(session)
    if outcome.status != "OK":
        raise RuntimeError(f"SET recusado pela placa: {outcome.message}")
    return session.state.active_settings


def _speed_command(settings, speed_rad_s):
    if settings.torque_constant_unm_a <= 0:
        raise RuntimeError(
            "o cenário spin exige torque_constant_unm_a > 0; "
            "identifique o motor e alinhe antes de rodar o benchmark"
        )
    speed_mrad_s = round(speed_rad_s * 1000)
    limit = min(settings.wheel_limit_mrad_s - 1, max(2 * abs(speed_mrad_s), 1000))
    return MotorCommand(mode=2, speed_mrad_s=speed_mrad_s,
                        torque_limit_unm=available_torque_unm(settings),
                        speed_limit_mrad_s=limit)


def _position_command(settings, position_rad):
    if settings.torque_constant_unm_a <= 0:
        raise RuntimeError(
            "o cenário position exige torque_constant_unm_a > 0; "
            "identifique o motor e alinhe antes de rodar o benchmark"
        )
    return MotorCommand(mode=3, position_mrad=round(position_rad * 1000),
                        torque_limit_unm=available_torque_unm(settings),
                        speed_limit_mrad_s=min(settings.wheel_limit_mrad_s - 1, 10000))


def _run_scenario(session, scenario, settings, speed_rad_s, position_rad):
    if scenario == "idle":
        return [_send(session, "DISABLE")]
    if scenario == "spin":
        return [_send(session, "MOTOR", _speed_command(settings, speed_rad_s))]
    if scenario == "position":
        return [_send(session, "MOTOR", _position_command(settings, position_rad))]
    return [_send(session, "ENABLE")]


def _drain(session, seconds):
    deadline_s = time.monotonic() + seconds
    while time.monotonic() < deadline_s:
        state = session.poll()
        if state.link_error is not None:
            raise RuntimeError(state.link_error)
        time.sleep(POLL_INTERVAL_S)
    session.poll()


def _capture_window(session, duration_s):
    capture = Capture()
    deadline_s = time.monotonic() + duration_s
    while time.monotonic() < deadline_s:
        state = session.poll()
        if state.link_error is not None:
            raise RuntimeError(state.link_error)
        capture.absorb(state)
        time.sleep(POLL_INTERVAL_S)
    capture.absorb(session.poll())
    return capture


def _stop_motor(session):
    if session.state.connection != CONNECTION_CONNECTED:
        return
    try:
        session.send_request("DISABLE")
        _wait_request(session, timeout_s=3.0)
    except RuntimeError:
        pass


def _warnings(capture, metrics, scenario, burst=False):
    warnings = []
    if burst and not capture.burst:
        warnings.append("Nenhum quadro da rajada recebido; confira o comando BURST e a serial.")
    if not capture.samples and not burst:
        warnings.append("Nenhuma amostra de telemetria recebida; confira a serial e o modo de envio.")
    if scenario == "lqr" and not capture.control:
        warnings.append("Nenhum quadro de controle recebido; o controle pode não ter ligado.")
    invalid = metrics["window"]["invalid_samples"]
    if invalid:
        warnings.append(f"{invalid} amostra(s) inválida(s) descartada(s) das métricas de ângulo.")
    missing = metrics["telemetry"].get("missing_frames")
    if missing:
        warnings.append(f"{missing} quadro(s) de telemetria ausente(s) na serial.")
    restarts = metrics["telemetry"].get("restarts")
    if restarts:
        warnings.append(f"{restarts} reinício(s) do relógio da placa durante a captura.")
    if capture.dropped_samples:
        warnings.append(f"{capture.dropped_samples} amostra(s) descartada(s) pela fila do PC.")
    return warnings


def _burst_summary(capture):
    """Contagem, lacunas de sequência, duração e taxa efetiva da rajada."""
    frames = capture.burst
    if not frames:
        return None
    sequences = [frame.sequence for frame in frames]
    gaps = sum(max(0, later - earlier - 1) for earlier, later in zip(sequences, sequences[1:]))
    duration_s = ((frames[-1].time_us - frames[0].time_us) % 2**32) / 1e6
    rate_hz = (len(frames) - 1) / duration_s if duration_s > 0 else 0.0
    return {
        "count": len(frames),
        "sequence_gaps": gaps,
        "duration_s": round(duration_s, 4),
        "effective_rate_hz": round(rate_hz, 1),
        "first_sequence": sequences[0],
        "last_sequence": sequences[-1],
    }


def _build_payload(*, label, scenario, synthetic, port, duration_s, settle_s, overrides,
                   settings, actions, capture, stats_start, stats_end, burst=False):
    metrics = summarize_capture(
        samples=capture.samples,
        controls=capture.control,
        motor_drives=capture.motor_drive,
        motor_diagnostics=capture.motor_diagnostic,
        current_senses=capture.current_sense,
        system_diagnostics=capture.system_diagnostic,
        settings=settings,
        stats_start=stats_start,
        stats_end=stats_end,
        dropped_samples=capture.dropped_samples,
    )
    return {
        "schema": SCHEMA,
        "synthetic": synthetic,
        "label": label,
        "scenario": scenario,
        "port": None if synthetic else port,
        "started_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "duration_s": duration_s,
        "settle_s": settle_s,
        "overrides": dict(overrides),
        "settings": asdict(settings) if settings is not None else None,
        "actions": actions,
        "capture": {
            "telemetry_samples": len(capture.samples),
            "control_frames": len(capture.control),
            "motor_drive_frames": len(capture.motor_drive),
            "motor_diagnostic_frames": len(capture.motor_diagnostic),
            "current_sense_frames": len(capture.current_sense),
            "system_diagnostic_frames": len(capture.system_diagnostic),
            "burst_frames": len(capture.burst),
            "dropped_samples": capture.dropped_samples,
        },
        "burst": _burst_summary(capture),
        "metrics": metrics,
        "warnings": _warnings(capture, metrics, scenario, burst),
    }


def _write_csv(path, columns, rows):
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        writer.writerows(rows)


def _write_capture(output_dir, payload, capture):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "samples.csv", CSV_COLUMNS,
               (astuple(sample) for sample in capture.samples))
    _write_csv(output_dir / "control.csv", CONTROL_COLUMNS,
               (astuple(control) for control in capture.control))
    if capture.burst:
        _write_csv(output_dir / "burst.csv", BURST_COLUMNS,
                   (astuple(sample) for sample in capture.burst))
    (output_dir / "capture.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def run_capture(*, label, scenario, duration_s, settle_s=0.5, overrides=None, port=None,
                baud=DEFAULT_BAUD, synthetic=False, output_dir=None, speed_rad_s=20.0,
                position_rad=0.5, board=None, burst=False):
    """Executa um cenário, captura a janela e grava CSV/JSON com as métricas."""
    _validate_run_args(duration_s, settle_s, speed_rad_s, position_rad, scenario)
    overrides = dict(overrides or {})
    _validate_overrides(overrides)
    session, board = _connect(port, baud, synthetic, board)
    capture = None
    payload = None
    burst_settings = None
    try:
        settings = _apply_overrides(session, overrides)
        if burst:
            # A rajada ocupa o enlace; suspender a telemetria de ângulos evita
            # competir com os quadros de 2 kHz. Restaurada no finally.
            burst_settings = settings
            settings = _set_settings(session, replace(settings, telemetry_enabled=0))
        actions = _run_scenario(session, scenario, settings, speed_rad_s, position_rad)
        if burst:
            actions.append(_send(session, "BURST"))
        _drain(session, settle_s)
        stats_start = session.poll().stats
        capture = _capture_window(session, duration_s)
        stats_end = session.poll().stats
        payload = _build_payload(
            label=label, scenario=scenario, synthetic=synthetic,
            port="sintetica" if synthetic else session.state.port,
            duration_s=duration_s, settle_s=settle_s, overrides=overrides,
            settings=settings, actions=actions, capture=capture,
            stats_start=stats_start, stats_end=stats_end, burst=burst,
        )
    finally:
        if burst_settings is not None:
            try:
                _set_settings(session, burst_settings)
            except (OSError, RuntimeError, ValueError):
                pass
        _stop_motor(session)
        session.close()
    if output_dir is not None:
        payload["output_dir"] = str(output_dir)
        _write_capture(output_dir, payload, capture)
    return payload


def _comparison_markdown(report):
    source = "placa sintética (sem serial)" if report["synthetic"] else (
        f"placa real ({report.get('port') or 'porta detectada'})")
    ordering = "decrescente" if report["descending"] else "crescente"
    lines = [
        f"# Benchmark de controle — cenário {report['scenario']}",
        "",
        f"- Fonte: {source}",
        f"- Gerado: {report['generated_utc']}",
        f"- Duração por configuração: {report['duration_s']:g} s "
        f"(estabilização {report['settle_s']:g} s)",
        "- Ajustes aplicados com SET; nada foi gravado na NVS. O último conjunto "
        "comparado continua ativo na placa até o próximo boot.",
        f"- Ordenação: `{report['sort_by']}` ({ordering})",
        "",
        markdown_tables(report["rows"]),
        "",
        "## Como ler",
        "",
        "- **Ruído bruto/filtrado** é o RMS de ruído branco estimado pelas diferenças "
        "sucessivas do ângulo, em mrad; não depende do movimento.",
        "- **Ganho filtro** é 20·log10(bruto/filtrado): quanto maior, mais o filtro "
        "reduz o jitter entre a medida sem filtro e a com filtro.",
        "- **Jitter ω** é o desvio-padrão da velocidade estimada nos quadros de controle.",
        "- **Lacunas** vêm dos timestamps da telemetria; **períodos perdidos** vêm dos "
        "contadores do firmware; **descartes no PC** vêm da fila da sessão.",
        "- Com a roda girando, o ruído bruto inclui o movimento; compare o ruído filtrado "
        "e o ganho do filtro, não o desvio-padrão absoluto do ângulo.",
        "",
    ]
    return "\n".join(lines)


def run_compare(*, configs, scenario, duration_s, settle_s=0.5, port=None, baud=DEFAULT_BAUD,
                synthetic=False, output_dir=None, sort_by=None, descending=False,
                speed_rad_s=20.0, position_rad=0.5, board=None):
    """Executa cada configuração, compara as métricas e grava JSON/Markdown."""
    if not configs:
        raise ValueError("informe ao menos uma configuração para comparar")
    _validate_run_args(duration_s, settle_s, speed_rad_s, position_rad, scenario)
    for config in configs:
        _validate_overrides(dict(config.get("settings") or {}))
    session, board = _connect(port, baud, synthetic, board)
    runs = []
    try:
        for index, config in enumerate(configs):
            label = str(config.get("label") or f"configuração {index + 1}")
            overrides = dict(config.get("settings") or {})
            settings = _apply_overrides(session, overrides)
            actions = _run_scenario(session, scenario, settings, speed_rad_s, position_rad)
            _drain(session, settle_s)
            stats_start = session.poll().stats
            capture = _capture_window(session, duration_s)
            stats_end = session.poll().stats
            payload = _build_payload(
                label=label, scenario=scenario, synthetic=synthetic,
                port="sintetica" if synthetic else session.state.port,
                duration_s=duration_s, settle_s=settle_s, overrides=overrides,
                settings=settings, actions=actions, capture=capture,
                stats_start=stats_start, stats_end=stats_end,
            )
            directory = None
            if output_dir is not None:
                directory = Path(output_dir) / f"{index + 1:02d}_{_slug(label)}"
                payload["output_dir"] = str(directory)
                _write_capture(directory, payload, capture)
            runs.append({
                "label": label,
                "directory": str(directory) if directory is not None else None,
                "settings": payload["settings"],
                "metrics": payload["metrics"],
                "warnings": payload["warnings"],
                "actions": payload["actions"],
            })
            _stop_motor(session)
    finally:
        _stop_motor(session)
        session.close()
    table = comparison_table(runs, sort_by=sort_by, descending=descending)
    report = {
        "schema": SCHEMA,
        "synthetic": synthetic,
        "scenario": scenario,
        "port": None if synthetic else session.state.port,
        "generated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "duration_s": duration_s,
        "settle_s": settle_s,
        "sort_by": table["sort_by"],
        "descending": table["descending"],
        "columns": table["columns"],
        "rows": table["rows"],
        "runs": runs,
    }
    if output_dir is not None:
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / "comparison.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        (output_dir / "comparison.md").write_text(
            _comparison_markdown(report), encoding="utf-8")
        report["output_dir"] = str(output_dir)
    return report


def _slug(label):
    allowed = [character if character.isalnum() or character in "-_" else "_"
               for character in label.strip().lower()]
    slug = "".join(allowed).strip("_")
    return slug or "config"


def _default_output(kind, scenario):
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return Path(".cache") / "bench_control" / f"{kind}_{scenario}_{stamp}"


def _add_common_arguments(parser):
    parser.add_argument("--port", help="Porta serial; sem ela, procura o firmware nas portas USB")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                        help=f"Velocidade serial (padrão: {DEFAULT_BAUD})")
    parser.add_argument("--scenario", choices=SCENARIOS, default="idle",
                        help="Cenário de bancada executado antes da captura")
    parser.add_argument("--duration", type=float, default=5.0,
                        help="Duração da captura em segundos")
    parser.add_argument("--settle", type=float, default=0.5,
                        help="Estabilização descartada antes da captura, em segundos")
    parser.add_argument("--output", type=Path,
                        help="Pasta de saída dos CSV/JSON/Markdown")
    parser.add_argument("--synthetic", action="store_true",
                        help="Usa uma placa sintética; não abre serial")
    parser.add_argument("--speed", type=float, default=20.0,
                        help="Velocidade do cenário spin em rad/s")
    parser.add_argument("--position", type=float, default=0.5,
                        help="Posição do cenário position em rad")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    subparsers = parser.add_subparsers(dest="command", required=True)
    capture_parser = subparsers.add_parser(
        "capture", help="Uma captura por serial e relatório de métricas")
    _add_common_arguments(capture_parser)
    capture_parser.add_argument("--set", action="append", default=[], metavar="CAMPO=VALOR",
                                help="Ajuste aplicado com SET antes do cenário; repita por campo")
    capture_parser.add_argument("--burst", action="store_true",
                                help="Dispara a rajada de 2 kHz por 2 s e grava burst.csv")
    compare_parser = subparsers.add_parser(
        "compare", help="Compara configurações e emite tabela JSON/Markdown")
    _add_common_arguments(compare_parser)
    compare_parser.add_argument("--preset", choices=sorted(PRESETS),
                                help="Conjunto de configurações predefinido")
    compare_parser.add_argument("--config", type=Path,
                                help="JSON com lista de {label, settings}")
    compare_parser.add_argument("--sort-by", default=None,
                                help="Coluna da tabela (padrão: pendulum_filtered_mrad)")
    compare_parser.add_argument("--descending", action="store_true",
                                help="Ordena do maior para o menor")
    args = parser.parse_args(argv)
    if args.baud <= 0:
        parser.error("--baud deve ser positivo")
    try:
        if args.command == "capture":
            overrides = _parse_overrides(args.set)
            output = args.output or _default_output("capture", args.scenario)
            payload = run_capture(
                label=args.scenario, scenario=args.scenario, duration_s=args.duration,
                settle_s=args.settle, overrides=overrides, port=args.port, baud=args.baud,
                synthetic=args.synthetic, output_dir=output, speed_rad_s=args.speed,
                position_rad=args.position, burst=args.burst,
            )
            print(json.dumps(payload, indent=2, ensure_ascii=False))
            print(f"captura gravada em {output}", file=sys.stderr)
            return payload
        configs = _load_configs(args)
        output = args.output or _default_output("comparison", args.scenario)
        report = run_compare(
            configs=configs, scenario=args.scenario, duration_s=args.duration,
            settle_s=args.settle, port=args.port, baud=args.baud,
            synthetic=args.synthetic, output_dir=output, sort_by=args.sort_by,
            descending=args.descending, speed_rad_s=args.speed,
            position_rad=args.position,
        )
        print(markdown_tables(report["rows"]))
        print(f"relatório gravado em {output}", file=sys.stderr)
        return report
    except KeyboardInterrupt:
        parser.exit(1, "Benchmark interrompido; o motor foi desarmado.\n")
    except (OSError, RuntimeError, ValueError, json.JSONDecodeError) as error:
        parser.exit(1, f"Falha no benchmark: {error}\n")


if __name__ == "__main__":
    main()
