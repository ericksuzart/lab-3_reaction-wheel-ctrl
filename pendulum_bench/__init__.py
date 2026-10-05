"""Protocolo da telemetria dos encoders. Não depende de serial nem de interface gráfica."""

from dataclasses import dataclass, fields
import math


@dataclass(frozen=True)
class TelemetrySample:
    sequence: int
    sample_sequence: int
    time_us: int
    read_mode: str
    pendulum_time_us: int
    pendulum_angle_rad: float
    pendulum_valid: bool
    pendulum_error: int
    pendulum_voltage_mv: int
    motor_time_us: int
    motor_angle_rad: float
    motor_valid: bool
    motor_error: int
    motor_voltage_mv: int
    pendulum_missed_periods: int
    motor_missed_periods: int

    @property
    def pendulum_age_ms(self) -> float:
        return (self.time_us - self.pendulum_time_us) / 1000

    @property
    def motor_age_ms(self) -> float:
        return (self.time_us - self.motor_time_us) / 1000


CSV_COLUMNS = tuple(field.name for field in fields(TelemetrySample))


def parse_line(line: str) -> TelemetrySample | None:
    """Ignora logs, versões desconhecidas e quadros incompletos ou inválidos."""
    values = line.strip().split(",")
    if len(values) != 18 or values[:2] != ["T", "1"] or values[5] not in ("ANALOG", "I2C"):
        return None
    try:
        if values[8] not in ("0", "1") or values[13] not in ("0", "1"):
            return None
        sample = TelemetrySample(
            sequence=int(values[2]),
            sample_sequence=int(values[3]),
            time_us=int(values[4]),
            read_mode=values[5],
            pendulum_time_us=int(values[6]),
            pendulum_angle_rad=float(values[7]),
            pendulum_valid=values[8] == "1",
            pendulum_error=int(values[9]),
            pendulum_voltage_mv=int(values[10]),
            motor_time_us=int(values[11]),
            motor_angle_rad=float(values[12]),
            motor_valid=values[13] == "1",
            motor_error=int(values[14]),
            motor_voltage_mv=int(values[15]),
            pendulum_missed_periods=int(values[16]),
            motor_missed_periods=int(values[17]),
        )
    except ValueError:
        return None
    counters = (sample.sequence, sample.sample_sequence, sample.pendulum_missed_periods, sample.motor_missed_periods)
    if any(value < 0 or value > 0xFFFFFFFF for value in counters):
        return None
    if not (0 <= sample.pendulum_time_us <= sample.time_us and 0 <= sample.motor_time_us <= sample.time_us):
        return None
    for angle_rad in (sample.pendulum_angle_rad, sample.motor_angle_rad):
        if not math.isfinite(angle_rad) or not 0 <= angle_rad < math.tau:
            return None
    if sample.pendulum_valid != (sample.pendulum_error == 0) or sample.motor_valid != (sample.motor_error == 0):
        return None
    return sample


@dataclass
class StreamStats:
    received_frames: int = 0
    missing_frames: int = 0
    restarts: int = 0
    previous: TelemetrySample | None = None

    def update(self, sample: TelemetrySample) -> bool:
        """Conta saltos da sequência; um relógio que recua inicia outro ensaio."""
        restarted = self.previous is not None and sample.time_us < self.previous.time_us
        if restarted:
            self.restarts += 1
        elif self.previous is not None:
            gap = (sample.sequence - self.previous.sequence) & 0xFFFFFFFF
            if 1 < gap < 0x80000000:
                self.missing_frames += gap - 1
        self.received_frames += 1
        self.previous = sample
        return restarted
