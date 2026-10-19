"""Protocolo da telemetria dos encoders. Não depende de serial nem de interface gráfica."""

from dataclasses import dataclass, fields
import math

from .protocol import TELEMETRY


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
    pendulum_raw_angle_rad: float | None = None
    motor_raw_angle_rad: float | None = None
    pendulum_i2c_time_us: int = 0
    pendulum_i2c_angle_rad: float = 0.0
    pendulum_i2c_valid: bool = False
    pendulum_i2c_error: int = 0x103
    motor_i2c_time_us: int = 0
    motor_i2c_angle_rad: float = 0.0
    motor_i2c_valid: bool = False
    motor_i2c_error: int = 0x103
    pendulum_i2c_magnet_status: int = -1
    motor_i2c_magnet_status: int = -1

    @property
    def pendulum_age_ms(self) -> float:
        return (self.time_us - self.pendulum_time_us) / 1000

    @property
    def motor_age_ms(self) -> float:
        return (self.time_us - self.motor_time_us) / 1000


CSV_COLUMNS = tuple(field.name for field in fields(TelemetrySample))


def valid_sample(sample):
    counters = (sample.sequence, sample.sample_sequence, sample.pendulum_missed_periods, sample.motor_missed_periods)
    if any(value < 0 or value > 0xFFFFFFFF for value in counters):
        return False
    if not (0 <= sample.pendulum_time_us <= sample.time_us and 0 <= sample.motor_time_us <= sample.time_us):
        return False
    for angle_rad in (sample.pendulum_angle_rad, sample.motor_angle_rad):
        if not math.isfinite(angle_rad) or not 0 <= angle_rad < math.tau:
            return False
    if sample.pendulum_valid != (sample.pendulum_error == 0) or sample.motor_valid != (sample.motor_error == 0):
        return False
    for name in ("pendulum", "motor"):
        if not 0 <= getattr(sample, f"{name}_i2c_time_us") <= sample.time_us:
            return False
        angle = getattr(sample, f"{name}_i2c_angle_rad")
        if not math.isfinite(angle) or not 0 <= angle < math.tau:
            return False
        if getattr(sample, f"{name}_i2c_valid") != (getattr(sample, f"{name}_i2c_error") == 0):
            return False
        status = getattr(sample, f"{name}_i2c_magnet_status")
        if not -1 <= status <= 255:
            return False
        if getattr(sample, f"{name}_i2c_valid") and (status < 0 or not status & 0x20):
            return False
    return all(
        value is None or (math.isfinite(value) and 0 <= value < math.tau)
        for value in (sample.pendulum_raw_angle_rad, sample.motor_raw_angle_rad)
    )


def parse_telemetry(payload):
    if len(payload) != TELEMETRY.size:
        return None
    values = TELEMETRY.unpack(payload)
    seq, sample_seq, time_us, mode = values[:4]
    pt, pa, pr, pv, pe, pmv, pit, pia, piv, pie, ps = values[4:15]
    mt, ma, mr, mv, me, mmv, mit, mia, miv, mie, ms = values[15:26]
    plost, mlost = values[26:]
    if mode not in (0, 1) or any(value not in (0, 1) for value in (pv, mv, piv, miv)) or time_us > 0x7FFFFFFFFFFFFFFF:
        return None
    sample = TelemetrySample(
        seq,
        sample_seq,
        time_us,
        "ANALOG" if mode == 0 else "I2C",
        pt,
        pa / 1e6,
        bool(pv),
        pe,
        pmv,
        mt,
        ma / 1e6,
        bool(mv),
        me,
        mmv,
        plost,
        mlost,
        pr / 1e6,
        mr / 1e6,
        pit,
        pia / 1e6,
        bool(piv),
        pie,
        mit,
        mia / 1e6,
        bool(miv),
        mie,
        ps,
        ms,
    )
    return sample if valid_sample(sample) else None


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
