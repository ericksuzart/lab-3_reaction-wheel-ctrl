"""Ajustes da bancada e comandos seriais."""

import math
from dataclasses import astuple, dataclass, fields

from .protocol import COMMAND, MSG_COMMAND, SNAPSHOT, frame_message


@dataclass(frozen=True)
class BenchSettings:
    read_mode: str = "ANALOG"
    motor_period_us: int = 5000
    pendulum_period_us: int = 10000
    i2c_hz: int = 400000
    i2c_timeout_ms: int = 20
    oversampling: int = 8
    motor_filter_cutoff_hz: int = 20
    adc_vref_mv: int = 1100
    motor_min_mv: int = 330
    motor_max_mv: int = 2970
    motor_zero_mdeg: int = 0
    motor_reverse: int = 0
    pendulum_min_mv: int = 0
    pendulum_max_mv: int = 3300
    pendulum_zero_mdeg: int = 0
    pendulum_reverse: int = 0
    telemetry_enabled: int = 1
    telemetry_period_ms: int = 5
    filter_type: int = 0
    filter_order: int = 1
    motor_supply_mv: int = 12000
    pendulum_filter_cutoff_hz: int = 10


SETTINGS_FIELDS = tuple(field.name for field in fields(BenchSettings))
SETTING_LIMITS = {
    "motor_period_us": (1000, 1000000),
    "pendulum_period_us": (1000, 1000000),
    "i2c_hz": (10000, 400000),
    "i2c_timeout_ms": (10, 1000),
    "oversampling": (1, 64),
    "motor_filter_cutoff_hz": (1, 1000),
    "adc_vref_mv": (1000, 1200),
    "motor_min_mv": (-500, 4000),
    "motor_max_mv": (1, 4000),
    "motor_zero_mdeg": (0, 359999),
    "motor_reverse": (0, 1),
    "pendulum_min_mv": (-500, 4000),
    "pendulum_max_mv": (1, 4000),
    "pendulum_zero_mdeg": (0, 359999),
    "pendulum_reverse": (0, 1),
    "telemetry_enabled": (0, 1),
    "telemetry_period_ms": (5, 10000),
    "filter_type": (0, 1),
    "filter_order": (1, 64),
    "motor_supply_mv": (12000, 24000),
    "pendulum_filter_cutoff_hz": (1, 1000),
}


def fir_cutoff_is_reachable(order, normalized_cutoff):
    """Verifica o corte pelos limites do FIR Hamming usado no firmware."""
    gains = []
    for design_cutoff in (0.0, 0.5):
        total, response = 0.0, 0.0
        for index in range(order + 1):
            offset = index - order / 2
            argument = 2 * design_cutoff * offset
            sinc = math.sin(math.pi * argument) / (math.pi * argument) if argument else 1.0
            weight = (0.54 - 0.46 * math.cos(math.tau * index / order)) * sinc
            total += weight
            response += weight * math.cos(math.tau * normalized_cutoff * offset)
        gains.append(abs(response / total))
    target = 1 / math.sqrt(2)
    return gains[0] <= target + 1e-10 and gains[1] >= target - 1e-10


def validate_settings(settings):
    if settings.read_mode not in ("ANALOG", "I2C"):
        raise ValueError("Modo de leitura inválido")
    for name, (lower, upper) in SETTING_LIMITS.items():
        value = getattr(settings, name)
        if type(value) is not int or not lower <= value <= upper:
            raise ValueError(f"{name}: valor deve estar entre {lower} e {upper}")
    for name in ("motor", "pendulum"):
        if getattr(settings, f"{name}_min_mv") >= getattr(settings, f"{name}_max_mv"):
            raise ValueError(f"{name}: tensão mínima deve ser menor que a máxima")
    if settings.filter_type == 0 and settings.filter_order > 3:
        raise ValueError("IIR: escolha uma ordem entre 1 e 3")
    if settings.filter_type == 1 and settings.filter_order < 2:
        raise ValueError("FIR: escolha uma ordem entre 2 e 64")
    if settings.read_mode == "ANALOG":
        for name, label in (("motor", "motor"), ("pendulum", "haste")):
            cutoff_hz = getattr(settings, f"{name}_filter_cutoff_hz")
            normalized = cutoff_hz * getattr(settings, f"{name}_period_us") / 1e6
            if normalized >= 0.5:
                raise ValueError(f"{label}: o corte deve ser menor que metade da frequência de aquisição")
            if settings.filter_type == 1 and not fir_cutoff_is_reachable(settings.filter_order, normalized):
                location = "no motor" if name == "motor" else "na haste"
                raise ValueError(
                    f"FIR de ordem {settings.filter_order} não atinge {cutoff_hz} Hz "
                    f"{location}; ajuste a ordem, o corte ou o intervalo"
                )


def settings_command(request_id, action, settings=None):
    if type(request_id) is not int or not 0 <= request_id <= 0xFFFFFFFF:
        raise ValueError("Identificador de pedido inválido")
    if action not in ("GET", "SET", "SAVE") or (action == "SET") != (settings is not None):
        raise ValueError("Comando de configuração inválido")
    if settings is not None:
        validate_settings(settings)
    values = astuple(settings or BenchSettings())
    payload = COMMAND.pack(
        request_id, ("GET", "SET", "SAVE").index(action), 0 if values[0] == "ANALOG" else 1, *values[1:]
    )
    return frame_message(MSG_COMMAND, payload)


@dataclass(frozen=True)
class SettingsReply:
    action: str
    request_id: int | None
    status: str
    settings: BenchSettings | None = None


def parse_snapshot(payload):
    if len(payload) != SNAPSHOT.size:
        return None
    request, action, status, mode, *values = SNAPSHOT.unpack(payload)
    if action > 3 or status > 3 or mode > 1 or (action == 3 and status != 0):
        return None
    settings = BenchSettings("ANALOG" if mode == 0 else "I2C", *values)
    if status == 0:
        try:
            validate_settings(settings)
        except ValueError:
            return None
    return SettingsReply(
        ("GET", "SET", "SAVE", "STATUS")[action],
        None if action == 3 else request,
        ("OK", "BUSY", "INVALID", "ERROR")[status],
        settings if status == 0 else None,
    )
