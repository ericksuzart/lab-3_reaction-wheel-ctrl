"""Ajustes da bancada e comandos seriais."""

import math
from dataclasses import dataclass, fields

from .protocol import (
    CALIBRATION_COMMAND, COMMAND, SET_COMMAND, MSG_COMMAND, SNAPSHOT, frame_message,
)


ACTIONS = ("GET", "SET", "SAVE", "STATUS", "ENABLE", "DISABLE", "CALIBRATE", "HEARTBEAT",
           "MEASURE_RL", "MEASURE_KV", "TEST_DRIVE", "ARM", "SPIN", "MOTOR", "CALIBRATION",
           "BURST")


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
    pendulum_min_mv: int = 330
    pendulum_max_mv: int = 2970
    pendulum_zero_mdeg: int = 0
    pendulum_reverse: int = 0
    telemetry_enabled: int = 1
    telemetry_period_ms: int = 5
    filter_type: int = 0
    filter_order: int = 1
    motor_supply_mv: int = 12000
    pendulum_filter_cutoff_hz: int = 10
    control_period_us: int = 5000
    sample_timeout_us: int = 30000
    sample_skew_us: int = 15000
    pendulum_limit_mdeg: int = 15000
    wheel_limit_mrad_s: int = 100000
    lqr_angle_gain_micro: int = 0
    lqr_pendulum_rate_gain_micro: int = 0
    lqr_wheel_rate_gain_micro: int = 0
    torque_limit_unm: int = 10000
    torque_constant_unm_a: int = 0
    current_limit_ma: int = 250
    motor_voltage_limit_mv: int = 2000
    alignment_voltage_mv: int = 500
    current_kp_milli: int = 1000
    current_ki_milli: int = 100000
    command_timeout_ms: int = 1000
    motor_pole_pairs: int = 0
    motor_resistance_mohm: int = 0
    motor_inductance_d_uh: int = 0
    motor_inductance_q_uh: int = 0
    motor_kv_milli: int = 0
    motor_adc_correction_mv: tuple[int, ...] = (0,) * 31
    pendulum_adc_correction_mv: tuple[int, ...] = (0,) * 31
    motor_rate_cutoff_hz: int = 20
    pendulum_rate_cutoff_hz: int = 10
    balance_adaptation_enabled: int = 0
    balance_adaptation_time_ms: int = 5000
    balance_max_offset_mdeg: int = 2000
    balance_max_rate_mdeg_s: int = 100


SETTINGS_FIELDS = tuple(field.name for field in fields(BenchSettings))
WIRE_SETTINGS_FIELDS = tuple(name for name in SETTINGS_FIELDS if name != "read_mode"
                             and not name.endswith("_adc_correction_mv"))
SETTING_LIMITS = {
    "balance_adaptation_enabled": (0, 1),
    "balance_adaptation_time_ms": (1000, 120000),
    "balance_max_offset_mdeg": (100, 45000),
    "balance_max_rate_mdeg_s": (1, 3000),
    "motor_rate_cutoff_hz": (1, 1000),
    "pendulum_rate_cutoff_hz": (1, 1000),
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
    "telemetry_period_ms": (2, 10000),
    "filter_type": (0, 2),
    "filter_order": (1, 64),
    "motor_supply_mv": (12000, 24000),
    "pendulum_filter_cutoff_hz": (1, 1000),
    "control_period_us": (100, 100000),
    "sample_timeout_us": (2000, 200000),
    "sample_skew_us": (1000, 200000),
    "pendulum_limit_mdeg": (1000, 45000),
    "wheel_limit_mrad_s": (1000, 500000),
    "lqr_angle_gain_micro": (-100000000, 100000000),
    "lqr_pendulum_rate_gain_micro": (-100000000, 100000000),
    "lqr_wheel_rate_gain_micro": (-100000000, 100000000),
    "torque_limit_unm": (1, 1000000),
    "torque_constant_unm_a": (0, 1000000),
    "current_limit_ma": (10, 3000),
    "motor_voltage_limit_mv": (100, 12000),
    "alignment_voltage_mv": (100, 3000),
    "current_kp_milli": (1, 100000),
    "current_ki_milli": (0, 10000000),
    "command_timeout_ms": (100, 10000),
    "motor_pole_pairs": (0, 64),
    "motor_resistance_mohm": (0, 1000000),
    "motor_inductance_d_uh": (0, 1000000),
    "motor_inductance_q_uh": (0, 1000000),
    "motor_kv_milli": (0, 10000000),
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


def minimum_fir_order(normalized_cutoff):
    """Menor ordem FIR Hamming que atinge a meia potência no corte pedido.

    A mesma ordem vale para os dois encoders, então o chamador usa o maior dos
    dois mínimos. Devolve 64 quando nem a ordem máxima alcança o corte; a
    validação recusa a configuração e explica o motivo.
    """
    for order in range(2, 65):
        if fir_cutoff_is_reachable(order, normalized_cutoff):
            return order
    return 64


def validate_settings(settings):
    if settings.read_mode not in ("ANALOG", "I2C"):
        raise ValueError("Modo de leitura inválido")
    for name, (lower, upper) in SETTING_LIMITS.items():
        value = getattr(settings, name)
        if type(value) is not int or not lower <= value <= upper:
            raise ValueError(f"{name}: valor deve estar entre {lower} e {upper}")
    if settings.motor_voltage_limit_mv > settings.motor_supply_mv / 2:
        raise ValueError("Limite do FOC deve ser no máximo metade da tensão da fonte")
    if settings.alignment_voltage_mv > settings.motor_voltage_limit_mv:
        raise ValueError("Tensão de alinhamento deve respeitar o limite do FOC")
    for name in ("motor", "pendulum"):
        if getattr(settings, f"{name}_min_mv") >= getattr(settings, f"{name}_max_mv"):
            raise ValueError(f"{name}: tensão mínima deve ser menor que a máxima")
        corrections = getattr(settings, f"{name}_adc_correction_mv")
        if (len(corrections) != 31 or any(type(value) is not int or not -120 <= value <= 120
                                         for value in corrections)):
            raise ValueError(f"{name}: tabela ADC deve conter 31 correções entre −120 e 120 mV")
        minimum_mv = getattr(settings, f"{name}_min_mv")
        span_mv = getattr(settings, f"{name}_max_mv") - minimum_mv
        knots = [minimum_mv + span_mv * index / 32 + correction
                 for index, correction in enumerate((0, *corrections, 0))]
        if any(upper <= lower for lower, upper in zip(knots, knots[1:])):
            raise ValueError(f"{name}: tabela ADC deve ter tensões crescentes")
    if settings.filter_type == 0 and settings.filter_order > 3:
        raise ValueError("IIR: escolha uma ordem entre 1 e 3")
    if settings.filter_type == 1 and settings.filter_order < 2:
        raise ValueError("FIR: escolha uma ordem entre 2 e 64")
    if settings.filter_type == 2 and not 1 <= settings.filter_order <= 64:
        raise ValueError("Sem filtro: escolha uma ordem entre 1 e 64 (ignorada) ou deixe 1")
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


def calibration_command(request_id, encoder, mode, action):
    """Monta o comando de calibração do encoder para o firmware.

    A ação é 0 (cancelar), 1 (iniciar) ou 2 (concluir a coleta atual). A
    calibração só aplica os ajustes na RAM; gravar na NVS é exclusivamente o
    comando SAVE do botão de gravação.
    """
    if type(request_id) is not int or not 0 <= request_id <= 0xFFFFFFFF:
        raise ValueError("Identificador de pedido inválido")
    if encoder not in (0, 1) or mode not in (0, 1):
        raise ValueError("Encoder ou modo de calibração inválido")
    if action not in (0, 1, 2):
        raise ValueError("Ação da calibração inválida")
    payload = CALIBRATION_COMMAND.pack(request_id, ACTIONS.index("CALIBRATION"), encoder, mode,
                                       action)
    return frame_message(MSG_COMMAND, payload)


def settings_command(request_id, action, settings=None):
    if type(request_id) is not int or not 0 <= request_id <= 0xFFFFFFFF:
        raise ValueError("Identificador de pedido inválido")
    if (action not in ACTIONS or action in ("STATUS", "MOTOR", "CALIBRATION")
            or (action == "SET") != (settings is not None)):
        raise ValueError("Comando de configuração inválido")
    action_id = ACTIONS.index(action)
    if settings is None:
        payload = COMMAND.pack(request_id, action_id)
    else:
        validate_settings(settings)
        payload = SET_COMMAND.pack(request_id, action_id, int(settings.read_mode == "I2C"),
                                   *(getattr(settings, name) for name in WIRE_SETTINGS_FIELDS),
                                   *settings.motor_adc_correction_mv, *settings.pendulum_adc_correction_mv)
    return frame_message(MSG_COMMAND, payload)


@dataclass(frozen=True)
class SettingsReply:
    action: str
    request_id: int | None
    status: str
    settings: BenchSettings | None = None


def settings_from_values(mode, values):
    """Ordem única dos ajustes numéricos e das duas tabelas no protocolo."""
    count = len(WIRE_SETTINGS_FIELDS)
    return BenchSettings(mode, **dict(zip(WIRE_SETTINGS_FIELDS, values[:count])),
                         motor_adc_correction_mv=tuple(values[count:count + 31]),
                         pendulum_adc_correction_mv=tuple(values[count + 31:count + 62]))


def parse_snapshot(payload):
    if len(payload) != SNAPSHOT.size:
        return None
    request, action, status, mode, *values = SNAPSHOT.unpack(payload)
    if action >= len(ACTIONS) or status > 3 or mode > 1 or (action == 3 and status != 0):
        return None
    settings = settings_from_values("ANALOG" if mode == 0 else "I2C", values)
    if status == 0:
        try:
            validate_settings(settings)
        except ValueError:
            return None
    return SettingsReply(
        ACTIONS[action],
        None if action == 3 else request,
        ("OK", "BUSY", "INVALID", "ERROR")[status],
        settings if status == 0 else None,
    )
