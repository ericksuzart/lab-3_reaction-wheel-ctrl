"""Ajustes da bancada em unidades de formulário.

Este módulo centraliza rótulos, escalas, passos e grupos usados pela interface.
Os valores do formulário ficam em unidades de exibição; o protocolo continua
usando microssegundos, milivolts e milésimos de grau.
"""

import math
from collections.abc import Mapping
from dataclasses import replace

from .settings import SETTING_LIMITS, SETTINGS_FIELDS, BenchSettings, validate_settings


__all__ = [
    "ADC_CURVE_FIELDS",
    "CHECKBOX_SETTINGS",
    "DRIVER_SETTINGS",
    "FILTER_TYPE_LABELS",
    "LQR_SETTINGS",
    "MOTOR_SETTINGS",
    "READ_MODE_LABELS",
    "SETTING_LABELS",
    "SETTING_LIMITS",
    "SETTING_SCALES",
    "SETTING_STEPS",
    "SNAPSHOT_MISSING_MESSAGE",
    "SnapshotUnavailableError",
    "form_to_settings",
    "settings_to_form",
]

SNAPSHOT_MISSING_MESSAGE = "Ajustes ativos ainda não recebidos; recarregue a placa antes de editar."
ADC_CURVE_FIELDS = ("motor_adc_correction_mv", "pendulum_adc_correction_mv")
CHECKBOX_SETTINGS = ("motor_reverse", "pendulum_reverse", "telemetry_enabled", "balance_adaptation_enabled")
READ_MODE_LABELS = {"Analógico": "ANALOG", "I2C": "I2C"}
FILTER_TYPE_LABELS = {"IIR · Butterworth": 0, "FIR · Hamming": 1, "Sem filtro": 2}

SETTING_LABELS = {
    "read_mode": "Leitura do ângulo",
    "motor_period_us": "Intervalo do motor (ms)",
    "pendulum_period_us": "Intervalo da haste (ms)",
    "i2c_hz": "Velocidade I2C (kHz)",
    "i2c_timeout_ms": "I2C: timeout (ms)",
    "oversampling": "Conversões ADC por amostra",
    "motor_filter_cutoff_hz": "Corte do motor (Hz)",
    "adc_vref_mv": "Referência ADC de reserva (V)",
    "motor_min_mv": "ADC a 0° (V)",
    "motor_max_mv": "ADC a 360° (V)",
    "motor_zero_mdeg": "Zero do ângulo (°)",
    "motor_reverse": "Inverter sentido",
    "pendulum_min_mv": "ADC a 0° (V)",
    "pendulum_max_mv": "ADC a 360° (V)",
    "pendulum_zero_mdeg": "Zero do ângulo (°)",
    "pendulum_reverse": "Inverter sentido",
    "telemetry_enabled": "Enviar leituras pela serial",
    "telemetry_period_ms": "Intervalo de envio (ms)",
    "filter_type": "Tipo de filtro",
    "filter_order": "Ordem",
    "motor_supply_mv": "Tensão da fonte do motor (V)",
    "pendulum_filter_cutoff_hz": "Corte da haste (Hz)",
    "control_period_us": "Período do LQR (ms)",
    "sample_timeout_us": "Idade máxima da amostra (ms)",
    "sample_skew_us": "Diferença máxima entre sensores (ms)",
    "pendulum_limit_mdeg": "Ângulo máximo da haste (°)",
    "wheel_limit_mrad_s": "Velocidade máxima da roda (rad/s)",
    "lqr_angle_gain_micro": "Ganho do ângulo (N·m/rad)",
    "lqr_pendulum_rate_gain_micro": "Ganho da velocidade da haste (N·m·s/rad)",
    "lqr_wheel_rate_gain_micro": "Ganho da velocidade da roda (N·m·s/rad)",
    "torque_limit_unm": "Teto de torque do motor (N·m)",
    "torque_constant_unm_a": "Constante de torque Kt (N·m/A)",
    "current_limit_ma": "Limite de corrente de fase (A)",
    "motor_voltage_limit_mv": "Limite de tensão de fase (V de pico)",
    "alignment_voltage_mv": "Tensão de alinhamento (V)",
    "current_kp_milli": "PI de corrente: Kp (V/A)",
    "current_ki_milli": "PI de corrente: Ki (V/A/s)",
    "command_timeout_ms": "Timeout da conexão (ms)",
    "motor_pole_pairs": "Pares de polos identificados",
    "motor_resistance_mohm": "Resistência de fase (Ω)",
    "motor_inductance_d_uh": "Indutância d (mH)",
    "motor_inductance_q_uh": "Indutância q (mH)",
    "motor_kv_milli": "KV em relação a Vq (rpm/V)",
    "motor_adc_correction_mv": "Curva ADC do motor (31 correções)",
    "pendulum_adc_correction_mv": "Curva ADC da haste (31 correções)",
    "motor_rate_cutoff_hz": "Filtro de velocidade do motor (Hz)",
    "pendulum_rate_cutoff_hz": "Filtro de velocidade da haste (Hz)",
    "balance_adaptation_enabled": "Ajustar equilíbrio para reduzir a rotação da roda",
    "balance_adaptation_time_ms": "Tempo de compensação do giro (s)",
    "balance_max_offset_mdeg": "Deslocamento máximo do equilíbrio (°)",
    "balance_max_rate_mdeg_s": "Velocidade máxima do ajuste (°/s)",
}

# A interface usa ms, V, A, ° e Ω; o protocolo conserva us, mV e milésimos.
SETTING_SCALES = {
    "motor_period_us": 1000,
    "pendulum_period_us": 1000,
    "i2c_hz": 1000,
    "i2c_timeout_ms": 1,
    "oversampling": 1,
    "motor_filter_cutoff_hz": 1,
    "adc_vref_mv": 1000,
    "motor_min_mv": 1000,
    "motor_max_mv": 1000,
    "motor_zero_mdeg": 1000,
    "pendulum_min_mv": 1000,
    "pendulum_max_mv": 1000,
    "pendulum_zero_mdeg": 1000,
    "telemetry_period_ms": 1,
    "filter_order": 1,
    "motor_supply_mv": 1000,
    "pendulum_filter_cutoff_hz": 1,
    "control_period_us": 1000,
    "sample_timeout_us": 1000,
    "sample_skew_us": 1000,
    "pendulum_limit_mdeg": 1000,
    "wheel_limit_mrad_s": 1000,
    "lqr_angle_gain_micro": 1000000,
    "lqr_pendulum_rate_gain_micro": 1000000,
    "lqr_wheel_rate_gain_micro": 1000000,
    "torque_limit_unm": 1000000,
    "torque_constant_unm_a": 1000000,
    "current_limit_ma": 1000,
    "motor_voltage_limit_mv": 1000,
    "alignment_voltage_mv": 1000,
    "current_kp_milli": 1000,
    "current_ki_milli": 1000,
    "command_timeout_ms": 1,
    "motor_pole_pairs": 1,
    "motor_resistance_mohm": 1000,
    "motor_inductance_d_uh": 1000,
    "motor_inductance_q_uh": 1000,
    "motor_kv_milli": 1000,
    "motor_rate_cutoff_hz": 1,
    "pendulum_rate_cutoff_hz": 1,
    "balance_adaptation_time_ms": 1000,
    "balance_max_offset_mdeg": 1000,
    "balance_max_rate_mdeg_s": 1000,
}

# Passos em unidades de exibição, compatíveis com a resolução dos ensaios.
SETTING_STEPS = {
    "motor_period_us": 0.1,
    "pendulum_period_us": 0.1,
    "i2c_hz": 10,
    "i2c_timeout_ms": 1,
    "oversampling": 1,
    "motor_filter_cutoff_hz": 1,
    "adc_vref_mv": 0.001,
    "motor_min_mv": 0.01,
    "motor_max_mv": 0.01,
    "motor_zero_mdeg": 0.01,
    "pendulum_min_mv": 0.01,
    "pendulum_max_mv": 0.01,
    "pendulum_zero_mdeg": 0.01,
    "telemetry_period_ms": 1,
    "filter_order": 1,
    "motor_supply_mv": 0.1,
    "pendulum_filter_cutoff_hz": 1,
    "control_period_us": 0.1,
    "sample_timeout_us": 0.1,
    "sample_skew_us": 0.1,
    "pendulum_limit_mdeg": 0.1,
    "wheel_limit_mrad_s": 0.1,
    "lqr_angle_gain_micro": 0.0001,
    "lqr_pendulum_rate_gain_micro": 0.0001,
    "lqr_wheel_rate_gain_micro": 0.0001,
    "torque_limit_unm": 0.0001,
    "torque_constant_unm_a": 0.0001,
    "current_limit_ma": 0.01,
    "motor_voltage_limit_mv": 0.01,
    "alignment_voltage_mv": 0.01,
    "current_kp_milli": 0.01,
    "current_ki_milli": 0.1,
    "command_timeout_ms": 10,
    "motor_pole_pairs": 1,
    "motor_resistance_mohm": 0.001,
    "motor_inductance_d_uh": 0.001,
    "motor_inductance_q_uh": 0.001,
    "motor_kv_milli": 0.01,
    "motor_rate_cutoff_hz": 1,
    "pendulum_rate_cutoff_hz": 1,
    "balance_adaptation_time_ms": 0.1,
    "balance_max_offset_mdeg": 0.01,
    "balance_max_rate_mdeg_s": 0.001,
}

DRIVER_SETTINGS = (
    "sample_timeout_us",
    "current_limit_ma",
    "motor_voltage_limit_mv",
    "alignment_voltage_mv",
    "current_kp_milli",
    "current_ki_milli",
    "torque_constant_unm_a",
    "torque_limit_unm",
)
LQR_SETTINGS = (
    "control_period_us",
    "lqr_angle_gain_micro",
    "lqr_pendulum_rate_gain_micro",
    "lqr_wheel_rate_gain_micro",
    "pendulum_limit_mdeg",
    "wheel_limit_mrad_s",
    "sample_skew_us",
    "command_timeout_ms",
)
MOTOR_SETTINGS = (
    "motor_pole_pairs",
    "motor_resistance_mohm",
    "motor_inductance_d_uh",
    "motor_inductance_q_uh",
    "motor_kv_milli",
)

class SnapshotUnavailableError(ValueError):
    """Indica que o formulário foi aberto antes de receber os ajustes confirmados."""


def _label_for(name, labels, value):
    for label, candidate in labels.items():
        if candidate == value:
            return label
    raise ValueError(f"{SETTING_LABELS[name]}: opção inválida")


def _decode_choice(name, labels, value):
    if isinstance(value, str) and value in labels:
        return labels[value]
    if isinstance(value, str) and value in labels.values():
        return value
    if type(value) is int and value in labels.values():
        return value
    raise ValueError(f"{SETTING_LABELS[name]}: opção inválida")


def _decode_flag(name, value):
    if isinstance(value, bool):
        return int(value)
    if type(value) is int and value in (0, 1):
        return value
    raise ValueError(f"{SETTING_LABELS[name]}: informe sim ou não")


def _decode_number(name, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{SETTING_LABELS[name]}: informe um valor numérico")
    if not math.isfinite(value):
        raise ValueError(f"{SETTING_LABELS[name]}: informe um valor finito")
    return int(round(value * SETTING_SCALES[name]))


def _decode_curve(name, value):
    if not isinstance(value, (list, tuple)) or len(value) != 31:
        raise ValueError(f"{SETTING_LABELS[name]}: informe 31 correções")
    for correction in value:
        if isinstance(correction, bool) or type(correction) is not int:
            raise ValueError(f"{SETTING_LABELS[name]}: use correções inteiras em mV")
    return tuple(value)


def settings_to_form(settings):
    """Converte ajustes confirmados para valores de formulário."""
    if settings is None:
        raise SnapshotUnavailableError(SNAPSHOT_MISSING_MESSAGE)
    if not isinstance(settings, BenchSettings):
        raise ValueError("Ajustes ativos inválidos.")
    form = {}
    for name in SETTINGS_FIELDS:
        value = getattr(settings, name)
        if name == "read_mode":
            form[name] = _label_for(name, READ_MODE_LABELS, value)
        elif name == "filter_type":
            form[name] = _label_for(name, FILTER_TYPE_LABELS, value)
        elif name in CHECKBOX_SETTINGS:
            form[name] = bool(value)
        elif name in ADC_CURVE_FIELDS:
            form[name] = tuple(value)
        else:
            scale = SETTING_SCALES[name]
            form[name] = value if scale == 1 else value / scale
    return form


def form_to_settings(form, base=None):
    """Aplica o formulário sobre ajustes confirmados e valida o resultado."""
    if base is None:
        raise SnapshotUnavailableError(SNAPSHOT_MISSING_MESSAGE)
    if not isinstance(base, BenchSettings):
        raise ValueError("Ajustes base inválidos.")
    if not isinstance(form, Mapping):
        raise ValueError("Formulário de ajustes inválido.")
    values = {}
    for name in SETTINGS_FIELDS:
        if name not in form:
            values[name] = getattr(base, name)
            continue
        value = form[name]
        if name == "read_mode":
            values[name] = _decode_choice(name, READ_MODE_LABELS, value)
        elif name == "filter_type":
            values[name] = _decode_choice(name, FILTER_TYPE_LABELS, value)
        elif name in CHECKBOX_SETTINGS:
            values[name] = _decode_flag(name, value)
        elif name in ADC_CURVE_FIELDS:
            values[name] = _decode_curve(name, value)
        else:
            values[name] = _decode_number(name, value)
    # Quando a interface omite balance_max_offset_mdeg mas altera o limite da
    # haste, o deslocamento máximo acompanha o novo limite sem sobrescrever um
    # valor vindo da placa (ou explícito no formulário) quando nada mudou.
    if (
        "balance_max_offset_mdeg" not in form
        and "pendulum_limit_mdeg" in form
        and values["pendulum_limit_mdeg"] != base.pendulum_limit_mdeg
    ):
        values["balance_max_offset_mdeg"] = values["pendulum_limit_mdeg"]
    settings = replace(base, **values)
    validate_settings(settings)
    return settings
