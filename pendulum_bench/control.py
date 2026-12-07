"""Estado do controle e resultados dos ensaios executados pelo ESP32."""

from dataclasses import dataclass

from .protocol import (
    BALANCE, CALIBRATION, CONTROL, CURRENT_SENSE, INDUCTANCE, MOTOR, MOTOR_DIAGNOSTIC,
    MOTOR_DRIVE,
)
from .telemetry_bp import BurstTelemetry


@dataclass(frozen=True)
class BalanceStatus:
    time_us: int
    reference_urad: int
    validated_reference_urad: int
    wheel_mean_urad_s: int
    wheel_rms_urad_s: int
    phase: int
    save_state: int
    save_error: int


def parse_balance(payload):
    if len(payload) != BALANCE.size:
        return None
    value = BalanceStatus(*BALANCE.unpack(payload))
    if value.phase > 5 or value.save_state > 4 or abs(value.reference_urad) > 100000 or value.wheel_rms_urad_s < 0:
        return None
    return value


CALIBRATION_STATES = ("ociosa", "coletando", "pronta", "aplicada", "erro")
# Espelha ESP_ERR_INVALID_RESPONSE do firmware: cobertura insuficiente/curva rejeitada.
ESP_ERR_INVALID_RESPONSE = 0x108
CALIBRATION_ENCODERS = ("motor", "haste")
CALIBRATION_MODES = ("volta completa", "refino central")


@dataclass(frozen=True)
class CalibrationStatus:
    """Estado e progresso publicados pelo firmware durante a calibração."""

    time_us: int
    encoder: int
    mode: int
    state: int
    progress: int
    coverage_deg: int
    samples: int
    error: int


def parse_calibration(payload):
    if len(payload) != CALIBRATION.size:
        return None
    status = CalibrationStatus(*CALIBRATION.unpack(payload))
    if (status.encoder >= len(CALIBRATION_ENCODERS) or status.mode >= len(CALIBRATION_MODES)
            or status.state >= len(CALIBRATION_STATES) or status.progress > 100
            or status.coverage_deg > 360):
        return None
    return status


def calibration_text(status):
    """Resumo curto do estado da calibração para a bancada."""
    encoder = "do motor" if status.encoder == 0 else "da haste"
    mode = CALIBRATION_MODES[status.mode]
    if status.state == 1:
        return (f"Coletando {mode} do encoder {encoder}: {status.progress}% · "
                f"{status.coverage_deg}° · {status.samples} amostras")
    if status.state == 2:
        return "Coleta concluída; aplicando o conjunto calculado."
    if status.state == 3:
        return (f"Calibração ({mode}) do encoder {encoder} aplicada: "
                f"{status.coverage_deg}° · {status.samples} amostras.")
    if status.state == 4:
        if status.error == ESP_ERR_INVALID_RESPONSE:
            return (f"Calibração do encoder {encoder} recusada: cobertura insuficiente "
                    "para concluir ou curva rejeitada; refaça a varredura.")
        return f"Calibração do encoder {encoder} falhou: erro 0x{status.error:x}."
    return "Calibração ociosa."


FAULT_LABELS = (
    "sem falha", "amostra inválida", "amostra antiga", "sensores fora de sincronia",
    "intervalo inválido entre amostras", "haste fora do limite", "roda acima do limite",
    "falha do driver", "conexão sem resposta", "atraso do controle",
)
STAGE_LABELS = (
    "medindo offsets de corrente", "parado", "alinhando rotor", "medindo polos: ida",
    "medindo polos: volta", "alinhamento concluído", "medindo resistência",
    "medindo indutância d", "medindo indutância q", "medindo KV", "ensaio concluído",
    "ensaio falhou", "ensaio cancelado", "testando acionamento sem encoder", "teste de acionamento concluído",
    "girando para calibrar o encoder", "giro de calibração concluído",
)

MOTOR_FAULT_LABELS = (
    "sem falha", "driver ainda não preparado", "amostra do motor inválida",
    "amostra do motor antiga ou com timestamp futuro", "intervalo entre amostras inválido",
    "ciclo do FOC fora do prazo", "velocidade da roda acima do limite", "falha na leitura de corrente",
    "corrente de fase acima do limite", "falha ao aplicar PWM", "deslocamento incompatível com polos",
    "rotor se moveu durante R/L", "corrente insuficiente para medir resistência",
    "transitório inválido para medir indutância", "velocidade não estabilizou no ensaio de KV",
    "sinal insuficiente para estimar KV",
    "encoder: falha ao ler CONF por I2C", "encoder: falha ao configurar OUT",
    "encoder: falha ao confirmar OUT", "encoder: OUT ainda está estabilizando",
    "encoder: falha na conversão ou calibração ADC", "encoder: tensão OUT fora da faixa calibrada",
    "encoder: ADC saturado", "encoder: falha ao ler STATUS/ANGLE por I2C",
    "encoder: ímã não detectado",
    "resposta das correntes de fase incompatível; confira alimentação, fases e polaridade",
    "EN da ponte não confirmou o nível solicitado",
    "o motor não completou a volta de calibração do encoder",
)


@dataclass(frozen=True)
class ControlStatus:
    time_us: int
    enabled: int
    calibrating: int
    calibrated: int
    state_ready: int
    fault: int
    driver_error: int
    pendulum_angle_urad: int
    pendulum_speed_urad_s: int
    wheel_speed_urad_s: int
    torque_unm: int
    target_current_ma: int
    current_d_ma: int
    current_q_ma: int
    missed_periods: int


@dataclass(frozen=True)
class BurstSample:
    """Uma amostra da rajada de alta taxa enviada pelo tick do FOC."""

    sequence: int
    time_us: int
    current_q_ma: int
    speed_mrad_s: int
    torque_unm: int


def parse_burst(payload):
    if len(payload) != BurstTelemetry.BYTES_LENGTH:
        return None
    # O codec gerado impõe as larguras; a sequência precisa avançar (ou reiniciar em 1).
    message = BurstTelemetry()
    message.decode(payload)
    if message.sequence == 0:
        return None
    return BurstSample(message.sequence, message.time_us, message.current_q_ma,
                       message.speed_mrad_s, message.torque_unm)


@dataclass(frozen=True)
class MotorResult:
    time_us: int
    stage: int
    progress: int
    error: int
    pole_pairs: int
    resistance_mohm: int
    inductance_d_uh: int
    inductance_q_uh: int
    kv_milli: int
    torque_constant_unm_a: int


def parse_control(payload):
    if len(payload) != CONTROL.size:
        return None
    status = ControlStatus(*CONTROL.unpack(payload))
    if any(value not in (0, 1) for value in (
        status.enabled, status.calibrating, status.calibrated, status.state_ready
    )) or status.fault >= len(FAULT_LABELS):
        return None
    return status


def parse_motor(payload):
    if len(payload) != MOTOR.size:
        return None
    result = MotorResult(*MOTOR.unpack(payload))
    if result.stage >= len(STAGE_LABELS) or result.progress > 100 or any(value < 0 for value in (
        result.pole_pairs, result.resistance_mohm, result.inductance_d_uh,
        result.inductance_q_uh, result.kv_milli, result.torque_constant_unm_a,
    )):
        return None
    return result


@dataclass(frozen=True)
class MotorDiagnostic:
    time_us: int
    fault: int
    stage: int
    error: int
    sample_age_us: int
    sample_interval_us: int
    control_interval_us: int
    sample_limit_us: int
    currents_valid: int
    phase_a_ua: int
    phase_b_ua: int
    phase_c_ua: int
    current_limit_ua: int


def parse_motor_diagnostic(payload):
    if len(payload) != MOTOR_DIAGNOSTIC.size:
        return None
    diagnostic = MotorDiagnostic(*MOTOR_DIAGNOSTIC.unpack(payload))
    if (diagnostic.fault >= len(MOTOR_FAULT_LABELS) or diagnostic.stage >= len(STAGE_LABELS)
            or diagnostic.currents_valid not in (0, 1)
            or diagnostic.sample_limit_us < 0 or diagnostic.current_limit_ua < 0):
        return None
    return diagnostic


def motor_diagnostic_text(diagnostic):
    reason = MOTOR_FAULT_LABELS[diagnostic.fault]
    stage = STAGE_LABELS[diagnostic.stage]
    text = "Driver: sem falha registrada." if diagnostic.fault == 0 else (
        f"Driver: {reason} · etapa: {stage} · erro 0x{diagnostic.error:x}\n"
        f"Amostra: idade {diagnostic.sample_age_us / 1000:.3f} ms · "
        f"intervalo {diagnostic.sample_interval_us / 1000:.3f} ms · "
        f"limite {diagnostic.sample_limit_us / 1000:.3f} ms · "
        f"ciclo FOC {diagnostic.control_interval_us / 1000:.3f} ms"
    )
    if diagnostic.currents_valid:
        peak_ua = max(abs(value) for value in (
            diagnostic.phase_a_ua, diagnostic.phase_b_ua, diagnostic.phase_c_ua
        ))
        alignment = diagnostic.fault == 25
        label = ("Correntes médias do alinhamento" if alignment else
                 ("Correntes no disparo" if diagnostic.fault else "Correntes de fase"))
        peak_label = "maior média em módulo" if alignment else "pico"
        text += (
            f"\n{label} A/B/C: {diagnostic.phase_a_ua / 1e6:.4f} / "
            f"{diagnostic.phase_b_ua / 1e6:.4f} / {diagnostic.phase_c_ua / 1e6:.4f} A · "
            f"{peak_label} {peak_ua / 1e6:.4f} A · limite {diagnostic.current_limit_ua / 1e6:.4f} A"
        )
    else:
        text += "\nCorrentes de fase não foram concluídas neste ciclo."
    return text


@dataclass(frozen=True)
class MotorDriveDiagnostic:
    time_us: int
    enable_requested: int
    enable_level: int
    duty_a: int
    duty_b: int
    duty_c: int
    voltage_d_mv: int
    voltage_q_mv: int
    previous_sample_time_us: int
    previous_angle_urad: int
    sample_angle_urad: int
    speed_urad_s: int
    sample_valid: int


@dataclass(frozen=True)
class CurrentSenseDiagnostic:
    time_us: int
    currents_valid: int
    adc_voltage_a_mv: int
    adc_voltage_b_mv: int
    offset_a_mv: int
    offset_b_mv: int


def parse_current_sense(payload):
    if len(payload) != CURRENT_SENSE.size:
        return None
    diagnostic = CurrentSenseDiagnostic(*CURRENT_SENSE.unpack(payload))
    if (diagnostic.currents_valid not in (0, 1)
            or any(not -1 <= value <= 5000 for value in (
                diagnostic.adc_voltage_a_mv, diagnostic.adc_voltage_b_mv,
                diagnostic.offset_a_mv, diagnostic.offset_b_mv))):
        return None
    return diagnostic


def current_sense_text(diagnostic):
    state = "leitura completa" if diagnostic.currents_valid else "leitura incompleta / offsets em preparo"
    return (
        f"ADC de corrente A/B: {diagnostic.adc_voltage_a_mv} / {diagnostic.adc_voltage_b_mv} mV · "
        f"offsets {diagnostic.offset_a_mv} / {diagnostic.offset_b_mv} mV · {state}"
    )


def parse_motor_drive(payload):
    if len(payload) != MOTOR_DRIVE.size:
        return None
    diagnostic = MotorDriveDiagnostic(*MOTOR_DRIVE.unpack(payload))
    if (any(value not in (0, 1) for value in (diagnostic.enable_requested,
                                             diagnostic.enable_level, diagnostic.sample_valid))
            or any(value > 2047 for value in (diagnostic.duty_a, diagnostic.duty_b, diagnostic.duty_c))):
        return None
    return diagnostic


def motor_drive_text(diagnostic):
    angles = (f"{diagnostic.previous_angle_urad / 1e6:.4f} → "
              f"{diagnostic.sample_angle_urad / 1e6:.4f} rad") if diagnostic.sample_valid else "amostra inválida"
    return (
        f"Ponte M0 no ciclo registrado: EN solicitado/lido "
        f"{diagnostic.enable_requested}/{diagnostic.enable_level} · "
        f"PWM A/B/C {100 * diagnostic.duty_a / 2048:.2f} / "
        f"{100 * diagnostic.duty_b / 2048:.2f} / {100 * diagnostic.duty_c / 2048:.2f}%\n"
        f"Último comando Vd/Vq {diagnostic.voltage_d_mv / 1000:.3f} / "
        f"{diagnostic.voltage_q_mv / 1000:.3f} V · ângulo anterior/atual {angles} · "
        f"velocidade calculada {diagnostic.speed_urad_s / 1e6:.2f} rad/s"
    )


INDUCTANCE_STATUS_LABELS = (
    "inativo", "coletando pulsos", "lote aceito", "resposta pequena: aumentando pulso",
    "corrente estabilizada: reduzindo pulso", "tempo de aquisição fora do limite",
    "PWM não confirmou o pulso", "resposta inconsistente / ruído", "resultado fora da faixa",
)


@dataclass(frozen=True)
class InductanceDiagnostic:
    time_us: int
    axis: int
    status: int
    attempts: int
    batches: int
    delay_us: int
    pulse_us: int
    baseline_ua: int
    response_ua: int
    ratio_ppm: int


def parse_inductance(payload):
    if len(payload) != INDUCTANCE.size:
        return None
    pulse = InductanceDiagnostic(*INDUCTANCE.unpack(payload))
    if (pulse.axis not in (0, 1, 2) or pulse.status >= len(INDUCTANCE_STATUS_LABELS)
            or pulse.attempts > 96 or pulse.batches > 4 or pulse.delay_us > 200):
        return None
    return pulse


def inductance_text(pulse):
    if not pulse.axis:
        return "Aguardando pulsos do ensaio de indutância."
    axis = "d" if pulse.axis == 1 else "q"
    return (
        f"Indutância {axis}: {INDUCTANCE_STATUS_LABELS[pulse.status]} · "
        f"pulsos {pulse.attempts}/96 · lotes {pulse.batches}/4\n"
        f"Pulso medido {pulse.pulse_us} µs · espera {pulse.delay_us} µs · "
        f"base {pulse.baseline_ua / 1e6:.4f} A · ΔI {pulse.response_ua / 1e6:.4f} A · "
        f"R·ΔI/V {pulse.ratio_ppm / 1e6:.3f}"
    )
