"""Interpreta etapas de aquisição e registradores do AS5600."""

from dataclasses import dataclass


STAGES = {
    "INIT": "Driver ainda não inicializado",
    "OK": "Aquisição válida",
    "CONFIG_READ": "Falha ao ler CONF por I2C; confira sensor, cabo e barramento",
    "CONFIG_WRITE": "Falha ao configurar a saída OUT por I2C",
    "CONFIG_VERIFY": "Não foi possível confirmar a configuração de OUT",
    "SETTLING": "Aguardando OUT estabilizar após a configuração",
    "ADC": "Falha na conversão ou calibração ADC",
    "STATUS_READ": "Falha ao ler STATUS por I2C",
    "MAGNET": "Campo magnético fora da faixa",
    "ANGLE_READ": "Falha ao ler ANGLE por I2C",
}


@dataclass(frozen=True)
class EncoderDiagnostic:
    sensor: str
    time_us: int
    read_mode: str
    stage: str
    error: int
    config_register: int
    magnet_status: int


def parse_diagnostic(line):
    values = line.strip().split(",")
    if (len(values) != 9 or values[:2] != ["D", "1"]
            or values[2] not in ("MOTOR", "PENDULUM")
            or values[4] not in ("ANALOG", "I2C") or values[5] not in STAGES):
        return None
    for index in (3, 6, 7, 8):
        value = values[index]
        if len(value) > 19 or not value.isascii() or not (value.isdecimal() or value == "-1"):
            return None
    result = EncoderDiagnostic(values[2], int(values[3]), values[4], values[5],
                               int(values[6]), int(values[7]), int(values[8]))
    if (not 0 <= result.time_us <= 0x7FFFFFFFFFFFFFFF or not -1 <= result.error <= 0x7FFFFFFF
            or not -1 <= result.config_register <= 255 or not -1 <= result.magnet_status <= 255
            or (result.stage == "OK") != (result.error == 0)):
        return None
    return result


def diagnostic_text(result):
    label = "Motor" if result.sensor == "MOTOR" else "Haste"
    description = STAGES[result.stage]
    if result.stage == "MAGNET":
        status = result.magnet_status
        if status < 0:
            description = "Estado do ímã indisponível"
        elif not status & 0x20:
            description = "Ímã não detectado; confira presença, alinhamento e magnetização diametral"
        elif status & 0x10:
            description = "Ímã fraco; confira distância e alinhamento"
        elif status & 0x08:
            description = "Ímã forte demais; confira a distância"
    expected = "REDUCED" if result.sensor == "MOTOR" else "FULL"
    output = "OUT não confirmado"
    if result.config_register >= 0:
        mode = {0: "FULL", 1: "REDUCED", 2: "PWM", 3: "reservado"}[(result.config_register >> 4) & 3]
        output = f"OUT {mode} (esperado {expected}), CONF_L=0x{result.config_register:02x}"
    status_text = f"STATUS=0x{result.magnet_status:02x}" if result.magnet_status >= 0 else "STATUS não lido"
    error = f" (erro 0x{result.error:x})" if result.error else ""
    return f"{label}: {description}{error} | {output} | {status_text}"


def diagnostic_summary(result):
    """O Monitor mostra o estado curto; registradores e ações ficam no Diagnóstico."""
    if result.stage == "MAGNET" and result.magnet_status >= 0:
        if not result.magnet_status & 0x20:
            return "Ímã não detectado"
        if result.magnet_status & 0x10:
            return "Ímã fraco"
        if result.magnet_status & 0x08:
            return "Ímã forte demais"
    return {
        "INIT": "Aguardando leitura", "OK": "Leitura válida",
        "CONFIG_READ": "Sem comunicação com o sensor", "CONFIG_WRITE": "Falha ao configurar a saída",
        "CONFIG_VERIFY": "Saída ainda não confirmada", "SETTLING": "Estabilizando a saída",
        "ADC": "Falha na leitura analógica", "STATUS_READ": "Falha ao consultar o sensor",
        "MAGNET": "Campo magnético fora da faixa", "ANGLE_READ": "Falha ao ler o ângulo",
    }[result.stage]
