"""Interpreta etapas de aquisição e registradores do AS5600."""

from dataclasses import dataclass

from .protocol import DIAGNOSTIC, SYSTEM_DIAGNOSTIC


RESET_REASONS = (
    "desconhecido", "energização", "pino de reset", "reinício por software",
    "falha de software (panic)", "watchdog de interrupção", "watchdog de task",
    "outro watchdog", "saída de sono profundo", "queda de tensão (brownout)",
    "SDIO", "USB", "JTAG", "erro de eFuse", "falha de alimentação", "CPU travada",
)


@dataclass(frozen=True)
class SystemDiagnostic:
    time_us: int
    reset_reason: int
    cpu_0_reset_reason: int
    cpu_1_reset_reason: int
    free_heap_bytes: int
    minimum_heap_bytes: int
    control_stack_free_bytes: int
    acquisition_stack_free_bytes: int
    bench_stack_free_bytes: int
    control_work_us: int
    control_work_max_us: int
    foc_work_us: int
    foc_work_max_us: int


def parse_system_diagnostic(payload):
    if len(payload) != SYSTEM_DIAGNOSTIC.size:
        return None
    result = SystemDiagnostic(*SYSTEM_DIAGNOSTIC.unpack(payload))
    return result if result.time_us <= 0x7FFFFFFFFFFFFFFF else None


def system_diagnostic_text(result):
    reason = (RESET_REASONS[result.reset_reason] if result.reset_reason < len(RESET_REASONS)
              else f"código {result.reset_reason}")
    return (
        f"Último reset: {reason} · ROM CPU0/CPU1 {result.cpu_0_reset_reason}/{result.cpu_1_reset_reason}\n"
        f"Heap livre/mínimo {result.free_heap_bytes}/{result.minimum_heap_bytes} bytes · "
        f"menor folga de stack: controle {result.control_stack_free_bytes}, "
        f"aquisição {result.acquisition_stack_free_bytes}, serial {result.bench_stack_free_bytes} bytes\n"
        f"Trabalho da task de controle {result.control_work_us} µs (máx. {result.control_work_max_us}) · "
        f"FOC {result.foc_work_us} µs (máx. {result.foc_work_max_us})"
    )


STAGES = {
    "INIT": "Driver ainda não inicializado",
    "OK": "Aquisição válida",
    "CONFIG_READ": "Falha ao ler CONF por I2C; confira sensor, cabo e barramento",
    "CONFIG_WRITE": "Falha ao configurar a saída OUT por I2C",
    "CONFIG_VERIFY": "Não foi possível confirmar a configuração de OUT",
    "SETTLING": "Aguardando OUT estabilizar após a configuração",
    "ADC": "Falha na conversão ou calibração ADC",
    "STATUS_READ": "Falha ao ler STATUS/ANGLE por I2C",
    "MAGNET": "Campo magnético fora da faixa",
    "ANGLE_READ": "Falha ao ler ANGLE por I2C",
    "ADC_RANGE": "Tensão OUT fora da faixa calibrada; confira mínimo e máximo do encoder",
    "ADC_SATURATED": "ADC saturado; confira a tensão OUT e a entrada analógica",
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


def parse_encoder_status(payload):
    if len(payload) != DIAGNOSTIC.size:
        return None
    motor, time_us, mode, stage, error, config, magnet = DIAGNOSTIC.unpack(payload)
    if motor > 1 or mode > 1 or stage >= len(STAGES):
        return None
    result = EncoderDiagnostic(
        "MOTOR" if motor else "PENDULUM",
        time_us,
        "I2C" if mode else "ANALOG",
        tuple(STAGES)[stage],
        error,
        config,
        magnet,
    )
    if (
        time_us > 0x7FFFFFFFFFFFFFFF
        or error < -1
        or not -1 <= config <= 255
        or not -1 <= magnet <= 255
        or (result.stage == "OK") != (error == 0)
    ):
        return None
    return result


def magnet_warning(status):
    """Campo fora da faixa com ímã detectado: aviso, sem descartar o ângulo."""
    if status < 0 or not status & 0x20:
        return ""
    if status & 0x18 == 0x18:
        return "Campo magnético fora da faixa"
    if status & 0x10:
        return "Ímã fraco"
    if status & 0x08:
        return "Ímã forte demais"
    return ""


def diagnostic_text(result):
    label = "Motor" if result.sensor == "MOTOR" else "Haste"
    description = STAGES[result.stage]
    warning = magnet_warning(result.magnet_status)
    if result.stage == "OK" and warning:
        description += f" · aviso I2C: {warning.lower()}; confira distância e alinhamento"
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
    expected = "REDUCED"
    output = "OUT não usado na leitura I2C" if result.read_mode == "I2C" else "OUT não confirmado"
    if result.config_register >= 0:
        mode = {0: "FULL", 1: "REDUCED", 2: "PWM", 3: "reservado"}[(result.config_register >> 4) & 3]
        output = f"OUT {mode} (esperado {expected}), CONF_L=0x{result.config_register:02x}"
    status_text = f"STATUS=0x{result.magnet_status:02x}" if result.magnet_status >= 0 else "STATUS não lido"
    error = f" (erro 0x{result.error:x})" if result.error else ""
    return f"{label}: {description}{error} | {output} | {status_text}"


def diagnostic_summary(result):
    """O Monitor mostra o estado curto; registradores e ações ficam no Diagnóstico."""
    warning = magnet_warning(result.magnet_status)
    if result.stage == "OK" and result.read_mode == "I2C" and warning:
        return f"Leitura com aviso · {warning.lower()}"
    if result.stage == "MAGNET" and result.magnet_status >= 0:
        if not result.magnet_status & 0x20:
            return "Ímã não detectado"
        if result.magnet_status & 0x10:
            return "Ímã fraco"
        if result.magnet_status & 0x08:
            return "Ímã forte demais"
    return {
        "INIT": "Aguardando leitura",
        "OK": "Leitura válida",
        "CONFIG_READ": "Sem comunicação com o sensor",
        "CONFIG_WRITE": "Falha ao configurar a saída",
        "CONFIG_VERIFY": "Saída ainda não confirmada",
        "SETTLING": "Estabilizando a saída",
        "ADC": "Falha na leitura analógica",
        "STATUS_READ": "Falha ao consultar o sensor",
        "MAGNET": "Campo magnético fora da faixa",
        "ANGLE_READ": "Falha ao ler o ângulo",
        "ADC_RANGE": "Tensão fora da faixa calibrada",
        "ADC_SATURATED": "ADC saturado",
    }[result.stage]
