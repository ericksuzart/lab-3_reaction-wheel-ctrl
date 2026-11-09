"""Referências temporárias e resposta do controle manual do motor."""

from dataclasses import astuple, dataclass
import math

from .protocol import MOTOR_COMMAND, MOTION, MSG_COMMAND, frame_message
from .settings import ACTIONS


MODE_LABELS = {"Torque": 1, "Velocidade": 2, "Posição": 3}


def dial_point(angle_rad, radius, center=150):
    """Zero no topo; ângulos positivos no sentido anti-horário."""
    return (center - radius * math.sin(angle_rad), center - radius * math.cos(angle_rad))


def dial_angle(x, y, center=150):
    return math.atan2(center - x, center - y) % math.tau


def dial_target_position(target_angle_rad, actual_angle_rad, position_rad=0):
    """Escolhe o ângulo equivalente mais próximo na coordenada acumulada do motor."""
    return position_rad + math.remainder(target_angle_rad - actual_angle_rad, math.tau)


@dataclass(frozen=True)
class MotorCommand:
    mode: int = 1
    torque_unm: int = 0
    speed_mrad_s: int = 0
    position_mrad: int = 0
    torque_limit_unm: int = 1000
    speed_limit_mrad_s: int = 10000
    velocity_kp_micro: int = 20000
    velocity_ki_micro: int = 2000
    position_kp_milli: int = 8000


def validate_motor_command(command, settings):
    if any(type(value) is not int for value in astuple(command)) or command.mode not in (1, 2, 3):
        raise ValueError("Modo ou valores do comando inválidos")
    if settings.torque_constant_unm_a <= 0:
        raise ValueError("Aplique uma constante de torque Kt válida antes do controle manual")
    torque_limit = available_torque_unm(settings)
    if not 0 < command.torque_limit_unm <= torque_limit:
        raise ValueError(f"Limite de torque: use de 0,000001 até {torque_limit / 1e6:.5f} N·m; "
                         f"o formulário pede {command.torque_limit_unm / 1e6:.5f} N·m")
    if not 0 < command.speed_limit_mrad_s < settings.wheel_limit_mrad_s:
        raise ValueError(f"Limite de velocidade: use um valor maior que zero e menor que "
                         f"{settings.wheel_limit_mrad_s / 1000:g} rad/s")
    if abs(command.torque_unm) > command.torque_limit_unm:
        raise ValueError(f"Torque alvo: use no máximo ±{command.torque_limit_unm / 1e6:.5f} N·m")
    if abs(command.speed_mrad_s) > command.speed_limit_mrad_s:
        raise ValueError(f"Velocidade alvo: use no máximo {command.speed_limit_mrad_s / 1000:g} rad/s")
    if abs(command.position_mrad) > 1000000:
        raise ValueError("Posição alvo: use de −1000 a 1000 rad")
    for label, value, lower, upper, scale in (
        ("Kp de velocidade", command.velocity_kp_micro, 1, 1000000, 1e6),
        ("Ki de velocidade", command.velocity_ki_micro, 0, 10000000, 1e6),
        ("Kp de posição", command.position_kp_milli, 1, 100000, 1000),
    ):
        if not lower <= value <= upper:
            raise ValueError(f"{label}: use de {lower / scale:g} a {upper / scale:g}")


def available_torque_unm(settings):
    return min(settings.torque_limit_unm,
               settings.torque_constant_unm_a * settings.current_limit_ma // 1000)


def motor_command(request_id, command, settings):
    if type(request_id) is not int or not 0 <= request_id <= 0xFFFFFFFF:
        raise ValueError("Identificador de pedido inválido")
    validate_motor_command(command, settings)
    return frame_message(MSG_COMMAND, MOTOR_COMMAND.pack(request_id, ACTIONS.index("MOTOR"), *astuple(command)))


@dataclass(frozen=True)
class MotionStatus:
    time_us: int
    mode: int
    torque_unm: int
    speed_mrad_s: int
    position_mrad: int
    torque_limit_unm: int
    speed_limit_mrad_s: int
    velocity_kp_micro: int
    velocity_ki_micro: int
    position_kp_milli: int
    actual_position_mrad: int
    actual_speed_mrad_s: int
    applied_torque_unm: int


def parse_motion(payload):
    if len(payload) != MOTION.size:
        return None
    status = MotionStatus(*MOTION.unpack(payload))
    return status if status.mode in (0, 1, 2, 3) else None


def motion_text(status):
    if not status.mode:
        return "Controle manual desabilitado."
    mode = ("desabilitado", "torque", "velocidade", "posição")[status.mode]
    reference = (f"{status.torque_unm / 1e6:.5f} N·m" if status.mode == 1 else
                 f"{status.speed_mrad_s / 1000:.3f} rad/s" if status.mode == 2 else
                 f"{status.position_mrad / 1000:.3f} rad")
    return (f"Confirmado pela placa: {mode} · alvo {reference}\n"
            f"Torque alvo limitado: {status.applied_torque_unm / 1e6:.5f} N·m")
