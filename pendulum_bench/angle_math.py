"""Conversões de ângulo compartilhadas pela gravação e pelo gêmeo digital.

O zero e o sentido são aplicados uma vez, na aquisição, como no firmware. Este
módulo trata apenas do enrolamento 0/2π e de diferenças relativas. O deslocamento
de equilíbrio pertence ao modelo; não é somado novamente aqui.
"""

import math


FULL_TURN_RAD = math.tau


def wrap_signed(angle_rad):
    """Leva um ângulo para (−π, π], que é a faixa usada pelo controle."""
    if not math.isfinite(angle_rad):
        raise ValueError("Ângulo não finito")
    return math.remainder(angle_rad, FULL_TURN_RAD)


def angle_difference(angle_rad, reference_rad):
    """Diferença circular entre dois ângulos, sem escolher um zero físico."""
    if not math.isfinite(angle_rad) or not math.isfinite(reference_rad):
        raise ValueError("Ângulo não finito")
    return math.remainder(angle_rad - reference_rad, FULL_TURN_RAD)


class AngleUnwrapper:
    """Mantém uma posição contínua a partir de leituras enroladas em 0/2π."""

    def __init__(self):
        self.previous_raw_rad = None
        self.value_rad = 0.0

    def reset(self):
        self.previous_raw_rad = None
        self.value_rad = 0.0

    def update(self, raw_angle_rad):
        if not math.isfinite(raw_angle_rad):
            raise ValueError("Ângulo não finito")
        if self.previous_raw_rad is None:
            self.value_rad = wrap_signed(raw_angle_rad)
        else:
            self.value_rad += angle_difference(raw_angle_rad, self.previous_raw_rad)
        self.previous_raw_rad = raw_angle_rad
        return self.value_rad


def absolute_speed(relative_speed_rad_s, pendulum_speed_rad_s, direction):
    """Velocidade da roda no referencial do laboratório.

    A roda medida pelo encoder é relativa à haste. O sentido do modelo relaciona
    as duas: absoluta = relativa + direction * velocidade da haste.
    """
    if direction not in (-1, 1):
        raise ValueError("Sentido do modelo deve ser +1 ou −1")
    if not math.isfinite(relative_speed_rad_s) or not math.isfinite(pendulum_speed_rad_s):
        raise ValueError("Velocidade não finita")
    return relative_speed_rad_s + direction * pendulum_speed_rad_s
