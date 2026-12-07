"""Envelope do atuador da bancada.

`ActuatorModel` limita tensão, corrente e torque do motor a partir dos ajustes
confirmados. A dinâmica mecânica identificada e as matrizes A/B do LQR ficam em
`lqr.py`; este módulo não guarda parâmetros da planta.

Ke = Kt/1,5 é a constante de fem assumida. O modelo não finge identificar L/R:
apenas limita tensão, corrente e torque. A corrente q medida continua separada
do torque comandado.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class ActuatorModel:
    """Envelope do motor; corrente é medida e torque é estimado por Kt.

    Ke = Kt/1,5 é a constante de fem assumida. O modelo não finge identificar
    L/R: apenas limita tensão, corrente e torque. A corrente q medida continua
    separada do torque comandado.
    """

    torque_constant_nm_a: float
    resistance_ohm: float
    voltage_limit_v: float
    current_limit_a: float
    torque_limit_nm: float

    def __post_init__(self):
        values = (self.torque_constant_nm_a, self.resistance_ohm, self.voltage_limit_v,
                  self.current_limit_a, self.torque_limit_nm)
        if any(not math.isfinite(value) for value in values):
            raise ValueError("Parâmetros do atuador devem ser finitos")
        if any(value <= 0 for value in values):
            raise ValueError("Kt, resistência, tensão, corrente e torque devem ser positivos")

    @classmethod
    def from_settings(cls, settings):
        return cls(
            torque_constant_nm_a=settings.torque_constant_unm_a / 1e6,
            resistance_ohm=settings.motor_resistance_mohm / 1000,
            voltage_limit_v=settings.motor_voltage_limit_mv / 1000,
            current_limit_a=settings.current_limit_ma / 1000,
            torque_limit_nm=settings.torque_limit_unm / 1e6,
        )

    @property
    def back_emf_constant_v_s_rad(self):
        return self.torque_constant_nm_a / 1.5

    @property
    def current_torque_limit_nm(self):
        return min(self.torque_limit_nm, self.torque_constant_nm_a * self.current_limit_a)

    def torque_from_current(self, current_a):
        if not math.isfinite(current_a):
            raise ValueError("Corrente não finita")
        return self.torque_constant_nm_a * current_a

    def envelope(self, wheel_speed_relative_rad_s):
        """Faixa de torque disponível na velocidade relativa rotor-estator."""
        if not math.isfinite(wheel_speed_relative_rad_s):
            raise ValueError("Velocidade da roda não finita")
        emf_v = self.back_emf_constant_v_s_rad * wheel_speed_relative_rad_s
        voltage_lower = (-self.voltage_limit_v - emf_v) / self.resistance_ohm * self.torque_constant_nm_a
        voltage_upper = (self.voltage_limit_v - emf_v) / self.resistance_ohm * self.torque_constant_nm_a
        lower = max(-self.current_torque_limit_nm, voltage_lower)
        upper = min(self.current_torque_limit_nm, voltage_upper)
        if lower > upper:
            raise ValueError("Envelope de torque inconsistente")
        return lower, upper

    def limit_torque(self, torque_nm, wheel_speed_relative_rad_s):
        if not math.isfinite(torque_nm):
            raise ValueError("Torque não finito")
        lower, upper = self.envelope(wheel_speed_relative_rad_s)
        return max(lower, min(upper, torque_nm))
