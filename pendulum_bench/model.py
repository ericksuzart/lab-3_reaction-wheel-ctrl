"""Modelo físico de dois corpos e envelope do atuador.

O estado é [θ, θ̇, ω], com θ=0 no equilíbrio e ω a velocidade da roda relativa à
haste. As matrizes A/B são derivadas de Jp, Jw, G e b; não há constantes
duplicadas entre a identificação, a simulação LQR e o gêmeo digital.

Limitações declaradas: o atrito do pivô e o Coulomb não são identificados; a
dinâmica elétrica L/R não é modelada; a indutância e a corrente não são
integradas; não há contato nem restituição dos batentes; parâmetros não
identificados permanecem explícitos.

O JSON lido por from_mapping aceita direction, as inércias, wheel_damping_nm_s,
gravity_torque_nm (ou A/B) e equilibrium_offset_deg; o zero geométrico vem de
geometric_zero_* ou de pendulum_zero_mdeg e é usado para conferir a
compatibilidade com o registro. Ausente, o equilíbrio é a hipótese 0.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class PlantModel:
    """Parâmetros identificados da planta; A e B são derivados, não digitados."""

    pendulum_inertia_kg_m2: float
    wheel_inertia_kg_m2: float
    gravity_torque_nm: float
    wheel_damping_nm_s: float
    direction: int = 1
    equilibrium_offset_rad: float = 0.0
    geometric_zero_mdeg: int | None = None

    def __post_init__(self):
        values = (self.pendulum_inertia_kg_m2, self.wheel_inertia_kg_m2,
                  self.gravity_torque_nm, self.wheel_damping_nm_s,
                  self.equilibrium_offset_rad)
        if any(not math.isfinite(value) for value in values):
            raise ValueError("Parâmetros da planta devem ser finitos")
        if self.pendulum_inertia_kg_m2 <= 0 or self.wheel_inertia_kg_m2 <= 0:
            raise ValueError("As inércias da haste e da roda devem ser positivas")
        if self.gravity_torque_nm < 0 or self.wheel_damping_nm_s < 0:
            raise ValueError("Gravidade e amortecimento não podem ser negativos")
        if self.direction not in (-1, 1) or type(self.direction) is not int:
            raise ValueError("O sentido do modelo deve ser +1 ou −1")
        if abs(self.equilibrium_offset_rad) > math.radians(12):
            raise ValueError("Deslocamento de equilíbrio deve estar entre −12° e 12°")
        if self.geometric_zero_mdeg is not None and (type(self.geometric_zero_mdeg) is not int
                                                     or not 0 <= self.geometric_zero_mdeg < 360000):
            raise ValueError("Zero geométrico deve estar entre 0 e 359999 mdeg")

    @classmethod
    def from_measurements(cls, pendulum_inertia_kg_m2, wheel_inertia_kg_m2,
                          gravity_torque_nm, wheel_damping_nm_s, direction=1,
                          equilibrium_offset_rad=0.0, geometric_zero_mdeg=None):
        return cls(pendulum_inertia_kg_m2, wheel_inertia_kg_m2, gravity_torque_nm,
                   wheel_damping_nm_s, direction, equilibrium_offset_rad,
                   geometric_zero_mdeg)

    @classmethod
    def from_mapping(cls, mapping):
        """Lê o schema provisório existente e deriva o modelo físico.

        Chaves aceitas: direction, pendulum_inertia_kg_m2, wheel_inertia_kg_m2,
        wheel_damping_nm_s (ou damping_nm_s), gravity_torque_nm,
        equilibrium_offset_deg, geometric_zero_saved_mdeg, geometric_zero_mdeg
        ou pendulum_zero_mdeg, além de a/b. Vale no topo ou dentro de
        identification. Se o JSON trouxer A/B, eles são conferidos contra a
        derivação. Sem parâmetros físicos, A/B legados são convertidos sem
        inventar valores que não estejam neles; se o equilíbrio não vier, a
        hipótese documentada é 0 (equilíbrio no zero do registro).
        """
        if not isinstance(mapping, dict):
            raise ValueError("Modelo deve ser um objeto JSON")
        matrix_a = mapping.get("a")
        matrix_b = mapping.get("b")
        if matrix_a is not None or matrix_b is not None:
            if (not isinstance(matrix_a, list) or len(matrix_a) != 3
                    or any(not isinstance(row, list) or len(row) != 3 for row in matrix_a)
                    or not isinstance(matrix_b, list) or len(matrix_b) != 3):
                raise ValueError("O modelo legado exige A 3×3 e B com três valores")
            if (any(not isinstance(value, (int, float)) or isinstance(value, bool)
                    or not math.isfinite(value)
                    for row in matrix_a for value in row)
                    or any(not isinstance(value, (int, float)) or isinstance(value, bool)
                           or not math.isfinite(value) for value in matrix_b)):
                raise ValueError("A/B devem conter apenas números finitos")
            if matrix_a[2][2] > 0:
                raise ValueError(
                    "Modelo legado com amortecimento que injeta energia; A/B não "
                    "correspondem aos parâmetros físicos. Recalcule o modelo com a "
                    "convenção atual de sentido."
                )
        identification = mapping.get("identification")
        physical = identification if isinstance(identification, dict) else mapping

        direction = mapping.get("direction")
        if direction is None and isinstance(identification, dict):
            direction = identification.get("direction")
        if direction is None and matrix_b is not None and matrix_b[1] != 0:
            direction = -1 if matrix_b[1] > 0 else 1
        if direction is None:
            raise ValueError(
                "Sentido do modelo ausente; informe direction ou forneça B com ganho não nulo")
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError("O sentido do modelo deve ser +1 ou −1")

        pendulum_inertia = physical.get("pendulum_inertia_kg_m2")
        wheel_inertia = physical.get("wheel_inertia_kg_m2")
        damping = physical.get("wheel_damping_nm_s")
        if damping is None:
            damping = physical.get("damping_nm_s")
        gravity_torque = physical.get("gravity_torque_nm")
        equilibrium_deg = physical.get("equilibrium_offset_deg", 0.0)
        geometric_zero = None
        for source in (physical, mapping):
            for key in ("geometric_zero_saved_mdeg", "geometric_zero_mdeg",
                        "pendulum_zero_mdeg"):
                if source.get(key) is not None:
                    geometric_zero = source[key]
                    break
            if geometric_zero is not None:
                break

        if pendulum_inertia is None or wheel_inertia is None or damping is None:
            if matrix_a is None or matrix_b is None:
                raise ValueError("Modelo sem A/B e sem inércias/amortecimento identificados")
            if matrix_b[1] == 0 or matrix_b[2] == 0:
                raise ValueError("B não permite separar as inércias")
            pendulum_inertia = -direction / matrix_b[1]
            wheel_inverse = matrix_b[2] - 1 / pendulum_inertia
            if wheel_inverse <= 0:
                raise ValueError("B não permite separar a inércia da roda")
            wheel_inertia = 1 / wheel_inverse
            damping = matrix_a[1][2] * pendulum_inertia / direction
            gravity_torque = matrix_a[1][0] * pendulum_inertia
        elif gravity_torque is None:
            if matrix_a is None:
                raise ValueError("Gravidade ausente no modelo identificado")
            gravity_torque = matrix_a[1][0] * pendulum_inertia

        plant = cls.from_measurements(
            pendulum_inertia_kg_m2=pendulum_inertia,
            wheel_inertia_kg_m2=wheel_inertia,
            gravity_torque_nm=gravity_torque,
            wheel_damping_nm_s=damping,
            direction=direction,
            equilibrium_offset_rad=math.radians(equilibrium_deg),
            geometric_zero_mdeg=geometric_zero,
        )
        if matrix_a is not None and matrix_b is not None:
            # Registros antigos podem trazer A/B arredondados. A tolerância cobre
            # a precisão decimal desses arquivos, mas ainda rejeita outro modelo.
            for derived_row, stored_row in zip(plant.matrix_a, matrix_a):
                for derived, stored in zip(derived_row, stored_row):
                    if not math.isclose(derived, stored, rel_tol=1e-5, abs_tol=1e-9):
                        raise ValueError("A/B armazenados não correspondem aos parâmetros físicos")
            for derived, stored in zip(plant.matrix_b, matrix_b):
                if not math.isclose(derived, stored, rel_tol=1e-5, abs_tol=1e-9):
                    raise ValueError("B armazenado não corresponde aos parâmetros físicos")
        return plant

    @property
    def gravity_coefficient_rad_s2(self):
        """G = torque de gravidade dividido por Jp, em 1/s²."""
        return self.gravity_torque_nm / self.pendulum_inertia_kg_m2

    @property
    def matrix_a(self):
        gravity = self.gravity_coefficient_rad_s2
        inverse_sum = 1 / self.pendulum_inertia_kg_m2 + 1 / self.wheel_inertia_kg_m2
        return [
            [0.0, 1.0, 0.0],
            [gravity, 0.0, self.direction * self.wheel_damping_nm_s / self.pendulum_inertia_kg_m2],
            [-self.direction * gravity, 0.0, -inverse_sum * self.wheel_damping_nm_s],
        ]

    @property
    def matrix_b(self):
        inverse_sum = 1 / self.pendulum_inertia_kg_m2 + 1 / self.wheel_inertia_kg_m2
        return [0.0, -self.direction / self.pendulum_inertia_kg_m2, inverse_sum]

    def accelerations(self, pendulum_angle_rad, rate_rad_s, wheel_speed_rad_s, torque_nm):
        """Equações não lineares compartilhadas pelo LQR e pelo gêmeo.

        O termo de gravidade é G·sin(θ). O amortecimento age na velocidade
        relativa da roda e dissipa energia nos dois sentidos. direction converte
        entre os eixos dos encoders; não muda o sinal da dissipação.
        A dinâmica de corrente e o atrito do pivô não entram.
        A taxa da haste é recebida para manter a mesma assinatura do estado, mas
        não aparece nas equações de aceleração.
        """
        for value in (pendulum_angle_rad, rate_rad_s, wheel_speed_rad_s, torque_nm):
            if not math.isfinite(value):
                raise ValueError("Estado ou torque não finito")
        gravity = self.gravity_coefficient_rad_s2 * math.sin(pendulum_angle_rad)
        inverse_sum = 1 / self.pendulum_inertia_kg_m2 + 1 / self.wheel_inertia_kg_m2
        pendulum_acceleration = (
            gravity + self.direction * self.wheel_damping_nm_s / self.pendulum_inertia_kg_m2
            * wheel_speed_rad_s - self.direction * torque_nm / self.pendulum_inertia_kg_m2
        )
        wheel_acceleration = (
            -self.direction * gravity
            - inverse_sum * self.wheel_damping_nm_s * wheel_speed_rad_s
            + inverse_sum * torque_nm
        )
        return pendulum_acceleration, wheel_acceleration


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
