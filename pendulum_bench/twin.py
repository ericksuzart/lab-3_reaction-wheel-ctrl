"""Gêmeo digital da bancada: quadros, ao vivo e replay.

Este módulo não abre serial nem cria fila de comandos. O modo ao vivo consome
eventos já recebidos; o replay lê registros existentes. O torque estimado é
Kt * Iq corrigido pelo sentido da montagem do motor, inferido do par corrente
alvo/torque comandado.

O sentido usado pela velocidade absoluta da roda vem dos ajustes ativos, como em
LqrController::absolute_wheel_speed (ganho angular negativo ⇒ +1), ou de um
parâmetro explícito. Sem sentido conhecido, a vista não inventa a velocidade
absoluta.
"""

import bisect
from dataclasses import dataclass, replace
import math

from . import TelemetrySample, valid_sample
from .angle_math import AngleUnwrapper, absolute_speed, wrap_signed
from .control import BalanceStatus, ControlStatus
from .model import ActuatorModel
from .settings import SettingsReply


SOURCE_MEASURED = "measured"
SOURCE_COMMANDED = "commanded"
SOURCE_ESTIMATED = "estimated"
# Rótulos concordam com "fonte" na legenda da vista.
SOURCE_LABELS = {
    SOURCE_MEASURED: "medida",
    SOURCE_COMMANDED: "comandada",
    SOURCE_ESTIMATED: "estimada",
}

QUALITY_OK = "ok"
QUALITY_STALE = "stale"
QUALITY_INVALID = "invalid"
QUALITY_GAP = "gap"
QUALITY_RESET = "reset"
# Rótulos concordam com "qualidade" na legenda da vista.
QUALITY_LABELS = {
    QUALITY_OK: "válida",
    QUALITY_STALE: "antiga",
    QUALITY_INVALID: "inválida",
    QUALITY_GAP: "lacuna",
    QUALITY_RESET: "reinício",
}

# Sem ajustes confirmados, usa-se um período de publicação de ControlStatus
# (20 Hz) como tolerância explícita. Com ajustes, vale sample_timeout_us.
CONTROL_STATUS_PERIOD_US = 50_000


@dataclass(frozen=True)
class FrameSources:
    """Origem de cada grandeza; não mistura medição com estimativa ou comando."""

    angle: str | None = SOURCE_MEASURED
    speed: str | None = SOURCE_ESTIMATED
    torque_command: str | None = None
    torque_current: str | None = None
    torque_delivered: str | None = None
    current: str | None = None


@dataclass(frozen=True)
class TwinFrame:
    """Amostra imutável do gêmeo, sempre com o relógio de aquisição."""

    time_us: int
    pendulum_angle_rad: float
    pendulum_speed_rad_s: float | None
    wheel_speed_relative_rad_s: float | None
    wheel_speed_absolute_rad_s: float | None
    wheel_angle_rad: float | None
    torque_command_nm: float | None
    torque_current_nm: float | None
    torque_delivered_nm: float | None
    current_q_a: float | None
    sources: FrameSources
    valid: bool
    stale: bool
    quality: str
    age_us: int = 0
    note: str = ""
    reference_rad: float | None = None
    stopped_reason: str | None = None


def _require_finite_number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} deve ser numérico")
    if not math.isfinite(value):
        raise ValueError(f"{label} deve ser finito")


def _require_present_number(value, label):
    if value is None:
        raise ValueError(f"{label} não pode ser None")
    _require_finite_number(value, label)


def _finite_angle_or_none(value):
    """Aceita apenas ângulo finito; outro valor vira ausência de leitura."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return value if math.isfinite(value) else None


def direction_from_settings(settings):
    """Sentido implícito no ganho LQR ativo, como em LqrController::absolute_wheel_speed."""
    if settings is None:
        return None
    return 1 if settings.lqr_angle_gain_micro < 0 else -1


class FrameBuilder:
    """Constrói quadros sem reaplicar zero ou sentido.

    Entradas já vêm ajustadas pela aquisição. O único tratamento aqui é o
    desenrolamento 0/2π, a velocidade absoluta e a qualificação de frescor. A
    velocidade absoluta só é calculada quando o sentido é conhecido: parâmetro
    explícito ou ganho LQR dos ajustes ativos.
    """

    def __init__(self, direction=None, stale_after_us=30000, max_gap_us=200000):
        if direction is not None and (type(direction) is not int or direction not in (-1, 1)):
            raise ValueError("O sentido do gêmeo deve ser +1 ou −1")
        self.direction = direction
        self.stale_after_us = stale_after_us
        self.max_gap_us = max_gap_us
        self._pendulum = AngleUnwrapper()
        self._wheel = AngleUnwrapper()
        # O firmware converte torque em corrente com o sentido da montagem do
        # encoder (MotorController::set_foc_torque). Kt * Iq só fica na convenção do
        # torque comandado depois de aplicar esse sentido.
        self.sensor_sign = 1
        self._last_valid_time_us = None
        self._pendulum_time_us = None
        self._wheel_time_us = None

    def reset(self):
        self._pendulum.reset()
        self._wheel.reset()
        self.sensor_sign = 1
        self._last_valid_time_us = None
        self._pendulum_time_us = None
        self._wheel_time_us = None

    def update_sensor_sign(self, torque_nm, target_current_a):
        """Infere o sentido do acionamento a partir de ControlStatus.

        O firmware calcula target_current_a = sensor_direction * torque / Kt.
        A razão entre os sinais do torque comandado e da corrente alvo revela o
        sentido da montagem; a relação é algébrica e independe do instante.
        """
        if torque_nm is None or target_current_a is None:
            return
        if not math.isfinite(torque_nm) or not math.isfinite(target_current_a):
            return
        if torque_nm == 0.0 or target_current_a == 0.0:
            return
        self.sensor_sign = 1 if (torque_nm > 0) == (target_current_a > 0) else -1

    def build(self, *, time_us, pendulum_angle_rad, wheel_angle_rad=None,
              pendulum_valid=True, wheel_valid=True, age_us=0,
              pendulum_speed_rad_s=None, wheel_speed_relative_rad_s=None,
              torque_command_nm=None, torque_current_nm=None,
              torque_delivered_nm=None, current_q_a=None, sources=None,
              note="", reference_rad=None, pendulum_time_us=None, wheel_time_us=None):
        if type(time_us) is not int or time_us < 0:
            raise ValueError("time_us deve ser inteiro não negativo")
        if not isinstance(age_us, int) or age_us < 0:
            raise ValueError("age_us deve ser inteiro não negativo")
        if reference_rad is not None:
            _require_finite_number(reference_rad, "referência de equilíbrio")
        angle_valid = pendulum_angle_rad is not None
        if angle_valid:
            _require_finite_number(pendulum_angle_rad, "ângulo da haste")
        for label, value in (("ângulo da roda", wheel_angle_rad),
                             ("velocidade da haste", pendulum_speed_rad_s),
                             ("velocidade da roda", wheel_speed_relative_rad_s),
                             ("torque comandado", torque_command_nm),
                             ("torque por corrente", torque_current_nm),
                             ("torque entregue", torque_delivered_nm),
                             ("corrente q", current_q_a)):
            if value is not None:
                _require_finite_number(value, label)
        valid = bool(pendulum_valid and wheel_valid and angle_valid)
        previous_valid_time = self._last_valid_time_us
        reset = (valid and previous_valid_time is not None and time_us < previous_valid_time)
        gap = (valid and not reset and previous_valid_time is not None
               and time_us - previous_valid_time > self.max_gap_us)
        stale = age_us > self.stale_after_us
        quality = QUALITY_INVALID if not valid else (
            QUALITY_RESET if reset else QUALITY_GAP if gap else
            QUALITY_STALE if stale else QUALITY_OK)
        if not valid:
            angle = pendulum_angle_rad if pendulum_angle_rad is not None else 0.0
            return TwinFrame(
                time_us=time_us, pendulum_angle_rad=angle,
                pendulum_speed_rad_s=pendulum_speed_rad_s,
                wheel_speed_relative_rad_s=wheel_speed_relative_rad_s,
                wheel_speed_absolute_rad_s=None, wheel_angle_rad=wheel_angle_rad,
                torque_command_nm=torque_command_nm,
                torque_current_nm=torque_current_nm,
                torque_delivered_nm=torque_delivered_nm, current_q_a=current_q_a,
                sources=sources or FrameSources(), valid=False, stale=stale,
                quality=quality, age_us=age_us, note=note or "ângulo inválido",
                reference_rad=reference_rad,
            )

        pendulum_time_us = time_us if pendulum_time_us is None else pendulum_time_us
        wheel_time_us = time_us if wheel_time_us is None else wheel_time_us
        previous_pendulum = self._pendulum.value_rad if previous_valid_time is not None else None
        previous_wheel = self._wheel.value_rad if previous_valid_time is not None else None
        if reset or gap:
            self._pendulum.reset()
            self._wheel.reset()
            previous_pendulum = previous_wheel = None
            self._pendulum_time_us = self._wheel_time_us = None
        pendulum_angle = self._pendulum.update(pendulum_angle_rad)
        wheel_angle = None
        if wheel_angle_rad is not None:
            wheel_angle = self._wheel.update(wheel_angle_rad)
        pendulum_delta_s = (None if self._pendulum_time_us is None else
                            (pendulum_time_us - self._pendulum_time_us) / 1e6)
        wheel_delta_s = (None if self._wheel_time_us is None else
                        (wheel_time_us - self._wheel_time_us) / 1e6)
        if (pendulum_speed_rad_s is None and pendulum_delta_s is not None
                and pendulum_delta_s > 0 and previous_pendulum is not None):
            pendulum_speed_rad_s = (pendulum_angle - previous_pendulum) / pendulum_delta_s
        if (wheel_speed_relative_rad_s is None and wheel_delta_s is not None
                and wheel_delta_s > 0 and wheel_angle is not None and previous_wheel is not None):
            wheel_speed_relative_rad_s = (wheel_angle - previous_wheel) / wheel_delta_s
        self._pendulum_time_us = pendulum_time_us
        self._wheel_time_us = wheel_time_us
        absolute = None
        if (self.direction is not None and wheel_speed_relative_rad_s is not None
                and pendulum_speed_rad_s is not None):
            absolute = absolute_speed(wheel_speed_relative_rad_s, pendulum_speed_rad_s,
                                      self.direction)
        self._last_valid_time_us = time_us
        return TwinFrame(
            time_us=time_us, pendulum_angle_rad=wrap_signed(pendulum_angle),
            pendulum_speed_rad_s=pendulum_speed_rad_s,
            wheel_speed_relative_rad_s=wheel_speed_relative_rad_s,
            wheel_speed_absolute_rad_s=absolute, wheel_angle_rad=wheel_angle,
            torque_command_nm=torque_command_nm,
            torque_current_nm=torque_current_nm,
            torque_delivered_nm=torque_delivered_nm, current_q_a=current_q_a,
            sources=sources or FrameSources(), valid=True, stale=stale,
            quality=quality, age_us=age_us, note=note, reference_rad=reference_rad,
        )


def _actuator_from_settings(settings):
    if settings is None or settings.torque_constant_unm_a <= 0:
        return None
    try:
        return ActuatorModel.from_settings(settings)
    except ValueError:
        # Ajustes incompletos não devem manter o atuador antigo em silêncio.
        return None


def _control_tolerance_us(settings):
    if settings is None:
        return CONTROL_STATUS_PERIOD_US
    return settings.sample_timeout_us


def _reference_from_balance(balance, time_us):
    if balance is None or balance.time_us > time_us:
        return None
    return balance.reference_urad / 1e6


def _merge_note(*notes):
    return "; ".join(note for note in notes if note)


def _build_measured_frame(builder, actuator, sample, control=None, balance=None,
                          control_tolerance_us=CONTROL_STATUS_PERIOD_US):
    sample_valid = valid_sample(sample)
    pendulum_valid = bool(sample.pendulum_valid and sample_valid)
    wheel_valid = bool(sample.motor_valid and sample_valid)
    note = "" if sample_valid else "amostra de telemetria inválida"
    pendulum_angle = _finite_angle_or_none(sample.pendulum_angle_rad)
    wheel_angle = _finite_angle_or_none(sample.motor_angle_rad)
    if pendulum_angle is None or wheel_angle is None:
        note = _merge_note(note, "ângulo não finito")
    pendulum_speed = None
    wheel_relative = None
    torque_command = None
    torque_current = None
    current_q = None
    sources = FrameSources(angle=SOURCE_MEASURED, speed=SOURCE_ESTIMATED)
    if control is not None:
        builder.update_sensor_sign(control.torque_unm / 1e6,
                                   control.target_current_ma / 1000)
    if sample_valid and control is not None:
        control_age_us = sample.time_us - control.time_us
        if control_age_us < 0:
            note = _merge_note(
                note, f"controle {-control_age_us} us no futuro; "
                      "torque e corrente indisponíveis")
        elif control_age_us > control_tolerance_us:
            note = _merge_note(
                note, f"controle antigo ({control_age_us} us) fora da tolerância de "
                      f"{control_tolerance_us} us; torque e corrente indisponíveis")
        else:
            if control.state_ready:
                pendulum_speed = control.pendulum_speed_urad_s / 1e6
                wheel_relative = control.wheel_speed_urad_s / 1e6
            else:
                note = _merge_note(
                    note, "estado do controle não pronto; velocidades derivadas "
                          "dos encoders quando disponíveis")
            if control.fault:
                note = _merge_note(note, "falha de controle")
            torque_command = control.torque_unm / 1e6
            current_q = control.current_q_ma / 1000
            sources = replace(sources, torque_command=SOURCE_COMMANDED,
                              current=SOURCE_MEASURED)
            if actuator is not None:
                torque_current = (actuator.torque_from_current(current_q)
                                  * builder.sensor_sign)
                sources = replace(sources, torque_current=SOURCE_ESTIMATED)
    age_us = int(round(max(sample.pendulum_age_ms, sample.motor_age_ms) * 1000))
    return builder.build(
        time_us=sample.time_us,
        pendulum_angle_rad=pendulum_angle,
        wheel_angle_rad=wheel_angle,
        pendulum_valid=pendulum_valid, wheel_valid=wheel_valid,
        age_us=max(0, age_us), pendulum_speed_rad_s=pendulum_speed,
        wheel_speed_relative_rad_s=wheel_relative,
        torque_command_nm=torque_command, torque_current_nm=torque_current,
        current_q_a=current_q, sources=sources, note=note,
        reference_rad=_reference_from_balance(balance, sample.time_us),
        pendulum_time_us=sample.pendulum_time_us, wheel_time_us=sample.motor_time_us,
    )


def _build_control_frame(builder, actuator, event, balance=None):
    current_q = event.current_q_ma / 1000
    builder.update_sensor_sign(event.torque_unm / 1e6, event.target_current_ma / 1000)
    # O ControlStatus carrega o estado estimado do controlador, não a medição.
    sources = FrameSources(angle=SOURCE_ESTIMATED, speed=SOURCE_ESTIMATED,
                           torque_command=SOURCE_COMMANDED, current=SOURCE_MEASURED)
    torque_current = None
    if actuator is not None:
        torque_current = actuator.torque_from_current(current_q) * builder.sensor_sign
        sources = replace(sources, torque_current=SOURCE_ESTIMATED)
    note = "quadro de controle: ângulo e velocidades estimados; roda sem posição absoluta"
    if not event.state_ready:
        note += "; estado do controle não pronto: ângulo e velocidades indisponíveis"
    if event.fault != 0:
        note += "; falha de controle"
    return builder.build(
        time_us=event.time_us,
        pendulum_angle_rad=event.pendulum_angle_urad / 1e6,
        wheel_angle_rad=None,
        pendulum_valid=bool(event.state_ready), wheel_valid=bool(event.state_ready),
        pendulum_speed_rad_s=event.pendulum_speed_urad_s / 1e6 if event.state_ready else None,
        wheel_speed_relative_rad_s=event.wheel_speed_urad_s / 1e6 if event.state_ready else None,
        torque_command_nm=event.torque_unm / 1e6, torque_current_nm=torque_current,
        current_q_a=current_q, sources=sources, note=note,
        reference_rad=_reference_from_balance(balance, event.time_us),
    )


class TwinLive:
    """Consome eventos já recebidos, sem importar serial, sessão ou interface."""

    def __init__(self, settings=None, actuator=None, stale_after_us=None, direction=None):
        self.settings = settings
        self.actuator = actuator if actuator is not None else _actuator_from_settings(settings)
        self.direction = direction if direction is not None else direction_from_settings(settings)
        stale = stale_after_us
        if stale is None:
            stale = settings.sample_timeout_us if settings is not None else 30000
        self.builder = FrameBuilder(self.direction, stale_after_us=stale)
        self.control_tolerance_us = _control_tolerance_us(settings)
        self.latest_control = None
        self.latest_balance = None

    def feed(self, event):
        if isinstance(event, SettingsReply):
            if event.settings is not None:
                self.settings = event.settings
                self.builder.stale_after_us = event.settings.sample_timeout_us
                self.control_tolerance_us = _control_tolerance_us(event.settings)
                self.actuator = _actuator_from_settings(event.settings)
                self.direction = direction_from_settings(event.settings)
                self.builder.direction = self.direction
            return None
        if isinstance(event, ControlStatus):
            self.latest_control = event
            return None
        if isinstance(event, BalanceStatus):
            self.latest_balance = event
            return None
        if isinstance(event, TelemetrySample):
            return _build_measured_frame(self.builder, self.actuator, event,
                                         self.latest_control, self.latest_balance,
                                         self.control_tolerance_us)
        return None


def _frames_from_recording(recording, builder, actuator, control_tolerance_us):
    # A amostra de ativação não é um fluxo contínuo de telemetria. Sem fluxo,
    # os quadros de controle são a série principal e também trazem a referência.
    has_telemetry = any(event.kind == "telemetry" and not event.activation
                        for event in recording.events)
    latest_control = None
    latest_balance = None
    frames = []
    for event in recording.events:
        if event.kind == "balance":
            latest_balance = event.value
        elif event.kind == "control":
            latest_control = event.value
            if not has_telemetry:
                frames.append(_build_control_frame(builder, actuator, latest_control,
                                                   latest_balance))
        elif event.kind == "telemetry" and (has_telemetry or event.activation):
            frames.append(_build_measured_frame(builder, actuator, event.value,
                                                latest_control, latest_balance,
                                                control_tolerance_us))
    return tuple(frames)


class TwinReplay:
    """Replay por relógio virtual de time_us, sem serial e sem fila de comandos.

    O replay pré-processa todos os eventos para métricas. A interface só escolhe
    o quadro a exibir; pausa, passo, seek e velocidade não descartam eventos.
    """

    MIN_SPEED = .1
    MAX_SPEED = 4.0

    def __init__(self, recording, settings=None, actuator=None, direction=None):
        self.recording = recording
        self.settings = settings if settings is not None else recording.settings
        self.actuator = actuator if actuator is not None else _actuator_from_settings(self.settings)
        self.direction = direction if direction is not None else direction_from_settings(self.settings)
        self.control_tolerance_us = _control_tolerance_us(self.settings)
        builder = FrameBuilder(self.direction, stale_after_us=(
            self.settings.sample_timeout_us if self.settings is not None else 30000))
        self.frames = _frames_from_recording(recording, builder, self.actuator,
                                             self.control_tolerance_us)
        self._prepare_clock()

    @classmethod
    def from_frames(cls, frames):
        """Usa o mesmo relógio para quadros já prontos, sem criar um registro."""
        replay = cls.__new__(cls)
        replay.recording = replay.settings = replay.actuator = None
        replay.direction = None
        replay.frames = tuple(frames)
        replay._prepare_clock()
        return replay

    def _prepare_clock(self):
        self.speed = 1.0
        self.paused = True
        self.current_frame = None
        self._frame_index = 0
        self._virtual_us = self.frames[0].time_us if self.frames else 0
        self._elapsed_us = 0
        self._play_times = []
        elapsed = 0
        previous = None
        for frame in self.frames:
            # Um novo boot começa outro trecho. Mantém-se a ordem do CSV sem
            # confundir o relógio reiniciado com o relógio de reprodução.
            if previous is not None:
                elapsed += max(1, frame.time_us - previous)
            self._play_times.append(elapsed)
            previous = frame.time_us

    @property
    def time_us(self):
        return self._virtual_us

    @property
    def duration_us(self):
        return self._play_times[-1] if self._play_times else 0

    @property
    def elapsed_us(self):
        return self._elapsed_us

    def play(self):
        self.paused = False

    def pause(self):
        self.paused = True

    def set_speed(self, speed):
        if not math.isfinite(speed) or not self.MIN_SPEED <= speed <= self.MAX_SPEED:
            raise ValueError("Velocidade do replay deve estar entre 0,1 e 4×")
        self.speed = float(speed)

    def step(self):
        if self._frame_index >= len(self.frames):
            self.paused = True
            return None
        self.current_frame = self.frames[self._frame_index]
        self._elapsed_us = self._play_times[self._frame_index]
        self._frame_index += 1
        self._virtual_us = self.current_frame.time_us
        return self.current_frame

    def advance(self, elapsed_s):
        if not math.isfinite(elapsed_s) or elapsed_s < 0:
            raise ValueError("Tempo de avanço inválido")
        if self.paused:
            return self.current_frame
        target_us = self._elapsed_us + int(round(elapsed_s * self.speed * 1e6))
        while (self._frame_index < len(self.frames)
               and self._play_times[self._frame_index] <= target_us):
            self.step()
        self._elapsed_us = min(target_us, self.duration_us)
        if self._frame_index >= len(self.frames):
            self.paused = True
        return self.current_frame

    def seek_elapsed(self, elapsed_us):
        if type(elapsed_us) is not int or elapsed_us < 0:
            raise ValueError("Posição deve ser inteira não negativa")
        self._elapsed_us = min(elapsed_us, self.duration_us)
        index = bisect.bisect_right(self._play_times, self._elapsed_us)
        self._frame_index = index
        self.current_frame = self.frames[index - 1] if index else None
        self._virtual_us = self.current_frame.time_us if self.current_frame else 0
        return self.current_frame
