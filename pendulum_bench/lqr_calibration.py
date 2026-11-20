"""Calibração LQR executada pela thread que já atende a serial."""

from collections import deque
from dataclasses import replace
from itertools import count
import math
import statistics

from .telemetry import TelemetrySample
from .control import ControlStatus, FAULT_LABELS, MOTOR_FAULT_LABELS, MotorDiagnostic, MotorDriveDiagnostic, MotorResult
from .lqr import design_settings, identify_pendulum, identify_wheel, tune_analog_lqr
from .motion import MotorCommand, motor_command
from .settings import SettingsReply, settings_command, validate_settings


START_LQR_CALIBRATION = "start_lqr_calibration"
CANCEL_LQR_CALIBRATION = "cancel_lqr_calibration"
_request_ids = count(0x80000000)
POLE_PAIRS_FAULT = 10
# A rotina roda na thread da serial, mas a thread da GUI segura o GIL enquanto
# desenha (vsync e compositor chegam a centenas de milissegundos). Os prazos em
# tempo de host são folgados de propósito para não abortar a calibração por um
# quadro lento; a aquisição de verdade é conferida pelos timestamps da placa.
HOST_LIVENESS_LIMIT_S = 1.0
MOTOR_REPLY_TIMEOUT_S = .4
# Lacuna real entre quadros da placa (timestamps do firmware), não do host.
BOARD_GAP_LIMIT_US = 500000
# O zero aplicado é o centro dos batentes. Com o curso medido aceito de
# 170-190°, cada batente fica a cerca de ±90°; a haste assenta alguns graus
# antes do fim do curso, por isso a faixa aceita é de 80° a 100°.
STOP_REST_MIN_RAD = math.radians(80)
STOP_REST_MAX_RAD = math.radians(100)


def stop_rest_angle_ok(angle_rad):
    """Confere se o ângulo medido corresponde ao apoio num batente."""
    return STOP_REST_MIN_RAD <= abs(math.remainder(angle_rad, math.tau)) <= STOP_REST_MAX_RAD


def calibration_motor_period_us(settings):
    """Período do motor na calibração sem ambiguidade de volta.

    O MotorDriver::enable recusa armar quando wheel_limit · motor_period >= π/2
    (o giro entre as amostras fica ambíguo). O período base (5 ms no analógico,
    2 ms no I2C) é reduzido só quando o limite de roda é grande; com o limite
    original de 100 rad/s ele continua cheio.
    """
    base_us = 5000 if settings.read_mode == "ANALOG" else 2000
    wheel_limit_rad_s = max(settings.wheel_limit_mrad_s / 1000.0, 1e-9)
    largest_us = math.floor(0.9 * (math.pi / 2.0) / wheel_limit_rad_s * 1e6)
    return max(1000, min(base_us, largest_us))


PHASES = {
    "stop": (0.00, "Preparando a calibração"),
    "read": (0.02, "Lendo os ajustes da placa"),
    "configure": (0.05, "Preparando a aquisição e os limites do ensaio"),
    "offsets_wheel": (0.08, "Aguardando offsets; deixe a haste apoiada no batente"),
    "align_wheel": (0.12, "0/2 · Alinhando o motor; deixe a haste apoiada no batente"),
    "wheel_rest": (0.18, "Aguardando a roda parar"),
    "wheel": (0.22, "0/2 · Medindo a roda; deixe a haste apoiada no batente, sem segurar, "
                     "até o aviso 1/2"),
    "wheel_stop": (0.30, "Concluindo a medição da roda"),
    "compute_wheel": (0.32, "Calculando o modelo da roda"),
    "wait_identification": (0.35, "1/2 · Leve a haste perto da vertical, aguarde 2 s e solte sem empurrar"),
    "identify": (0.45, "Medindo a resposta da haste e a queda livre"),
    "identify_stop": (0.50, "Concluindo a identificação da haste"),
    "compute": (0.55, "Calculando o equilíbrio e os ganhos LQR"),
    "tune": (0.56, "Sintonizando o LQR com o atraso e o ruído analógicos; motor desligado"),
    "apply": (0.60, "Aplicando os ganhos na sessão"),
    "offsets_validation": (0.63, "Aguardando offsets e repouso da haste"),
    "align_validation": (0.67, "Realinhando o motor para validar o LQR"),
    "retry_alignment_stop": (0.12, "Alinhamento rejeitado; desarmando para aguardar o repouso"),
    "retry_alignment_wait": (0.12, "Aguardando o rotor assentar antes da única repetição do alinhamento"),
    "wait_validation": (0.72, "2/2 · Leve a haste perto da vertical, aguarde 2 s, solte e afaste a mão"),
    "enable": (0.75, "Habilitando o LQR para a validação"),
    "validate": (0.76, "Validando a estabilização por 25 s; não toque na haste"),
    "finish_stop": (0.98, "Desarmando o motor e confirmando o resultado"),
    "confirm_stop": (0.99, "Aguardando confirmação de EN e PWM desligados"),
    "save": (0.99, "Gravando a calibração validada na NVS"),
    "verify_saved": (0.99, "Conferindo os ajustes após a gravação"),
    "rollback_stop": (0.00, "Interrompendo a calibração"),
    "rollback": (0.00, "Restaurando os ajustes anteriores"),
}


def position_motion(history):
    """Velocidade por regressão curta e repouso pela dispersão em 250 ms."""
    last_us, last_angle = history[-1]
    points = [((time_us - last_us) / 1e6, math.remainder(angle - last_angle, math.tau))
              for time_us, angle in history if last_us - time_us <= 300000]

    def slope(window):
        mean_time = sum(t for t, _ in window) / len(window)
        denominator = sum((t - mean_time) ** 2 for t, _ in window)
        return sum((t - mean_time) * angle for t, angle in window) / denominator if denominator else 0

    speed = slope([(t, angle) for t, angle in points if t >= -.12])
    mean_angle = sum(angle for _, angle in points) / len(points)
    variance = sum((angle - mean_angle) ** 2 for _, angle in points) / len(points)
    still = (points[0][0] <= -.25 and abs(slope(points)) < .08
             and variance < math.radians(.35) ** 2)
    return speed, still


class LqrCalibration:
    """Orquestra os ensaios, confirma os comandos e devolve ajustes validados.

    Não roda na thread gráfica: os pulsos e as paradas continuam sendo atendidos
    durante pausa ou bloqueio da janela. O heartbeat permanece na recepção serial.
    SAVE só ocorre após validar o LQR e confirmar a ponte desligada.
    Os limites de corrente e tensão são preservados.
    """

    def __init__(self, write, notify, now_s):
        self.write = write
        self.notify = notify
        self.active = True
        self.original = None
        self.settings = None
        self.model = None
        self.tuner = None
        self.tuning_result = None
        self.wheel = None
        self.phase = "stop"
        self.phase_started_s = now_s
        self.pending = None
        self.request_ids = set()
        self.latest_sample = None
        self.latest_control = None
        self.last_control_s = now_s
        self.latest_drive = None
        self.last_sample_s = now_s
        self.last_board_us = 0
        self.pendulum_speed_rad_s = 0.0
        self.pendulum_still = False
        self.waiting_for_support = False
        self.history = deque(maxlen=64)
        self.still_since_s = None
        self.release_armed = False
        self.held_angle_rad = None
        self.rest_angle_rad = None
        self.readings = []
        self.controls = []
        self.pulses = []
        self.steps = []
        self.step_index = 0
        self.probe_stopped = False
        self.alignment_running = False
        self.alignment_failed_at = None
        self.alignment_retries = {"align_wheel": 0, "align_validation": 0}
        self.alignment_retry_target = None
        self.validation = []
        self.validation_limits = {}
        self.validation_enabled_seen = False
        self.failure = None
        self.cancelled = False
        self.stop_confirmed = False
        self.persistence_started = False
        self.last_notice_s = now_s
        self._enter("stop", now_s)

    def _send(self, action, now_s, after=None, settings=None, torque_nm=None):
        if self.pending is not None and action != "DISABLE":
            raise ValueError("Há um comando de calibração aguardando confirmação")
        request_id = next(_request_ids)
        self.request_ids.add(request_id)
        if torque_nm is None:
            packet = settings_command(request_id, action, settings if action == "SET" else None)
        else:
            speed_limit = min(30000, self.settings.wheel_limit_mrad_s - 1)
            command = MotorCommand(mode=1, torque_unm=round(torque_nm * 1e6),
                                   torque_limit_unm=self.settings.torque_limit_unm,
                                   speed_limit_mrad_s=speed_limit)
            packet = motor_command(request_id, command, self.settings)
        if self.write(packet) != len(packet):
            raise OSError("Comando de calibração não foi transmitido por completo")
        self.pending = (request_id, action, now_s, after, settings)
        if torque_nm is not None:
            self.pulses.append((now_s, torque_nm))

    def _notice(self, text=None, progress=None):
        default_progress, default_text = PHASES[self.phase]
        self.notify({"active": True, "phase": self.phase,
                     "progress": default_progress if progress is None else progress,
                     "message": text or default_text})

    def _enter(self, phase, now_s):
        self.phase, self.phase_started_s = phase, now_s
        self.waiting_for_support = False
        self._notice()
        if phase == "stop":
            self._send("DISABLE", now_s, "read")
        elif phase == "read":
            self._send("GET", now_s, "configure")
        elif phase == "configure":
            self._prepare_settings()
            self._send("SET", now_s, "offsets_wheel", settings=self.settings)
        elif phase in ("align_wheel", "align_validation"):
            self.alignment_running = False
            self.alignment_failed_at = None
            self._send("CALIBRATE", now_s)
        elif phase == "retry_alignment_stop":
            self._send("DISABLE", now_s, "retry_alignment_wait")
        elif phase == "wheel":
            self.readings, self.controls, self.pulses = [], [], []
            self.rest_angle_rad = self.latest_sample.pendulum_angle_rad
            excitation = min(0.025, self.settings.torque_limit_unm / 1e6 * 0.35)
            self.steps = [(0, excitation), (.25, -excitation), (.5, 0),
                          (.9, 1.6 * excitation), (1.15, -1.6 * excitation), (1.4, 0)]
            self.step_index = 0
        elif phase == "wheel_stop":
            self.pulses.append((now_s, 0))
            self._send("DISABLE", now_s, "compute_wheel")
        elif phase == "compute_wheel":
            data, pulses = self._timed_readings("motor")
            self.wheel = identify_wheel(data, pulses)
            self._enter("wait_identification", now_s)
        elif phase in ("wait_identification", "wait_validation"):
            self.history.clear()
            self.still_since_s = None
            self.release_armed = False
        elif phase == "identify":
            self.readings, self.controls, self.pulses = [], [], []
            excitation = min(0.02, self.settings.torque_limit_unm / 1e6 * 0.27)
            self.steps = [(0, excitation), (.08, -excitation), (.16, excitation), (.24, -excitation)]
            self.step_index, self.probe_stopped = 0, False
        elif phase == "identify_stop":
            self._send("DISABLE", now_s, "compute")
        elif phase == "compute":
            data, pulses = self._timed_readings("pendulum")
            self.model = identify_pendulum(data, pulses, self.wheel, self.settings, self.held_angle_rad)
            self.settings = replace(self.settings, pendulum_zero_mdeg=self.model["pendulum_zero_mdeg"])
            if self.settings.read_mode == "ANALOG":
                self._enter("tune", now_s)
            else:
                self.settings = replace(self.settings, **design_settings(self.model))
                self._enter("apply", now_s)
        elif phase == "tune":
            self.tuner = tune_analog_lqr(self.model, self.settings)
        elif phase == "apply":
            self._send("SET", now_s, "offsets_validation", settings=self.settings)
        elif phase == "enable":
            self.validation = []
            self.validation_enabled_seen = False
            self.validation_limits = {"torque_peak_nm": 0, "current_peak_a": 0,
                                      "voltage_samples": 0, "voltage_saturated_samples": 0}
            self._send("ENABLE", now_s, "validate")
        elif phase == "finish_stop":
            self._send("DISABLE", now_s, "confirm_stop")
        elif phase == "save":
            self.persistence_started = True
            self._send("SAVE", now_s, "verify_saved", settings=self.settings)
        elif phase == "verify_saved":
            self._send("GET", now_s, "saved_complete", settings=self.settings)
        elif phase == "rollback_stop":
            self._send("DISABLE", now_s, "rollback")
        elif phase == "rollback":
            if self.original is None:
                self._finish(False)
            else:
                self._send("SET", now_s, "rollback_complete", settings=self.original)

    def _prepare_settings(self):
        original = self.original
        if original.torque_constant_unm_a <= 0 or original.motor_resistance_mohm <= 0:
            raise ValueError("Identifique Kt e resistência na aba Motor antes de calibrar o LQR")
        kt = original.torque_constant_unm_a / 1e6
        current_a = original.current_limit_ma / 1000
        resistance_ohm = original.motor_resistance_mohm / 1000
        voltage_v = original.motor_voltage_limit_mv / 1000
        motoring_torque_nm = min(original.torque_limit_unm / 1e6,
                                kt * current_a, kt * voltage_v / resistance_ohm)
        if motoring_torque_nm < .002 or original.wheel_limit_mrad_s < 10000:
            raise ValueError("Os limites atuais não permitem identificar o LQR; confira os ajustes do motor")
        alignment_mv = min(3000, original.motor_voltage_limit_mv,
                           round(resistance_ohm * current_a * .8 * 1000))
        if alignment_mv < 100:
            raise ValueError("Corrente disponível insuficiente para alinhar o motor")
        analog = original.read_mode == "ANALOG"
        self.settings = replace(original,
                                motor_period_us=calibration_motor_period_us(original),
                                pendulum_period_us=5000,
                                # Quatro conversões reduzem o ruído ADC. Os
                                # períodos maiores permitem concluir a aquisição.
                                oversampling=4 if analog else original.oversampling,
                                telemetry_enabled=1, telemetry_period_ms=5,
                                # O LQR mantém o período ativo: identify_pendulum o grava
                                # no modelo e design_settings/tune_analog_lqr calculam os
                                # ganhos para ele, que é o que o SET e o SAVE aplicam.
                                control_period_us=original.control_period_us,
                                filter_type=0 if analog else original.filter_type,
                                filter_order=1 if analog else original.filter_order,
                                motor_filter_cutoff_hz=40, pendulum_filter_cutoff_hz=30 if analog else 20,
                                motor_rate_cutoff_hz=20 if analog else 40,
                                pendulum_rate_cutoff_hz=15 if analog else 20,
                                # A frenagem pode superar o torque de partida,
                                # sem elevar o teto aplicado pelo operador.
                                torque_limit_unm=min(original.torque_limit_unm,
                                    math.floor(min(kt * current_a, 2 * motoring_torque_nm) * 1e6)),
                                alignment_voltage_mv=alignment_mv,
                                pendulum_limit_mdeg=min(original.pendulum_limit_mdeg, 15000),
                                lqr_angle_gain_micro=0, lqr_pendulum_rate_gain_micro=0,
                                lqr_wheel_rate_gain_micro=0)
        validate_settings(self.settings)

    def _timed_readings(self, name):
        if not self.readings:
            raise ValueError("A identificação não recebeu leituras")
        offset = statistics.median(host_s - sample.time_us / 1e6 for host_s, sample in self.readings)
        pulses = [(host_s - offset, torque) for host_s, torque in self.pulses]
        # A identificação usa a posição anterior ao filtro angular, na mesma
        # fonte que alimenta o controle. O atraso do filtro não entra na planta.
        data = [(getattr(sample, f"{name}_time_us") / 1e6,
                 getattr(sample, f"{name}_raw_angle_rad")) for _, sample in self.readings]
        if any(angle is None for _, angle in data):
            raise ValueError("A identificação não recebeu os ângulos brutos da fonte selecionada")
        if not any(abs(status.current_q_ma) >= 5 for _, status in self.controls):
            raise ValueError("Não foi medida corrente durante os pulsos de identificação")
        return data, pulses

    def _reply(self, reply, now_s):
        if self.pending is None or reply.request_id != self.pending[0]:
            return
        _, action, _, after, expected = self.pending
        if reply.action != action:
            raise ValueError("Confirmação serial incompatível com a etapa de calibração")
        self.pending = None
        if reply.status != "OK":
            raise ValueError(f"A placa rejeitou {action}: {reply.status}")
        if action == "GET" and self.phase == "read":
            self.original = self.settings = reply.settings
            if self.original is None:
                raise ValueError("A placa não informou os ajustes ativos")
        if action == "DISABLE":
            self.stop_confirmed = True
        elif action in ("CALIBRATE", "MOTOR", "ENABLE"):
            self.stop_confirmed = False
        if action in ("SET", "SAVE") or self.phase == "verify_saved":
            if reply.settings != expected:
                raise ValueError("A placa confirmou ajustes diferentes dos solicitados")
            self.settings = reply.settings
            self.history.clear()
            self.last_sample_s = now_s
        if after == "saved_complete":
            self._finish(True)
        elif after == "rollback_complete":
            self._finish(False)
        elif after is not None:
            self._enter(after, now_s)

    def _sample(self, sample, now_s):
        if self.phase == "tune":
            # A sintonia bloqueia a thread da serial em blocos de segundos; os
            # quadros que chegam nesse intervalo não são usados e podem estar
            # truncados. Só manter o mais recente, sem checar lacuna.
            self.last_board_us = sample.time_us
            self.latest_sample, self.last_sample_s = sample, now_s
            return
        if sample.time_us < self.last_board_us:
            raise ValueError("A placa reiniciou durante a calibração")
        if self.last_board_us and sample.time_us - self.last_board_us > BOARD_GAP_LIMIT_US:
            # Timestamps do firmware: lacuna real de aquisição, não atraso do host.
            raise ValueError("A aquisição deixou de atualizar durante a calibração")
        self.last_board_us = sample.time_us
        self.latest_sample, self.last_sample_s = sample, now_s
        if self.settings is None or self.phase in ("stop", "read", "configure", "save", "verify_saved"):
            return
        if sample.read_mode != self.settings.read_mode:
            if self.phase in ("offsets_wheel", "offsets_validation"):
                return
            raise ValueError("O modo de aquisição mudou durante a calibração")
        if not self._valid_acquisition(sample):
            if self.phase in ("offsets_wheel", "offsets_validation", "wait_identification", "wait_validation"):
                # Com a ponte desligada, a passagem pelo limite de OUT pode
                # invalidar o ADC. Esperar nova posição válida sem trocar fonte.
                self.history.clear()
                self.still_since_s = None
                self.release_armed = False
                return
            if self.phase == "identify" and self.probe_stopped and self.stop_confirmed and self.pending is None:
                # A queda livre já ocorre com a ponte desligada. Usar somente
                # o trecho válido anterior à passagem pelo limite de OUT.
                # O ajuste rejeita um percurso curto ou insuficiente.
                self._enter("identify_stop", now_s)
                return
            raise ValueError("Amostra inválida ou antiga na fonte " + self.settings.read_mode)
        angle = sample.pendulum_angle_rad
        if not self.history or sample.pendulum_time_us != self.history[-1][0]:
            self.history.append((sample.pendulum_time_us, angle))
        speed, still = position_motion(self.history)
        self.pendulum_speed_rad_s = speed
        self.pendulum_still = still
        if self.phase in ("wheel", "identify"):
            self.readings.append((now_s, sample))
        if self.phase == "wheel" and not self._wheel_support_ok(angle, speed):
            raise ValueError(
                "A haste saiu do apoio durante a medição da roda "
                f"(θ {math.degrees(angle):+.1f}°, {speed:+.2f} rad/s); "
                "deixe-a apoiada no batente, sem segurar, e repita")
        if self.phase in ("wait_identification", "wait_validation"):
            if self.phase == "wait_identification":
                excursion = abs(math.remainder(angle - self.rest_angle_rad, math.tau))
                near_center = math.radians(50) < excursion < math.radians(130)
            else:
                capture_deg = min(8, self.settings.pendulum_limit_mdeg / 1000 * .7)
                near_center = abs(math.remainder(angle, math.tau)) < math.radians(capture_deg)
            if near_center and still:
                if self.still_since_s is None:
                    self.still_since_s = now_s
                if now_s - self.still_since_s >= 2 and not self.release_armed:
                    self.release_armed = True
                    if self.phase == "wait_identification":
                        self.held_angle_rad = angle
                    self._notice("Posição detectada. Solte sem empurrar e afaste a mão.")
            else:
                self.still_since_s = None
            reference = self.held_angle_rad if self.phase == "wait_identification" else 0
            release_deg = (8 if self.phase == "wait_identification" else
                           min(8, self.settings.pendulum_limit_mdeg / 1000 * .7))
            if self.release_armed and abs(math.remainder(angle - reference, math.tau)) >= math.radians(release_deg):
                self.release_armed = False
            if not self.release_armed and now_s - self.last_notice_s >= .5:
                held_s = 0 if self.still_since_s is None else now_s - self.still_since_s
                self._notice(f"Leve perto da vertical · fonte {self.settings.read_mode} · repouso {held_s:.1f}/2 s.")
                self.last_notice_s = now_s
            if (self.release_armed and .15 < abs(speed) < 1
                    and abs(math.remainder(angle - reference, math.tau)) < math.radians(release_deg)):
                self._enter("identify" if self.phase == "wait_identification" else "enable", now_s)
        elif self.phase == "identify":
            displacement = math.remainder(angle - self.held_angle_rad, math.tau)
            excursion = abs(displacement)
            if excursion > math.radians(15) and not self.probe_stopped:
                self._stop_probe(now_s)
            rest_displacement = math.remainder(self.rest_angle_rad - self.held_angle_rad, math.tau)
            finish_angle = math.radians(65)
            if displacement * rest_displacement > 0:
                # Encerrar antes de atingir o batente medido, mesmo quando ele
                # fica a menos de 65° da vertical. O impacto não entra no ajuste.
                finish_angle = min(finish_angle, abs(rest_displacement) - math.radians(5))
            if excursion >= finish_angle and self.probe_stopped and self.pending is None:
                self._enter("identify_stop", now_s)
        elif self.phase == "validate":
            self.validation.append((now_s, math.remainder(angle, math.tau)))

    def _wheel_support_ok(self, angle, speed):
        """Apoio durante a excitação da roda: faixa do batente e repouso.

        A reação dos pulsos e a folga do batente mexem alguns décimos de grau no
        ângulo. Comparar com o ângulo inicial dentro de 1° abortava a medição
        por movimento pequeno; o que invalida o ensaio é a haste sair do apoio
        (fora de 80-100° com o zero conhecido) ou ganhar velocidade.
        """
        if abs(speed) > .15:
            return False
        known_zero = (self.original is not None
                      and (self.original.pendulum_zero_mdeg != 0
                           or self.original.lqr_angle_gain_micro != 0))
        return not known_zero or stop_rest_angle_ok(angle)

    def _valid_acquisition(self, sample):
        return (sample.read_mode == self.settings.read_mode and sample.pendulum_valid and sample.motor_valid
                and max(sample.pendulum_age_ms, sample.motor_age_ms) * 1000 <= self.settings.sample_timeout_us)

    def _stop_probe(self, now_s):
        self.probe_stopped = True
        self.pulses.append((now_s, 0))
        self._send("DISABLE", now_s)

    def _tick(self, now_s):
        elapsed = now_s - self.phase_started_s
        if self.pending is not None:
            timeout_s = MOTOR_REPLY_TIMEOUT_S if self.pending[1] == "MOTOR" else 3
            if now_s - self.pending[2] > timeout_s:
                raise ValueError("Sem confirmação serial no prazo da calibração")
        if self.phase in ("rollback", "rollback_stop"):
            return
        if self.settings is not None and self.phase not in (
                "stop", "read", "configure", "tune", "save", "verify_saved"):
            # A sintonização roda em blocos de segundos na thread da serial
            # (várias simulações por candidato); nesse intervalo nenhuma amostra
            # é processada, mas a placa continua adquirindo. As fases seguintes
            # voltam a exigir amostra fresca antes de aplicar/validar.
            if now_s - self.last_sample_s > HOST_LIVENESS_LIMIT_S:
                raise ValueError("A aquisição deixou de atualizar durante a calibração")
        if self.phase == "tune":
            try:
                result = next(self.tuner)
                self.tuning_result = result["best"]
                self._notice(f"Sintonizando o LQR · {result['progress']:.0%} · motor desligado.",
                             .56 + .035 * result["progress"])
            except StopIteration:
                self.model["tuning"] = self.tuning_result
                self.model["state_weights"] = self.tuning_result["state_weights"]
                self.model["torque_weight"] = self.tuning_result["torque_weight"]
                self.settings = replace(self.settings, **self.tuning_result["settings"])
                # A sintonia roda em bloco: o buffer serial ficou para trás e os
                # primeiros quadros após retomar podem não ser contíguos. Zerar
                # a referência evita abortar por uma lacuna que é só do host.
                self.last_board_us = 0
                self.history.clear()
                self.last_sample_s = now_s
                self._enter("apply", now_s)
        elif self.phase in ("offsets_wheel", "offsets_validation") and elapsed >= 1.5 and self.pending is None:
            if self.latest_sample is not None and self._valid_acquisition(self.latest_sample):
                known_zero = (self.phase == "offsets_validation" or self.original.pendulum_zero_mdeg != 0
                              or self.original.lqr_angle_gain_micro != 0)
                angle = math.remainder(self.latest_sample.pendulum_angle_rad, math.tau)
                if known_zero:
                    # Com o zero do centro aplicado, o apoio fica em ~±90°. Não
                    # avançar para o alinhamento com a haste fora do batente: o
                    # torque de reação da medição da roda derrubaria a haste.
                    if not stop_rest_angle_ok(angle) or abs(self.pendulum_speed_rad_s) > .15:
                        if now_s - self.last_notice_s >= .5:
                            self._notice(
                                "0/2 · Apoie a haste no batente (θ ≈ ±90°; atual "
                                f"{math.degrees(angle):+.1f}°). Se o θ no apoio não fica perto de ±90°, "
                                "refaça o centro dos batentes e aplique.")
                            self.last_notice_s = now_s
                        return
                elif abs(self.pendulum_speed_rad_s) > .15:
                    if not self.waiting_for_support:
                        self._notice("0/2 · Apoie a haste no batente e aguarde. Levante somente no aviso 1/2 ou 2/2.")
                        self.waiting_for_support = True
                    return
                self._enter("align_wheel" if self.phase == "offsets_wheel" else "align_validation", now_s)
        elif self.phase == "retry_alignment_wait" and elapsed >= 2 and self.pending is None:
            target = "offsets_wheel" if self.alignment_retry_target == "align_wheel" else "offsets_validation"
            self._send("SET", now_s, target, settings=self.settings)
        elif self.phase == "wheel_rest" and elapsed >= .7:
            known_zero = self.original.pendulum_zero_mdeg != 0 or self.original.lqr_angle_gain_micro != 0
            angle = math.remainder(self.latest_sample.pendulum_angle_rad, math.tau)
            wheel_stopped = (self.latest_control is not None
                             and abs(self.latest_control.wheel_speed_urad_s) < 1000000)
            if (wheel_stopped and self.pendulum_still
                    and (not known_zero or stop_rest_angle_ok(angle))):
                self._enter("wheel", now_s)
            elif now_s - self.last_notice_s >= .5:
                # A excitação da roda só começa com a haste apoiada e parada.
                self._notice("0/2 · Aguardando a roda parar com a haste apoiada no batente "
                             f"(θ ≈ ±90°; atual {math.degrees(angle):+.1f}°). Se o θ no apoio não fica "
                             "perto de ±90°, refaça o centro dos batentes e aplique.")
                self.last_notice_s = now_s
        elif self.phase in ("wheel", "identify"):
            if self.phase == "identify" and elapsed >= .32 and not self.probe_stopped:
                self._stop_probe(now_s)
            elif (not self.probe_stopped or self.phase == "wheel") and self.pending is None:
                if self.step_index < len(self.steps) and elapsed >= self.steps[self.step_index][0]:
                    self._send("MOTOR", now_s, torque_nm=self.steps[self.step_index][1])
                    self.step_index += 1
            if self.phase == "wheel" and elapsed >= 2.2 and self.pending is None:
                self._enter("wheel_stop", now_s)
            elif self.phase == "identify" and elapsed >= 3:
                raise ValueError("A haste não completou a queda livre; solte sem segurar")
        elif self.phase == "validate":
            if (now_s - self.last_control_s > HOST_LIVENESS_LIMIT_S
                    or (elapsed > HOST_LIVENESS_LIMIT_S and not self.validation_enabled_seen)):
                raise ValueError("Sem confirmação contínua do controle ativado durante a validação")
            if elapsed >= 25:
                tail = [angle for host_s, angle in self.validation if host_s >= now_s - 10]
                if len(tail) < 1000:
                    raise ValueError("Poucas amostras para confirmar a estabilização")
                mean = statistics.mean(tail)
                deviation = statistics.pstdev(tail)
                if abs(mean) > math.radians(2) or deviation > math.radians(.5):
                    raise ValueError("O LQR não atingiu a precisão de estabilização exigida")
                self.model["validation"] = {"duration_s": elapsed, "mean_angle_deg": math.degrees(mean),
                                             "standard_deviation_deg": math.degrees(deviation),
                                             **self.validation_limits}
                self._enter("finish_stop", now_s)
            elif now_s - self.last_notice_s > .5:
                self._notice(f"Validando a estabilização · {elapsed:.0f}/25 s. Não toque na haste.",
                             .76 + .22 * elapsed / 25)
                self.last_notice_s = now_s
        elif self.phase == "confirm_stop":
            if self.latest_drive is not None:
                received_s, drive = self.latest_drive
                if (received_s >= self.phase_started_s and not drive.enable_level
                        and not drive.enable_requested and drive.duty_a == drive.duty_b == drive.duty_c == 0):
                    self._enter("save", now_s)
                    return
            if elapsed > 2:
                raise ValueError("A placa não confirmou a ponte desligada ao concluir")
        # Nas duas esperas a ponte está desligada. Aguardar o operador não
        # exige repetir os ensaios; aquisição e conexão continuam supervisionadas.
        if self.phase in ("align_wheel", "align_validation") and elapsed > 15:
            raise ValueError("O alinhamento não foi concluído")
        if self.phase == "wheel_rest" and elapsed > 15:
            angle = math.remainder(self.latest_sample.pendulum_angle_rad, math.tau)
            raise ValueError(
                "A medição da roda não foi iniciada por falta de apoio nos batentes: mantenha a haste "
                f"apoiada e parada num batente (θ ≈ ±90°; atual {math.degrees(angle):+.1f}°). Se o θ no "
                "apoio não fica perto de ±90°, refaça o centro dos batentes e aplique.")
        if self.phase in ("align_wheel", "align_validation") and self.alignment_failed_at is not None:
            if now_s - self.alignment_failed_at > .12:
                fault = self.latest_control.fault if self.latest_control is not None else 0
                reason = FAULT_LABELS[fault] if fault else "ensaio interrompido pela placa"
                raise ValueError("O motor não concluiu o alinhamento: " + reason)

    def update(self, event, now_s):
        if not self.active:
            return
        try:
            if isinstance(event, SettingsReply):
                self._reply(event, now_s)
            elif self.phase not in ("rollback_stop", "rollback"):
                if isinstance(event, TelemetrySample):
                    self._sample(event, now_s)
                elif isinstance(event, ControlStatus):
                    self.latest_control = event
                    self.last_control_s = now_s
                    if self.phase in ("wheel", "identify"):
                        self.controls.append((now_s, event))
                    if self.phase == "validate":
                        if event.enabled:
                            self.validation_enabled_seen = True
                        elif (self.validation_enabled_seen
                              or now_s - self.phase_started_s > HOST_LIVENESS_LIMIT_S):
                            raise ValueError("Validação interrompida: " + FAULT_LABELS[event.fault])
                        self.validation_limits["torque_peak_nm"] = max(
                            self.validation_limits["torque_peak_nm"], abs(event.torque_unm) / 1e6)
                elif isinstance(event, MotorDriveDiagnostic):
                    self.latest_drive = (now_s, event)
                    if self.phase == "validate":
                        self.validation_limits["voltage_samples"] += 1
                        if (math.hypot(event.voltage_d_mv, event.voltage_q_mv)
                                >= .98 * self.settings.motor_voltage_limit_mv):
                            self.validation_limits["voltage_saturated_samples"] += 1
                elif isinstance(event, MotorDiagnostic):
                    if event.fault:
                        if (event.fault == POLE_PAIRS_FAULT and self.phase in self.alignment_retries
                                and self.alignment_retries[self.phase] == 0):
                            # Só repetir a medição de polos rejeitada, após
                            # desarmar e aguardar. Corrente/encoder nunca rearmam.
                            self.alignment_retry_target = self.phase
                            self.alignment_retries[self.phase] += 1
                            self._enter("retry_alignment_stop", now_s)
                        elif not (event.fault == POLE_PAIRS_FAULT and self.phase.startswith("retry_alignment")):
                            raise ValueError("O driver interrompeu a calibração: " + MOTOR_FAULT_LABELS[event.fault])
                    if self.phase == "validate" and event.currents_valid:
                        self.validation_limits["current_peak_a"] = max(
                            self.validation_limits["current_peak_a"], abs(event.phase_a_ua) / 1e6,
                            abs(event.phase_b_ua) / 1e6, abs(event.phase_c_ua) / 1e6)
                elif isinstance(event, MotorResult) and self.phase in ("align_wheel", "align_validation"):
                    if event.stage in (2, 3, 4):
                        self.alignment_running = True
                    elif event.stage == 5 and self.alignment_running and self.pending is None:
                        self.settings = replace(self.settings, motor_pole_pairs=event.pole_pairs)
                        self._enter("wheel_rest" if self.phase == "align_wheel" else "wait_validation", now_s)
                    elif event.stage in (11, 12) and self.alignment_running:
                        if self.alignment_failed_at is None:
                            self.alignment_failed_at = now_s
            if self.active:
                self._tick(now_s)
        except (ValueError, ArithmeticError) as error:
            if self.phase in ("rollback", "rollback_stop"):
                self.failure = f"{self.failure} Ajustes anteriores sem confirmação: {error}"
                self._finish(False)
            else:
                self.cancel(str(error), now_s)

    def cancel(self, reason, now_s, requested=False):
        if not self.active or self.phase in ("rollback", "rollback_stop"):
            return
        self.failure, self.cancelled = reason, requested
        self.pending = None
        if self.persistence_started:
            # A ponte já foi confirmada desligada. Um ACK perdido pode ocorrer
            # depois do commit; não substituir o conjunto validado pelo antigo.
            self.failure = ("LQR validado; gravação na NVS sem confirmação. "
                            + reason + " Recarregue os ajustes e use Salvar na placa.")
            self._finish(False)
            return
        self._enter("rollback_stop", now_s)

    def _finish(self, success):
        self.active = False
        self.pending = None
        message = ("Calibração validada por 25 s e salva na NVS. Motor desligado." if success else
                   ("Calibração cancelada. " if self.cancelled else "Calibração não concluída. ")
                   + (self.failure or "") + (" Motor desarmado; confira os ajustes ativos." if self.stop_confirmed else
                                             " Parada sem confirmação; confira a placa."))
        self.notify({"active": False, "phase": "complete" if success else "cancelled" if self.cancelled else "error",
                     "progress": 1 if success else 0, "message": message,
                     "settings": self.settings, "model": self.model if success else None})
