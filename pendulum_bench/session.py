"""Sessão de bancada: uma origem de estado confirmado e de pedidos, sem DPG.

A thread serial é a única dona da conexão, do CSV, do heartbeat e do
LqrCalibration. Ela publica eventos numerados; a thread que chama poll() é a
única que altera o BenchState. Assim a interface só recebe instantâneos
imutáveis, e as amostras não são descartadas por causa de uma confirmação de
ajustes que chegou depois delas.
"""

import csv
from collections import deque
from dataclasses import astuple, dataclass, replace
from heapq import merge
from itertools import count
import math
from pathlib import Path
from queue import Empty, Queue
import threading
import time
from types import MappingProxyType
from typing import Mapping

from .telemetry import CSV_COLUMNS, StreamStats, TelemetrySample
from .control import (
    BalanceStatus,
    BurstSample,
    CalibrationStatus,
    ControlStatus,
    CurrentSenseDiagnostic,
    InductanceDiagnostic,
    MotorDiagnostic,
    MotorDriveDiagnostic,
    MotorResult,
)
from .diagnostics import EncoderDiagnostic, SystemDiagnostic
from .discovery import CHOOSE, CONNECT, SCAN_RETRY_S, PortResult, scan_decision, scan_ports
from .lqr_calibration import CANCEL_LQR_CALIBRATION, START_LQR_CALIBRATION, LqrCalibration
from .motion import MotionStatus, motor_command
from .protocol import DEFAULT_BAUD
from .serial_io import open_serial, read_events
from .settings import (
    ACTIONS, BenchSettings, SettingsReply, calibration_command, settings_command,
)


COMMAND_TIMEOUT_S = 3.0
HEARTBEAT_INTERVAL_S = 0.05
HEARTBEAT_PACKET = settings_command(0, "HEARTBEAT")
CONNECTION_IDLE = "idle"
CONNECTION_SEARCHING = "searching"
CONNECTION_CONNECTING = "connecting"
CONNECTION_CONNECTED = "connected"
CONNECTION_DISCONNECTED = "disconnected"
CONNECTION_CLOSED = "closed"

REQUEST_OK = "OK"
REQUEST_TIMEOUT = "timeout"
REQUEST_CANCELLED = "cancelled"
REQUEST_ERROR = "error"

# Ações que mudam o acionamento: botão e ponte do agente compartilham a mesma
# decisão e o mesmo envio. As demais ações seguem o fluxo genérico da GUI.
CONTROL_ACTIONS = ("ARM", "ENABLE", "DISABLE")

# Rotinas locais da GUI que ainda não publicaram estado pela placa e bloqueiam
# comandos novos. O DISABLE não é bloqueado: a GUI as cancela antes de parar.
ROUTINE_LQR_CALIBRATION = "lqr_calibration"
ROUTINE_ENCODER_CALIBRATION = "encoder_calibration"
ROUTINE_CENTER_STOPS = "center_stops"
ROUTINE_VERTICAL_CENTER = "vertical_center"

_LOCAL_ROUTINE_REASONS = {
    ROUTINE_LQR_CALIBRATION:
        "Calibração automática do LQR em andamento; use Parar motor para interromper.",
    ROUTINE_ENCODER_CALIBRATION:
        "Calibração do encoder em andamento; aguarde o término ou use Parar motor.",
    ROUTINE_CENTER_STOPS:
        "Medição dos batentes em andamento; use Parar motor para interromper.",
    ROUTINE_VERTICAL_CENTER:
        "Calibração do centro em andamento; use Parar motor para interromper.",
}


@dataclass(frozen=True)
class StreamStatsSnapshot:
    """Cópia imutável dos contadores; o worker continua dono do StreamStats."""

    received_frames: int = 0
    missing_frames: int = 0
    restarts: int = 0


@dataclass(frozen=True)
class SampleRecord:
    sample: TelemetrySample
    stats: StreamStatsSnapshot
    settings_generation: int
    active_settings: BenchSettings | None = None
    control_status: ControlStatus | None = None
    balance_status: BalanceStatus | None = None


@dataclass(frozen=True)
class PendingRequest:
    request_id: int
    action: str
    deadline_s: float = 0.0
    transmitted: bool = False


@dataclass(frozen=True)
class RequestOutcome:
    request_id: int
    action: str
    status: str
    message: str


@dataclass(frozen=True)
class ControlRequest:
    """Resultado de ARM/ENABLE/DISABLE: pedido enfileirado ou motivo da recusa.

    O `request_id` correlaciona a resposta que a placa enviar; `reason` é a
    decisão central devolvida diretamente ao chamador. Botão da GUI e ponte do
    agente usam este mesmo objeto, sem repetir guards.
    """

    action: str
    request_id: int | None = None
    reason: str | None = None

    @property
    def sent(self) -> bool:
        return self.request_id is not None

    def __bool__(self) -> bool:
        return self.sent


# Mapeamento dos dados usados na decisão de cada ação. Nada vem do formulário.
# - ARM: control_status (alinhamento, ensaio, falha do driver), motor_diagnostic
#   (falha ativa), motor_drive (ponte energizada) e balance_status (gravação da
#   referência de equilíbrio).
# - ENABLE: as mesmas guardas de alinhamento, sem a ponte energizada, mais
#   active_settings (limite angular) e state_ready/ângulo do control_status.
# - DISABLE: só a conexão. A GUI cancela antes as rotinas locais de centro e
#   batentes; a sessão substitui o pedido pendente e cancela a calibração do LQR.
# `local_routine` é a única entrada fora do BenchState: uma medição local da GUI
# que ainda não publicou estado pela placa.


def alignment_block_reason(control_status, motor_diagnostic=None, balance_status=None,
                           *, motor_drive=None):
    """Motivo de recusa por alinhamento, só com o estado confirmado da placa.

    Dados da placa: estado do controle (falha do driver, ensaio, alinhamento),
    referência de equilíbrio durante a gravação e, quando `motor_drive` é
    informado, a ponte já energizada. Não usa o formulário nem medições locais
    da GUI. O ARM passa `motor_drive`; o ENABLE não, porque ativar com a ponte
    armada é permitido e a decisão de armar é separada.
    """
    if balance_status is not None and balance_status.save_state == 3:
        return "Aguarde a gravação da referência de equilíbrio na NVS."
    if control_status is None:
        return "Aguarde a placa informar o estado do alinhamento."
    if (control_status.driver_error
            or (motor_diagnostic is not None and motor_diagnostic.fault)):
        return "Use Parar motor para limpar a falha antes de armar."
    if motor_drive is not None and motor_drive.enable_requested:
        return "Motor energizado; use Parar motor antes de armar."
    if control_status.calibrating:
        return "Aguarde o ensaio em andamento terminar ou use Parar motor."
    if not control_status.calibrated:
        return ("Para armar, clique em 1. Identificar polos e alinhar com a roda livre. "
                "Sem o zero elétrico a placa não energiza a ponte.")
    return None


def lqr_guard_reason(control_status, active_settings, motor_diagnostic=None,
                     balance_status=None):
    """Motivo para recusar o ENABLE (LQR) com o estado confirmado da placa.

    Ativar exige o alinhamento de armar, leituras válidas dos dois encoders e a
    haste dentro do limite angular dos ajustes aplicados. Armar continua
    possível com a haste no batente; habilitar o LQR não.
    """
    reason = alignment_block_reason(control_status, motor_diagnostic, balance_status)
    if reason is not None:
        return reason
    if active_settings is None or not control_status.state_ready:
        return "Aguardando leituras válidas dos dois encoders para ativar o controle."
    limit_deg = active_settings.pendulum_limit_mdeg / 1000
    angle_deg = math.degrees(control_status.pendulum_angle_urad / 1e6)
    if abs(angle_deg) > limit_deg:
        return (f"Leve a haste perto da vertical para ativar o controle. "
                f"Ângulo atual {angle_deg:.1f}°; limite ±{limit_deg:g}°. "
                "O motor pode ser armado com a haste no batente.")
    return None


def control_block_reason(state, action, *, local_routine=None):
    """Decisão operacional de ARM/ENABLE/DISABLE sobre o estado confirmado.

    Entrada: `BenchState` (conexão, controle, diagnóstico do motor, ponte,
    referência de equilíbrio, ajustes e pedido pendente) e `local_routine`, a
    medição local da GUI que ainda não virou estado da placa. O formulário não
    participa: aplicar campos editados continua sendo um passo explícito.

    Devolve o motivo da recusa ou None quando o pedido pode ser enfileirado.
    O DISABLE nunca é recusado com a conexão ativa: ele substitui o pedido
    pendente e cancela a calibração do LQR no worker serial.
    """
    if action not in CONTROL_ACTIONS:
        raise ValueError(f"Ação de controle inválida: {action!r}")
    if state.connection != CONNECTION_CONNECTED:
        return "Placa desconectada; conecte a placa pela GUI antes de enviar comandos."
    if action == "DISABLE":
        return None
    if local_routine is not None:
        try:
            return _LOCAL_ROUTINE_REASONS[local_routine]
        except KeyError:
            raise ValueError(f"Rotina local desconhecida: {local_routine!r}") from None
    if state.lqr_calibration is not None and state.lqr_calibration.active:
        return _LOCAL_ROUTINE_REASONS[ROUTINE_LQR_CALIBRATION]
    if state.pending_request is not None:
        return "Aguarde a confirmação do pedido pendente na placa."
    if state.active_settings is None:
        return "Aguarde os ajustes confirmados da placa."
    if action == "ARM":
        return alignment_block_reason(state.control_status, state.motor_diagnostic,
                                      state.balance_status, motor_drive=state.motor_drive)
    return lqr_guard_reason(state.control_status, state.active_settings,
                            state.motor_diagnostic, state.balance_status)


@dataclass(frozen=True)
class LqrCalibrationUpdate:
    """Resultado tipado da calibração."""

    active: bool
    phase: str
    progress: float
    message: str
    settings: BenchSettings | None = None
    model: Mapping[str, object] | None = None


@dataclass(frozen=True)
class BenchState:
    """Estado concreto entregue pela sessão. Não contém estruturas mutáveis."""

    connection: str = CONNECTION_IDLE
    port: str | None = None
    ports: tuple[PortResult, ...] = ()
    search_message: str | None = None
    active_settings: BenchSettings | None = None
    saved_settings: BenchSettings | None = None
    settings_generation: int = 0
    latest_sample: TelemetrySample | None = None
    stats: StreamStatsSnapshot = StreamStatsSnapshot()
    samples: tuple[SampleRecord, ...] = ()
    dropped_samples: int = 0
    control_status: ControlStatus | None = None
    motion_status: MotionStatus | None = None
    motor_result: MotorResult | None = None
    balance_status: BalanceStatus | None = None
    calibration_status: CalibrationStatus | None = None
    motor_diagnostic: MotorDiagnostic | None = None
    motor_drive: MotorDriveDiagnostic | None = None
    current_sense: CurrentSenseDiagnostic | None = None
    inductance: InductanceDiagnostic | None = None
    # Amostras da rajada de alta taxa recebidas desde o último poll (vazio fora
    # de uma rajada; a GUI ignora, o harness de benchmark grava).
    burst_samples: tuple[BurstSample, ...] = ()
    system_diagnostic: SystemDiagnostic | None = None
    motor_encoder_diagnostic: EncoderDiagnostic | None = None
    pendulum_encoder_diagnostic: EncoderDiagnostic | None = None
    pending_request: PendingRequest | None = None
    request_outcome: RequestOutcome | None = None
    last_reply: SettingsReply | None = None
    lqr_calibration: LqrCalibrationUpdate | None = None
    last_heartbeat_s: float | None = None
    heartbeats_sent: int = 0
    link_error: str | None = None
    board_reset_count: int = 0

    @property
    def connected(self) -> bool:
        return self.connection == CONNECTION_CONNECTED


@dataclass(frozen=True)
class _Command:
    request_id: int | None
    action: str
    packet: bytes | None


@dataclass(frozen=True)
class _Event:
    sequence: int
    time_s: float
    kind: str
    value: object


def _cleared_runtime(state: BenchState) -> BenchState:
    """Remove dados transitórios de uma conexão sem apagar contadores de histórico."""
    return replace(
        state,
        control_status=None,
        motion_status=None,
        motor_result=None,
        balance_status=None,
        calibration_status=None,
        motor_diagnostic=None,
        motor_drive=None,
        current_sense=None,
        inductance=None,
        burst_samples=(),
        system_diagnostic=None,
        motor_encoder_diagnostic=None,
        pendulum_encoder_diagnostic=None,
        pending_request=None,
        request_outcome=None,
        last_reply=None,
        lqr_calibration=None,
    )


def _cleared_state(state: BenchState, generation_step: bool = False) -> BenchState:
    """Estado de uma conexão nova, sem amostras, respostas ou pedidos antigos."""
    return replace(
        _cleared_runtime(state),
        ports=(),
        search_message=None,
        active_settings=None,
        saved_settings=None,
        settings_generation=state.settings_generation + (1 if generation_step else 0),
        latest_sample=None,
        stats=StreamStatsSnapshot(),
        samples=(),
        dropped_samples=0,
        last_heartbeat_s=None,
        heartbeats_sent=0,
        link_error=None,
        board_reset_count=0,
    )


class BenchSession:
    """Fonte única de estado e pedidos da bancada, independente da interface."""

    def __init__(
        self,
        port: str | None = None,
        baud: int = DEFAULT_BAUD,
        csv_path: str | Path | None = None,
        raw_log_path: str | Path | None = None,
        sample_queue_size: int = 256,
        heartbeat_interval_s: float = HEARTBEAT_INTERVAL_S,
        scan_retry_s: float = SCAN_RETRY_S,
        open_connection=open_serial,
        scan=scan_ports,
        clock=time.monotonic,
    ):
        if baud <= 0 or sample_queue_size < 1 or heartbeat_interval_s <= 0 or scan_retry_s < 0:
            raise ValueError("Parâmetros da sessão inválidos")
        self._port = port
        self._baud = baud
        self._csv_path = Path(csv_path) if csv_path is not None else None
        self._raw_log_path = Path(raw_log_path) if raw_log_path is not None else None
        self._sample_queue_size = sample_queue_size
        self._heartbeat_interval_s = heartbeat_interval_s
        self._scan_retry_s = scan_retry_s
        self._open_connection = open_connection
        self._scan = scan
        self._clock = clock
        self._events = deque()
        self._samples = deque()
        self._queue_lock = threading.Lock()
        self._commands = deque()
        self._command_lock = threading.Lock()
        self._port_requests = Queue()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sequence = count()
        self._dropped_samples = 0
        self._next_request_id = 1
        self._save_after_set = False
        self._auto_get = False
        self._state = BenchState()

    @property
    def state(self) -> BenchState:
        return self._state

    @property
    def port(self) -> str | None:
        """Porta serial efetivamente aberta, inclusive após descoberta automática."""
        return self._port

    def start(self) -> None:
        previous = self._thread
        if previous is not None and previous.is_alive():
            raise RuntimeError("A sessão já está em execução")
        if previous is not None:
            # A thread anterior precisa terminar antes de qualquer reinício.
            previous.join(timeout=1)
            if previous.is_alive():
                raise RuntimeError("A sessão anterior ainda não encerrou")
        self._thread = None
        self._stop.clear()
        self._clear_queues()
        self._port_requests = Queue()
        self._save_after_set = False
        self._auto_get = False
        self._state = replace(
            _cleared_state(self._state),
            connection=CONNECTION_SEARCHING if self._port is None else CONNECTION_CONNECTING,
        )
        self._thread = threading.Thread(target=self._run, name="bench-session", daemon=True)
        self._thread.start()

    def close(self) -> None:
        thread = self._thread
        if thread is not None:
            self._stop.set()
            # Acorda a espera por escolha de porta para a thread perceber o encerramento.
            self._port_requests.put("__close__")
            thread.join(timeout=5)
            if thread.is_alive():
                raise RuntimeError("A thread da sessão não encerrou")
            self._thread = None
        # Nada da conexão encerrada pode ser aplicado depois; um SET→SAVE pendente
        # também não pode disparar gravação na saída.
        self._clear_queues()
        self._save_after_set = False
        self._auto_get = False
        self._state = replace(
            _cleared_runtime(self._state),
            connection=CONNECTION_CLOSED,
            latest_sample=None,
            samples=(),
            stats=StreamStatsSnapshot(),
        )

    def _clear_queues(self) -> None:
        with self._queue_lock:
            self._events.clear()
            self._samples.clear()
            self._dropped_samples = 0
        self._clear_commands()

    def _clear_commands(self) -> None:
        with self._command_lock:
            self._commands.clear()

    def choose_port(self, device: str) -> bool:
        if not isinstance(device, str) or not device:
            raise ValueError("Porta serial inválida")
        if self._thread is None or not self._thread.is_alive():
            self._port = None if device == "__rescan__" else device
            return True
        if self._state.connected:
            raise RuntimeError("A sessão já está conectada")
        self._port_requests.put(device)
        return True

    def send_request(self, action: str, settings=None, motor=None, calibration=None) -> int:
        if self._state.connection != CONNECTION_CONNECTED:
            raise RuntimeError("Conexão serial indisponível para enviar pedido")
        if action not in ACTIONS:
            raise ValueError("Comando de configuração inválido")
        calibration_active = (self._state.lqr_calibration is not None
                              and self._state.lqr_calibration.active)
        if action == "DISABLE":
            return self._send_disable()
        if calibration_active:
            raise RuntimeError("Calibração LQR em andamento; use DISABLE para parar")
        if self._state.pending_request is not None:
            raise RuntimeError("Já existe um pedido aguardando confirmação")
        save_after_set = action == "SAVE" and settings is not None
        if save_after_set:
            action = "SET"
        state, request_id = self._begin_request(
            self._state, action, settings, motor, calibration, save_after_set=save_after_set
        )
        self._state = state
        return request_id

    def control_block_reason(self, action: str, *, local_routine: str | None = None):
        """Motivo de recusa de ARM/ENABLE/DISABLE sobre o estado confirmado."""
        return control_block_reason(self._state, action, local_routine=local_routine)

    def request_control(self, action: str, *, local_routine: str | None = None) -> ControlRequest:
        """Decide e enfileira ARM/ENABLE/DISABLE; devolve o id ou o motivo.

        Botão da GUI e ponte do agente chamam este mesmo método: a decisão usa
        `control_block_reason` sobre `BenchState` e o envio usa a fila da
        thread serial. O DISABLE não espera o pedido anterior; `_send_disable`
        o substitui e o ACK antigo é descartado por `_apply_reply`.
        """
        reason = control_block_reason(self._state, action, local_routine=local_routine)
        if reason is not None:
            return ControlRequest(action, reason=reason)
        try:
            request_id = self.send_request(action)
        except (ValueError, RuntimeError) as error:
            return ControlRequest(action, reason=str(error))
        return ControlRequest(action, request_id=request_id)

    def start_lqr_calibration(self) -> bool:
        if self._state.connection != CONNECTION_CONNECTED:
            raise RuntimeError("Conecte a placa antes de iniciar a calibração")
        if self._state.active_settings is None:
            raise RuntimeError("Aguarde os ajustes confirmados da placa")
        if self._state.pending_request is not None:
            raise RuntimeError("Aguarde o pedido pendente antes de iniciar a calibração")
        if self._state.lqr_calibration is not None and self._state.lqr_calibration.active:
            raise RuntimeError("A calibração LQR já está em andamento")
        self._enqueue(_Command(None, START_LQR_CALIBRATION, None))
        return True

    def cancel_lqr_calibration(self) -> bool:
        if self._state.connection != CONNECTION_CONNECTED:
            raise RuntimeError("Conexão serial indisponível para cancelar a calibração")
        if self._state.lqr_calibration is None or not self._state.lqr_calibration.active:
            return False
        self._enqueue(_Command(None, CANCEL_LQR_CALIBRATION, None))
        return True

    def poll(self, now_s: float | None = None) -> BenchState:
        now_s = self._clock() if now_s is None else now_s
        with self._queue_lock:
            events = list(self._events)
            samples = list(self._samples)
            self._events.clear()
            self._samples.clear()
            dropped_samples = self._dropped_samples
        new_samples = []
        new_bursts = []
        state = self._state
        for event in merge(events, samples, key=lambda item: item.sequence):
            state = self._apply_event(state, event, new_samples, new_bursts)
        state = replace(state, samples=tuple(new_samples), burst_samples=tuple(new_bursts),
                        dropped_samples=dropped_samples)
        state = self._apply_timeout(state, now_s)
        if self._auto_get and state.connection == CONNECTION_CONNECTED:
            self._auto_get = False
            if (state.pending_request is None
                    and (state.lqr_calibration is None or not state.lqr_calibration.active)):
                state, _ = self._begin_request(state, "GET", None, None)
        self._auto_get = False
        self._state = state
        return state

    def _send_disable(self) -> int:
        request_id = self._allocate_request_id()
        packet = settings_command(request_id, "DISABLE")
        pending = self._state.pending_request
        outcome = None
        if pending is not None:
            removed = self._remove_command(pending.request_id)
            outcome = RequestOutcome(
                pending.request_id,
                pending.action,
                REQUEST_CANCELLED,
                "Pedido substituído por DISABLE antes de ser transmitido." if removed else
                "Pedido anterior abandonado localmente; a confirmação atrasada será ignorada.",
            )
        # A parada entra na fila mesmo com outro pedido já transmitido. O worker
        # a escreve assim que possível, sem depender de poll nem de timeout.
        self._save_after_set = False
        self._auto_get = False
        with self._command_lock:
            # Uma calibração solicitada, mas ainda não iniciada, não pode
            # começar depois da parada. O worker só consome o primeiro item.
            cancelled_start = any(
                command.action == START_LQR_CALIBRATION for command in self._commands
            )
            self._commands = deque(
                command for command in self._commands
                if command.action not in (START_LQR_CALIBRATION, CANCEL_LQR_CALIBRATION)
            )
            self._commands.appendleft(_Command(request_id, "DISABLE", packet))
        if cancelled_start:
            # Mesmo sem criar LqrCalibration, a apresentação recebe o término
            # pelo mesmo resultado tipado usado pela rotina em execução.
            self._publish("calibration", LqrCalibrationUpdate(
                False, "cancelled", 0.0,
                "Calibração cancelada antes de iniciar; parada aguardando confirmação.",
            ), self._clock())
        self._state = replace(
            self._state,
            pending_request=PendingRequest(
                request_id, "DISABLE", deadline_s=self._clock() + COMMAND_TIMEOUT_S
            ),
            request_outcome=outcome,
        )
        return request_id

    def _begin_request(self, state, action, settings, motor, calibration=None,
                       save_after_set=False):
        request_id = self._allocate_request_id()
        if action == "MOTOR":
            if motor is None or state.active_settings is None:
                raise ValueError("Comando manual exige ajustes confirmados e um MotorCommand")
            packet = motor_command(request_id, motor, state.active_settings)
        elif action == "CALIBRATION":
            if calibration is None:
                raise ValueError("CALIBRATION exige encoder, modo, início e gravação")
            packet = calibration_command(request_id, *calibration)
        else:
            if action == "SET" and settings is None:
                raise ValueError("SET exige os ajustes completos")
            packet = settings_command(request_id, action, settings)
        self._save_after_set = save_after_set
        timeout_s = COMMAND_TIMEOUT_S
        if action == "SET" and settings is not None:
            transactions = 10 if settings.read_mode == "I2C" else 6
            timeout_s = max(timeout_s, transactions * settings.i2c_timeout_ms / 1000 + 1)
        deadline_s = self._clock() + timeout_s
        self._enqueue(_Command(request_id, action, packet))
        pending = PendingRequest(request_id, action, deadline_s=deadline_s)
        return (replace(state, pending_request=pending, request_outcome=None), request_id)

    def _allocate_request_id(self) -> int:
        request_id = self._next_request_id
        self._next_request_id = (self._next_request_id + 1) & 0x7FFFFFFF
        if self._next_request_id == 0:
            self._next_request_id = 1
        return request_id

    def _enqueue(self, command: _Command) -> None:
        with self._command_lock:
            self._commands.append(command)

    def _remove_command(self, request_id: int) -> bool:
        with self._command_lock:
            for index, command in enumerate(self._commands):
                if command.request_id == request_id:
                    del self._commands[index]
                    return True
        return False

    def _next_command(self) -> _Command | None:
        with self._command_lock:
            return self._commands.popleft() if self._commands else None

    def _publish(self, kind: str, value: object, time_s: float) -> None:
        with self._queue_lock:
            self._events.append(_Event(next(self._sequence), time_s, kind, value))

    def _publish_sample(self, sample: TelemetrySample, stats: StreamStatsSnapshot, time_s: float) -> None:
        with self._queue_lock:
            if len(self._samples) >= self._sample_queue_size:
                self._samples.popleft()
                self._dropped_samples += 1
            self._samples.append(_Event(next(self._sequence), time_s, "sample", (sample, stats)))

    def _apply_event(self, state: BenchState, event: _Event, new_samples: list,
                     new_bursts: list) -> BenchState:
        kind, value, time_s = event.kind, event.value, event.time_s
        if kind == "burst":
            new_bursts.append(value)
            return state
        if kind == "search":
            return replace(state, connection=CONNECTION_SEARCHING, search_message=str(value))
        if kind == "ports":
            return replace(state, ports=tuple(value), connection=CONNECTION_SEARCHING)
        if kind == "connected":
            # Uma conexão nova não pode herdar pedidos, amostras ou respostas da
            # anterior. A persistência só volta a ser conhecida após confirmação.
            self._auto_get = True
            self._save_after_set = False
            self._clear_commands()
            return replace(
                _cleared_state(state, generation_step=True),
                connection=CONNECTION_CONNECTED,
                port=str(value),
            )
        if kind == "heartbeat":
            return replace(state, last_heartbeat_s=time_s, heartbeats_sent=state.heartbeats_sent + 1)
        if kind == "sample":
            sample, stats = value
            reset = state.latest_sample is not None and sample.time_us < state.latest_sample.time_us
            if reset:
                retired = state.pending_request
                self._auto_get = True
                self._save_after_set = False
                self._clear_commands()
                state = replace(
                    _cleared_runtime(state),
                    board_reset_count=state.board_reset_count + 1,
                    active_settings=None,
                    saved_settings=None,
                    settings_generation=state.settings_generation + 1,
                    request_outcome=(
                        RequestOutcome(
                            retired.request_id, retired.action, REQUEST_ERROR,
                            "A placa reiniciou; o pedido pendente foi perdido.",
                        )
                        if retired is not None else None
                    ),
                )
            # O contexto acompanha a ordem da aquisição. Usar o último controle
            # do poll inteiro poderia associar uma amostra a um evento futuro.
            new_samples.append(SampleRecord(
                sample, stats, state.settings_generation, state.active_settings,
                state.control_status, state.balance_status,
            ))
            return replace(state, latest_sample=sample, stats=stats)
        if kind == "reply":
            return self._apply_reply(state, value)
        if kind == "calibration":
            update = value
            state = replace(state, lqr_calibration=update)
            if update.settings is not None:
                # A calibração do LQR aplica na RAM; a NVS é só pelo botão.
                state = self._adopt_settings(state, update.settings)
            if not update.active:
                self._save_after_set = False
            return state
        if kind == "request_sent":
            pending = state.pending_request
            if pending is not None and pending.request_id == value:
                return replace(state, pending_request=replace(pending, transmitted=True))
            return state
        if kind == "request_cancelled":
            request_id, message = value
            pending = state.pending_request
            if pending is not None and pending.request_id == request_id:
                self._save_after_set = False
                state = replace(
                    state,
                    pending_request=None,
                    request_outcome=RequestOutcome(
                        request_id, pending.action, REQUEST_CANCELLED, message
                    ),
                )
            return state
        if kind == "error":
            request = state.pending_request
            outcome = (RequestOutcome(request.request_id, request.action, REQUEST_ERROR, str(value))
                       if request is not None else None)
            self._save_after_set = False
            self._auto_get = False
            self._clear_commands()
            return replace(
                _cleared_runtime(state),
                connection=CONNECTION_DISCONNECTED,
                link_error=str(value),
                request_outcome=outcome,
            )
        if kind == "control":
            return replace(state, control_status=value)
        if kind == "motion":
            return replace(state, motion_status=value)
        if kind == "motor":
            return replace(state, motor_result=value)
        if kind == "balance":
            return replace(state, balance_status=value)
        if kind == "calibration_status":
            return replace(state, calibration_status=value)
        if kind == "motor_diagnostic":
            return replace(state, motor_diagnostic=value)
        if kind == "motor_drive":
            return replace(state, motor_drive=value)
        if kind == "current_sense":
            return replace(state, current_sense=value)
        if kind == "inductance":
            return replace(state, inductance=value)
        if kind == "system_diagnostic":
            return replace(state, system_diagnostic=value)
        if kind == "encoder_diagnostic":
            if value.sensor == "MOTOR":
                return replace(state, motor_encoder_diagnostic=value)
            return replace(state, pendulum_encoder_diagnostic=value)
        return state

    def _apply_reply(self, state: BenchState, reply: SettingsReply) -> BenchState:
        if reply.action == "STATUS":
            state = replace(state, last_reply=reply)
            if (state.pending_request is None
                    and (state.lqr_calibration is None or not state.lqr_calibration.active)
                    and reply.settings is not None):
                # STATUS anuncia o conjunto ativo; nunca confirma persistência.
                return self._adopt_settings(state, reply.settings)
            return state
        pending = state.pending_request
        # ACK atrasado ou de outro pedido não altera ajustes, resultado nem last_reply.
        if pending is None or reply.request_id != pending.request_id or reply.action != pending.action:
            return state
        state = replace(state, pending_request=None, last_reply=reply)
        if reply.status == REQUEST_OK:
            if reply.settings is not None:
                # Só SAVE confirma a NVS; GET e STATUS apenas informam o ativo.
                state = self._adopt_settings(state, reply.settings, saved=reply.action == "SAVE")
            if reply.action in ("SET", "CALIBRATE", "TEST_DRIVE", "CALIBRATION"):
                if state.control_status is not None:
                    state = replace(state, control_status=replace(state.control_status, calibrated=0))
                state = replace(state, motor_result=None)
            elif reply.action in ("MEASURE_RL", "MEASURE_KV"):
                state = replace(state, motor_result=None)
            outcome = RequestOutcome(pending.request_id, pending.action, REQUEST_OK,
                                     "Pedido confirmado pela placa.")
        else:
            outcome = RequestOutcome(pending.request_id, pending.action, reply.status,
                                     f"A placa respondeu {reply.status}.")
        state = replace(state, request_outcome=outcome)
        if self._save_after_set:
            self._save_after_set = False
            if (reply.status == REQUEST_OK and reply.action == "SET"
                    and state.connection == CONNECTION_CONNECTED):
                state, _ = self._begin_request(state, "SAVE", None, None)
                return state
        return state

    def _adopt_settings(self, state: BenchState, settings: BenchSettings,
                        saved: bool = False) -> BenchState:
        changed = settings != state.active_settings
        generation = state.settings_generation + (1 if changed else 0)
        return replace(
            state,
            active_settings=settings,
            saved_settings=settings if saved else state.saved_settings,
            settings_generation=generation,
        )

    def _apply_timeout(self, state: BenchState, now_s: float) -> BenchState:
        pending = state.pending_request
        if pending is None or now_s < pending.deadline_s:
            return state
        self._remove_command(pending.request_id)
        self._save_after_set = False
        state = replace(
            state,
            pending_request=None,
            request_outcome=RequestOutcome(
                pending.request_id, pending.action, REQUEST_TIMEOUT,
                "Sem confirmação da placa no prazo.",
            ),
        )
        return state

    def _run(self) -> None:
        connection = None
        csv_file = None
        raw_file = None
        try:
            port = self._resolve_port()
            if port is None or self._stop.is_set():
                return
            self._port = port
            csv_writer = None
            if self._csv_path is not None:
                csv_file = self._csv_path.open("x", newline="", encoding="utf-8", buffering=1)
                csv_writer = csv.writer(csv_file)
                csv_writer.writerow(CSV_COLUMNS)
            if self._raw_log_path is not None:
                raw_file = self._raw_log_path.open("xb")
            connection = self._open_connection(port, self._baud)
            self._publish("connected", port, self._clock())
            self._read_loop(connection, csv_writer, raw_file)
        except Exception as error:  # noqa: BLE001 - a thread precisa publicar a falha
            self._publish("error", f"{type(error).__name__}: {error}", self._clock())
        finally:
            if connection is not None:
                try:
                    connection.close()
                except Exception:  # noqa: BLE001 - encerramento não deve esconder o erro original
                    pass
            if csv_file is not None:
                csv_file.close()
            if raw_file is not None:
                raw_file.close()

    def _resolve_port(self) -> str | None:
        port = self._port
        while port is None and not self._stop.is_set():
            self._publish("search", "Procurando o firmware nas portas USB...", self._clock())
            results = tuple(self._scan(self._baud, stop=self._stop))
            if self._stop.is_set():
                return None
            self._publish("ports", results, self._clock())
            decision, compatible = scan_decision(results)
            if decision == CONNECT:
                port = compatible[0].device
                break
            if decision == CHOOSE:
                devices = {result.device for result in compatible}
                while not self._stop.is_set():
                    try:
                        device = self._port_requests.get(timeout=0.1)
                    except Empty:
                        continue
                    if device in ("__close__", "__rescan__"):
                        if device == "__close__":
                            return None
                        break
                    if device in devices:
                        port = device
                        break
                continue
            # Só aceitar uma porta quando o firmware já foi visto; sem placa, repetir a busca.
            try:
                device = self._port_requests.get(timeout=self._scan_retry_s)
            except Empty:
                continue
            if device == "__close__":
                return None
        return port

    def _read_loop(self, connection, csv_writer, raw_file) -> None:
        stats = StreamStats()
        calibration = None
        next_heartbeat_s = 0.0
        try:
            for event in read_events(connection, self._stop, raw_log=raw_file):
                now_s = self._clock()
                if now_s >= next_heartbeat_s:
                    if connection.write(HEARTBEAT_PACKET) != len(HEARTBEAT_PACKET):
                        raise OSError("A confirmação de conexão não foi enviada por completo")
                    self._publish("heartbeat", now_s, now_s)
                    next_heartbeat_s = now_s + self._heartbeat_interval_s
                command = self._next_command()
                if command is not None:
                    calibration = self._handle_command(connection, command, calibration, now_s)
                if calibration is not None and calibration.active:
                    calibration.update(event, now_s)
                self._route_event(event, stats, csv_writer, calibration, now_s)
        finally:
            try:
                if calibration is not None and calibration.active:
                    calibration.cancel(
                        "Conexão encerrada durante a calibração.", self._clock(), requested=True
                    )
                elif self._stop.is_set():
                    # Só transmite uma parada explícita que ainda esteja na fila.
                    command = self._next_command()
                    if command is not None and command.action == "DISABLE":
                        connection.write(command.packet)
            except Exception:  # noqa: BLE001 - a conexão pode já ter caído
                pass

    def _handle_command(self, connection, command: _Command, calibration, now_s):
        if command.action == START_LQR_CALIBRATION:
            if calibration is None or not calibration.active:
                calibration = LqrCalibration(
                    connection.write,
                    lambda value: self._publish("calibration", self._calibration_update(value), self._clock()),
                    now_s,
                )
            return calibration
        if command.action == CANCEL_LQR_CALIBRATION:
            if calibration is not None and calibration.active:
                calibration.cancel("Cancelada pelo operador.", now_s, requested=True)
            else:
                packet = settings_command(0, "DISABLE")
                if connection.write(packet) != len(packet):
                    raise OSError("A parada não foi transmitida por completo")
                self._publish("calibration", LqrCalibrationUpdate(
                    False, "cancelled", 0.0, "Calibração cancelada antes de iniciar."
                ), now_s)
            return calibration
        if calibration is not None and calibration.active:
            if command.action == "DISABLE":
                calibration.cancel("Parada solicitada pelo operador.", now_s, requested=True)
                message = "Calibração cancelada; o motor será desarmado pela rotina."
            else:
                message = "Comando não transmitido durante a calibração."
            if command.request_id is not None:
                self._publish("request_cancelled", (command.request_id, message), now_s)
            return calibration
        if command.packet is None:
            return calibration
        if connection.write(command.packet) != len(command.packet):
            raise OSError("O comando serial não foi enviado por completo")
        if command.request_id is not None:
            self._publish("request_sent", command.request_id, now_s)
        return calibration

    def _route_event(self, event, stats, csv_writer, calibration, now_s) -> None:
        if event is None:
            return
        if isinstance(event, TelemetrySample):
            stats.update(event)
            if csv_writer is not None:
                csv_writer.writerow(astuple(event))
            snapshot = StreamStatsSnapshot(
                stats.received_frames, stats.missing_frames, stats.restarts
            )
            self._publish_sample(event, snapshot, now_s)
            return
        if isinstance(event, SettingsReply):
            own_reply = calibration is not None and event.request_id in calibration.request_ids
            if not own_reply:
                self._publish("reply", event, now_s)
            return
        if isinstance(event, BalanceStatus):
            self._publish("balance", event, now_s)
        elif isinstance(event, CalibrationStatus):
            self._publish("calibration_status", event, now_s)
        elif isinstance(event, MotionStatus):
            self._publish("motion", event, now_s)
        elif isinstance(event, InductanceDiagnostic):
            self._publish("inductance", event, now_s)
        elif isinstance(event, BurstSample):
            self._publish("burst", event, now_s)
        elif isinstance(event, CurrentSenseDiagnostic):
            self._publish("current_sense", event, now_s)
        elif isinstance(event, SystemDiagnostic):
            self._publish("system_diagnostic", event, now_s)
        elif isinstance(event, MotorDiagnostic):
            self._publish("motor_diagnostic", event, now_s)
        elif isinstance(event, MotorDriveDiagnostic):
            self._publish("motor_drive", event, now_s)
        elif isinstance(event, ControlStatus):
            self._publish("control", event, now_s)
        elif isinstance(event, MotorResult):
            self._publish("motor", event, now_s)
        elif isinstance(event, EncoderDiagnostic):
            self._publish("encoder_diagnostic", event, now_s)

    @staticmethod
    def _calibration_update(value: Mapping[str, object]) -> LqrCalibrationUpdate:
        return LqrCalibrationUpdate(
            active=bool(value.get("active")),
            phase=str(value.get("phase", "")),
            progress=float(value.get("progress", 0.0)),
            message=str(value.get("message", "")),
            settings=value.get("settings"),
            model=_freeze_mapping(value.get("model")),
        )


def _freeze_mapping(value):
    """Copia o modelo do LQR para estruturas somente leitura."""
    if value is None:
        return None
    if isinstance(value, Mapping):
        return MappingProxyType({key: _freeze_mapping(item) for key, item in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(_freeze_mapping(item) for item in value)
    return value


__all__ = [
    "BenchSession",
    "BenchState",
    "CONTROL_ACTIONS",
    "ControlRequest",
    "LqrCalibrationUpdate",
    "PendingRequest",
    "RequestOutcome",
    "ROUTINE_CENTER_STOPS",
    "ROUTINE_ENCODER_CALIBRATION",
    "ROUTINE_LQR_CALIBRATION",
    "ROUTINE_VERTICAL_CENTER",
    "SampleRecord",
    "StreamStatsSnapshot",
    "alignment_block_reason",
    "control_block_reason",
    "lqr_guard_reason",
]
