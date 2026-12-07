"""Valida a sessão de bancada sem serial real e sem interface gráfica."""

from dataclasses import astuple, replace
import threading
import time
import unittest
from types import SimpleNamespace
from queue import Queue

from pendulum_bench import StreamStats
from pendulum_bench.__main__ import _feed_text
from pendulum_bench.control import (BalanceStatus, CalibrationStatus, ControlStatus,
                                   MotorDiagnostic, MotorDriveDiagnostic)
from pendulum_bench.discovery import PortResult
from pendulum_bench.protocol import (
    BALANCE,
    CALIBRATION,
    CALIBRATION_COMMAND,
    COMMAND,
    CONTROL,
    FrameDecoder,
    MSG_BALANCE,
    MSG_CALIBRATION,
    MSG_COMMAND,
    MSG_CONTROL,
    MSG_SETTINGS,
    SET_COMMAND,
    SNAPSHOT,
    frame_message,
)
from pendulum_bench.settings import (
    ACTIONS,
    BenchSettings,
    WIRE_SETTINGS_FIELDS,
    settings_from_values,
)
from pendulum_bench.session import (ROUTINE_CENTER_STOPS, ROUTINE_ENCODER_CALIBRATION,
                                    ROUTINE_LQR_CALIBRATION, ROUTINE_VERTICAL_CENTER,
                                    BenchSession, BenchState, LqrCalibrationUpdate,
                                    PendingRequest, control_block_reason)

from serial_fixtures import parse_line, telemetry_frame


LINE = "T,1,1,1,11000,ANALOG,10500,1.000000,1,0,525,10000,2.000000,1,0,1050,0,0"


class FakeBoard:
    """Placa sintética: responde comandos e entrega telemetria sob demanda."""

    def __init__(self):
        self.settings = BenchSettings()
        self.saved = self.settings
        self.commands = []
        self.heartbeats = 0
        self.writes = []
        self.reply_enabled = True
        self.read_error = None
        self._buffer = bytearray()
        self._condition = threading.Condition()
        self._closed = False
        self.is_open = True
        self.dtr = False
        self.rts = False

    @property
    def in_waiting(self):
        with self._condition:
            return len(self._buffer)

    def open(self):
        self.is_open = True

    def push(self, data):
        with self._condition:
            self._buffer.extend(data)
            self._condition.notify_all()

    def read(self, size):
        if self.read_error is not None:
            raise self.read_error
        with self._condition:
            if not self._buffer and not self._closed:
                self._condition.wait(0.01)
            if self._closed and not self._buffer:
                raise OSError("porta fechada")
            data = bytes(self._buffer[:size])
            del self._buffer[:size]
            return data

    def write(self, data):
        self.writes.append(data)
        with self._condition:
            for kind, payload in FrameDecoder().feed(data):
                if kind != MSG_COMMAND:
                    continue
                action, request_id, settings = self._decode_command(payload)
                if action == "HEARTBEAT":
                    self.heartbeats += 1
                    continue
                self.commands.append((action, request_id))
                if not self.reply_enabled:
                    continue
                if action == "SET":
                    self.settings = settings
                elif action == "SAVE":
                    self.saved = self.settings
                self._reply(action, request_id)
            self._condition.notify_all()
        return len(data)

    def _decode_command(self, payload):
        if len(payload) == SET_COMMAND.size:
            request_id, action_id, mode, *values = SET_COMMAND.unpack(payload)
            settings = settings_from_values("ANALOG" if mode == 0 else "I2C", values)
            return ACTIONS[action_id], request_id, settings
        if len(payload) == CALIBRATION_COMMAND.size:
            request_id, action_id, *_fields = CALIBRATION_COMMAND.unpack(payload)
            return ACTIONS[action_id], request_id, None
        request_id, action_id = COMMAND.unpack(payload)
        return ACTIONS[action_id], request_id, None

    def _reply(self, action, request_id):
        self.push_reply(action, request_id)

    def push_reply(self, action, request_id, status=0, settings=None):
        """Injeta uma resposta, inclusive STATUS e ACK atrasado."""
        settings = self.settings if settings is None else settings
        action_id = ACTIONS.index(action)
        reply = frame_message(MSG_SETTINGS, SNAPSHOT.pack(
            request_id,
            action_id,
            status,
            int(settings.read_mode == "I2C"),
            *(getattr(settings, name) for name in WIRE_SETTINGS_FIELDS),
            *settings.motor_adc_correction_mv,
            *settings.pendulum_adc_correction_mv,
        ))
        self.push(reply)

    def command_actions(self):
        with self._condition:
            return [action for action, _ in self.commands]

    def close(self):
        with self._condition:
            self._closed = True
            self.is_open = False
            self._condition.notify_all()

    def wait_for_command(self, action, timeout=2.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._condition:
                if any(name == action for name, _ in self.commands):
                    return True
                self._condition.wait(0.01)
        return False


class SessionTestCase(unittest.TestCase):
    def setUp(self):
        self.board = FakeBoard()
        self.session = None

    def tearDown(self):
        if self.session is not None:
            self.session.close()

    def connect(self, sample_queue_size=256):
        self.session = BenchSession(
            port="sintetica",
            open_connection=lambda *_args: self.board,
            scan=lambda *_args, **_kwargs: [],
            sample_queue_size=sample_queue_size,
        )
        self.session.start()
        self.wait(lambda state: state.connection == "connected" and state.active_settings is not None)
        return self.session

    def poll_until(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        state = None
        while time.monotonic() < deadline:
            state = self.session.poll()
            if predicate(state):
                return state
            time.sleep(0.005)
        self.fail(f"condição não ocorreu; estado={state!r}")

    def wait(self, predicate, timeout=3.0):
        return self.poll_until(predicate, timeout)

    def receive_sample(self, sample):
        self.board.push(telemetry_frame(sample))


class ControlDecisionTests(unittest.TestCase):
    """Decisão de ARM/ENABLE/DISABLE sem Dear PyGui, sem serial e sem janela."""

    @staticmethod
    def status(**changes):
        return replace(ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0), **changes)

    @staticmethod
    def state(**changes):
        state = BenchState(connection="connected", port="sintetica",
                           active_settings=BenchSettings())
        return replace(state, **changes)

    def test_disconnected_board_refuses_commands_and_reports_why(self):
        for action in ("ARM", "ENABLE", "DISABLE"):
            with self.subTest(action=action):
                reason = control_block_reason(BenchState(), action)
                self.assertIn("Placa desconectada", reason)
        self.assertIsNone(control_block_reason(self.state(), "DISABLE"))

    def test_missing_alignment_blocks_arming_and_enabling(self):
        self.assertIn("estado do alinhamento",
                      control_block_reason(self.state(), "ARM"))
        not_calibrated = self.state(control_status=self.status(calibrated=0, state_ready=0))
        for action in ("ARM", "ENABLE"):
            with self.subTest(action=action):
                self.assertIn("Identificar polos",
                              control_block_reason(not_calibrated, action))

    def test_active_fault_requires_stop_before_arming(self):
        driver = self.state(control_status=self.status(driver_error=0x103))
        self.assertIn("limpar a falha", control_block_reason(driver, "ARM"))
        diagnostic = MotorDiagnostic(10000, 4, 0, 0, 0, 0, 0, 30000, 0, 0, 0, 0, 0)
        motor = self.state(control_status=self.status(), motor_diagnostic=diagnostic)
        self.assertIn("limpar a falha", control_block_reason(motor, "ENABLE"))

    def test_stop_pose_allows_arming_but_the_lqr_requires_the_angle_limit(self):
        at_stop = self.state(control_status=self.status(pendulum_angle_urad=1570796))
        self.assertIsNone(control_block_reason(at_stop, "ARM"))
        reason = control_block_reason(at_stop, "ENABLE")
        self.assertIn("Leve a haste perto da vertical", reason)
        self.assertIn("batente", reason)
        centered = self.state(control_status=self.status(pendulum_angle_urad=50000))
        self.assertIsNone(control_block_reason(centered, "ENABLE"))

    def test_pending_request_blocks_new_commands_but_not_disable(self):
        state = self.state(pending_request=PendingRequest(9, "SET", deadline_s=1.0))
        self.assertIn("pedido pendente", control_block_reason(state, "ARM"))
        self.assertIn("pedido pendente", control_block_reason(state, "ENABLE"))
        self.assertIsNone(control_block_reason(state, "DISABLE"))

    def test_local_routines_block_new_commands_but_not_disable(self):
        for routine in (ROUTINE_LQR_CALIBRATION, ROUTINE_ENCODER_CALIBRATION,
                        ROUTINE_CENTER_STOPS, ROUTINE_VERTICAL_CENTER):
            with self.subTest(routine=routine):
                self.assertTrue(control_block_reason(self.state(), "ARM", local_routine=routine))
                self.assertTrue(control_block_reason(self.state(), "ENABLE", local_routine=routine))
                self.assertIsNone(control_block_reason(self.state(), "DISABLE",
                                                       local_routine=routine))
        self.assertIn("Calibração automática do LQR",
                      control_block_reason(self.state(), "ENABLE",
                                           local_routine=ROUTINE_LQR_CALIBRATION))
        self.assertIn("Medição dos batentes",
                      control_block_reason(self.state(), "ARM",
                                           local_routine=ROUTINE_CENTER_STOPS))

    def test_lqr_calibration_state_blocks_without_the_local_flag(self):
        state = self.state(lqr_calibration=LqrCalibrationUpdate(True, "stop", 0.1, "Preparando"))
        self.assertIn("Calibração automática do LQR",
                      control_block_reason(state, "ENABLE"))
        self.assertIsNone(control_block_reason(state, "DISABLE"))

    def test_powered_bridge_refuses_arming_but_not_enabling(self):
        powered = MotorDriveDiagnostic(10000, 1, 1, 1024, 1024, 1024, 0, 0, 10, 0, 0, 0, 1)
        state = self.state(control_status=self.status(), motor_drive=powered)
        self.assertIn("Motor energizado", control_block_reason(state, "ARM"))
        self.assertIsNone(control_block_reason(state, "ENABLE"))

    def test_balance_reference_save_blocks_arming(self):
        balance = BalanceStatus(10000, 0, 0, 0, 0, 3, 3, 0)
        state = self.state(control_status=self.status(), balance_status=balance)
        self.assertIn("gravação da referência", control_block_reason(state, "ARM"))

    def test_invalid_action_and_local_routine_are_rejected(self):
        with self.assertRaises(ValueError):
            control_block_reason(self.state(), "MOTOR")
        with self.assertRaises(ValueError):
            control_block_reason(self.state(), "ARM", local_routine="inventada")


class RequestTests(SessionTestCase):
    def test_request_timeout_keeps_active_settings_and_saved_unknown(self):
        # O conjunto ativo vem da placa; um GET sem resposta não pode apagá-lo
        # nem transformar leitura em confirmação de persistência.
        self.board.settings = replace(BenchSettings(), motor_period_us=7500)
        session = self.connect()
        before = session.state.active_settings
        self.assertEqual(before, self.board.settings)
        self.assertIsNone(session.state.saved_settings)
        self.board.reply_enabled = False
        request_id = session.send_request("GET")
        state = session.poll()
        self.assertEqual(state.pending_request.request_id, request_id)
        state = session.poll(now_s=state.pending_request.deadline_s + 0.01)
        self.assertIsNone(state.pending_request)
        self.assertEqual(state.request_outcome.request_id, request_id)
        self.assertEqual(state.request_outcome.status, "timeout")
        self.assertEqual(state.active_settings, before)
        self.assertIsNone(state.saved_settings)
        self.assertNotIn("SAVE", self.board.command_actions())

    def test_get_and_status_confirm_active_settings_without_marking_them_saved(self):
        self.board.settings = replace(BenchSettings(), motor_period_us=7500)
        session = self.connect()
        self.assertIsNone(session.poll().saved_settings)
        with self.subTest(reply="GET"):
            request_id = session.send_request("GET")
            state = self.wait(lambda value: value.pending_request is None
                              and value.request_outcome.request_id == request_id)
            self.assertEqual(state.request_outcome.action, "GET")
            self.assertEqual(state.active_settings, self.board.settings)
            self.assertIsNone(state.saved_settings)
        with self.subTest(reply="STATUS"):
            self.board.settings = replace(self.board.settings, motor_period_us=8000)
            self.board.push_reply("STATUS", 0, settings=self.board.settings)
            state = self.wait(lambda value: value.last_reply is not None
                              and value.last_reply.action == "STATUS")
            self.assertEqual(state.active_settings, self.board.settings)
            self.assertIsNone(state.saved_settings)

    def test_set_then_save_updates_active_and_saved_settings(self):
        session = self.connect()
        wanted = replace(BenchSettings(), motor_period_us=7500)
        session.send_request("SET", wanted)
        state = self.wait(lambda value: value.pending_request is None
                          and value.active_settings == wanted)
        self.assertEqual(state.request_outcome.status, "OK")
        self.assertEqual(state.request_outcome.action, "SET")
        # Ainda não houve confirmação de persistência: o salvo é desconhecido.
        self.assertIsNone(state.saved_settings)
        generation = state.settings_generation
        session.send_request("SAVE")
        state = self.wait(lambda value: value.saved_settings == wanted)
        self.assertEqual(state.request_outcome.action, "SAVE")
        self.assertEqual(state.active_settings, wanted)
        self.assertEqual(state.active_settings, state.saved_settings)
        self.assertEqual(state.settings_generation, generation)

    def test_save_with_form_settings_applies_before_writing(self):
        session = self.connect()
        wanted = replace(BenchSettings(), motor_period_us=7500)
        first_id = session.send_request("SAVE", wanted)
        state = self.wait(lambda value: value.saved_settings == wanted)
        self.assertEqual(state.request_outcome.action, "SAVE")
        self.assertGreater(state.request_outcome.request_id, first_id)
        self.assertEqual(state.active_settings, wanted)

    def test_set_save_chain_stops_after_timeout(self):
        session = self.connect()
        wanted = replace(BenchSettings(), motor_period_us=7600)
        self.board.reply_enabled = False
        request_id = session.send_request("SAVE", wanted)
        self.assertTrue(self.board.wait_for_command("SET"))
        state = session.poll()
        self.assertEqual(state.pending_request.request_id, request_id)
        state = session.poll(now_s=state.pending_request.deadline_s + 0.01)
        self.assertEqual(state.request_outcome.status, "timeout")
        self.assertIsNone(state.saved_settings)
        # O ACK atrasado do SET não pode disparar o SAVE reservado.
        self.board.push_reply("SET", request_id, settings=wanted)
        time.sleep(0.2)
        state = session.poll()
        self.assertNotIn("SAVE", self.board.command_actions())
        self.assertIsNone(state.saved_settings)

    def test_disable_is_sent_even_when_previous_request_was_transmitted(self):
        session = self.connect()
        wanted = replace(BenchSettings(), motor_period_us=7600)
        self.board.reply_enabled = False
        first_id = session.send_request("SET", wanted)
        self.assertTrue(self.board.wait_for_command("SET"))
        # Sem poll, a cópia da UI ainda diz transmitted=False, mas o worker já
        # enviou o SET. DISABLE precisa entrar na fila imediatamente.
        disable_id = session.send_request("DISABLE")
        self.assertNotEqual(first_id, disable_id)
        self.assertTrue(self.board.wait_for_command("DISABLE"))
        state = session.state
        self.assertEqual(state.pending_request.request_id, disable_id)
        self.assertEqual(state.request_outcome.request_id, first_id)
        self.assertEqual(state.request_outcome.status, "cancelled")
        self.assertNotIn("SAVE", self.board.command_actions())
        # O ACK atrasado do SET não pode reativar o pedido nem alterar o estado.
        self.board.push_reply("SET", first_id, settings=wanted)
        state = session.poll()
        self.assertEqual(state.pending_request.request_id, disable_id)
        self.assertEqual(state.active_settings, BenchSettings())
        self.assertIsNotNone(state.last_reply)
        self.assertNotEqual(state.last_reply.action, "SET")
        self.assertIsNone(state.saved_settings)
        self.board.push_reply("DISABLE", disable_id, settings=wanted)
        state = self.wait(lambda value: value.pending_request is None)
        self.assertEqual(state.request_outcome.action, "DISABLE")
        self.assertEqual(state.request_outcome.status, "OK")
        self.assertIsNone(state.saved_settings)

    def test_disable_cancels_set_save_chain_without_saving(self):
        session = self.connect()
        wanted = replace(BenchSettings(), motor_period_us=7600)
        self.board.reply_enabled = False
        first_id = session.send_request("SAVE", wanted)
        self.assertTrue(self.board.wait_for_command("SET"))
        disable_id = session.send_request("DISABLE")
        self.assertTrue(self.board.wait_for_command("DISABLE"))
        self.assertNotIn("SAVE", self.board.command_actions())
        self.board.push_reply("SET", first_id, settings=wanted)
        state = session.poll()
        self.assertEqual(state.pending_request.request_id, disable_id)
        self.assertNotIn("SAVE", self.board.command_actions())
        self.assertIsNone(state.saved_settings)
        self.board.push_reply("DISABLE", disable_id, settings=wanted)
        state = self.wait(lambda value: value.pending_request is None)
        self.assertIsNone(state.saved_settings)
        self.assertNotIn("SAVE", self.board.command_actions())

    def test_disable_replaces_only_an_unsent_request(self):
        session = BenchSession(port="sintetica")
        # Sem iniciar o worker, o pedido permanece na fila e pode ser substituído.
        session._state = replace(  # noqa: SLF001 - estado sintético do teste
            session.state,
            connection="connected",
            port="sintetica",
            active_settings=BenchSettings(),
        )
        first_id = session.send_request("CALIBRATE")
        self.assertEqual(session.state.pending_request.request_id, first_id)
        disable_id = session.send_request("DISABLE")
        self.assertEqual(session.state.pending_request.request_id, disable_id)
        self.assertNotEqual(first_id, disable_id)
        queued = [command.action for command in session._commands]  # noqa: SLF001
        self.assertEqual(queued, ["DISABLE"])
        self.assertEqual(session.poll().request_outcome.status, "cancelled")


class RequestControlTests(SessionTestCase):
    """O mesmo pedido de ARM/ENABLE/DISABLE que botão e ponte usam."""

    def push_control(self, **changes):
        status = replace(ControlStatus(10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
                         **changes)
        self.board.push(frame_message(MSG_CONTROL, CONTROL.pack(*astuple(status))))

    def test_request_control_returns_the_request_id_or_the_refusal_reason(self):
        session = self.connect()
        self.push_control(calibrated=0, state_ready=0)
        self.wait(lambda value: value.control_status is not None)
        requested = session.request_control("ARM")
        self.assertFalse(requested.sent)
        self.assertIn("Identificar polos", requested.reason)
        self.assertEqual(self.board.command_actions(), ["GET"])
        self.push_control()
        self.wait(lambda value: value.control_status is not None
                  and value.control_status.calibrated == 1)
        requested = session.request_control("ARM")
        self.assertTrue(requested.sent)
        self.assertEqual(requested.action, "ARM")
        self.assertTrue(self.board.wait_for_command("ARM"))
        self.assertEqual(requested.request_id, session.state.pending_request.request_id)

    def test_disconnected_session_returns_the_reason_without_queueing(self):
        session = BenchSession()
        for action in ("ARM", "ENABLE", "DISABLE"):
            with self.subTest(action=action):
                requested = session.request_control(action)
                self.assertFalse(requested.sent)
                self.assertIn("Placa desconectada", requested.reason)
        self.assertIsNone(session.state.pending_request)

    def test_pending_request_refuses_new_commands_but_disable_keeps_priority(self):
        session = self.connect()
        self.board.reply_enabled = False
        first_id = session.send_request("SET", replace(BenchSettings(), motor_period_us=7500))
        self.assertTrue(self.board.wait_for_command("SET"))
        refused = session.request_control("ENABLE")
        self.assertFalse(refused.sent)
        self.assertIn("pedido pendente", refused.reason)
        requested = session.request_control("DISABLE")
        self.assertTrue(requested.sent)
        self.assertNotEqual(requested.request_id, first_id)
        self.assertTrue(self.board.wait_for_command("DISABLE"))
        self.assertEqual(session.state.pending_request.action, "DISABLE")

    def test_disable_replaces_the_pending_request_and_late_ack_does_not_confirm_it(self):
        session = self.connect()
        self.board.reply_enabled = False
        set_id = session.send_request("SET", replace(BenchSettings(), motor_period_us=7600))
        self.assertTrue(self.board.wait_for_command("SET"))
        requested = session.request_control("DISABLE")
        self.assertTrue(requested.sent)
        self.assertNotEqual(requested.request_id, set_id)
        self.assertTrue(self.board.wait_for_command("DISABLE"))
        state = session.state
        self.assertEqual(state.pending_request.request_id, requested.request_id)
        self.assertEqual(state.request_outcome.request_id, set_id)
        self.assertEqual(state.request_outcome.status, "cancelled")
        # O ACK atrasado do SET não confirma a parada nem muda os ajustes.
        self.board.push_reply("SET", set_id, settings=BenchSettings())
        state = session.poll()
        self.assertEqual(state.pending_request.request_id, requested.request_id)
        self.assertNotEqual(state.request_outcome.status, "OK")
        self.assertEqual(state.active_settings, BenchSettings())
        self.assertNotIn("SAVE", self.board.command_actions())
        # Somente a resposta correspondente confirma a parada.
        self.board.push_reply("DISABLE", requested.request_id)
        state = self.wait(lambda value: value.pending_request is None)
        self.assertEqual(state.request_outcome.action, "DISABLE")
        self.assertEqual(state.request_outcome.status, "OK")

    def test_disable_during_lqr_calibration_uses_the_same_entry(self):
        session = self.connect()
        self.assertTrue(session.start_lqr_calibration())
        self.wait(lambda value: value.lqr_calibration is not None)
        requested = session.request_control("DISABLE")
        self.assertTrue(requested.sent)
        self.assertTrue(self.board.wait_for_command("DISABLE", timeout=1.0))
        state = self.wait(lambda value: value.lqr_calibration is not None
                          and not value.lqr_calibration.active
                          and value.pending_request is None)
        self.assertEqual(state.request_outcome.request_id, requested.request_id)


class CalibrationTests(SessionTestCase):
    def test_stop_removes_calibration_start_before_the_worker_consumes_it(self):
        session = BenchSession()
        session._state = replace(session.state, connection="connected", active_settings=BenchSettings())
        session.start_lqr_calibration()
        self.assertIsNone(session.state.lqr_calibration)
        request_id = session.send_request("DISABLE")
        command = session._next_command()
        self.assertEqual(command.action, "DISABLE")
        self.assertEqual(command.request_id, request_id)
        self.assertIsNone(session._next_command())
        self.assertIsNone(session.state.lqr_calibration)
        state = session.poll()
        self.assertFalse(state.lqr_calibration.active)
        self.assertEqual(state.lqr_calibration.phase, "cancelled")
        self.assertEqual(state.pending_request.action, "DISABLE")
        session._handle_command(self.board, command, None, 1.0)
        self.assertEqual(self.board.command_actions(), ["DISABLE"])
        self.assertNotIn("SAVE", self.board.command_actions())

    def test_disable_during_lqr_calibration_cancels_and_stops_motor(self):
        session = self.connect()
        session.start_lqr_calibration()
        self.wait(lambda state: state.lqr_calibration is not None)
        request_id = session.send_request("DISABLE")
        # A rotina envia a parada direto no worker, sem depender de renderização.
        self.assertTrue(self.board.wait_for_command("DISABLE", timeout=1.0))
        state = self.wait(lambda value: value.lqr_calibration is not None
                          and not value.lqr_calibration.active
                          and value.pending_request is None)
        self.assertIn(state.request_outcome.status, ("cancelled", "OK", "error"))
        self.assertEqual(state.request_outcome.request_id, request_id)
        self.assertFalse(session.cancel_lqr_calibration())

    def test_calibration_result_is_typed_without_synthetic_status_reply(self):
        session = self.connect()
        session.start_lqr_calibration()
        state = self.wait(lambda value: value.lqr_calibration is not None)
        update = state.lqr_calibration
        self.assertIsInstance(update.active, bool)
        self.assertIsInstance(update.phase, str)
        self.assertIsInstance(update.progress, float)
        self.assertIsInstance(update.message, str)
        self.assertTrue(update.settings is None or isinstance(update.settings, BenchSettings))
        session.cancel_lqr_calibration()
        self.wait(lambda value: value.lqr_calibration is not None
                  and not value.lqr_calibration.active)

    def request_encoder_calibration(self, session):
        """Envia a calibração da curva e confirma o ACK, como a GUI faz."""
        session.send_request("CALIBRATION", calibration=(1, 0, 1))
        state = self.wait(lambda value: value.pending_request is None)
        self.assertEqual(state.request_outcome.action, "CALIBRATION")
        self.assertEqual(state.request_outcome.status, "OK")
        self.assertTrue(self.board.wait_for_command("CALIBRATION"))

    def deliver_calibration(self, settings, state, error=0, samples=402):
        """Publica o conjunto calculado e o estado de calibração da placa."""
        self.board.settings = settings
        self.board.push_reply("STATUS", 0, settings=settings)
        self.wait(lambda value: value.active_settings == settings)
        status = CalibrationStatus(10000, 1, 0, state, 100 if state != 4 else 0, 180,
                                   samples, error)
        self.board.push(frame_message(MSG_CALIBRATION, CALIBRATION.pack(*astuple(status))))
        return status

    def test_applied_calibration_never_marks_settings_as_saved(self):
        session = self.connect()
        self.assertIsNone(session.state.saved_settings)
        self.request_encoder_calibration(session)
        calibrated = replace(BenchSettings(), pendulum_min_mv=358, pendulum_max_mv=2993)
        self.deliver_calibration(calibrated, state=3)
        # O STATUS e o APPLIED anunciam o conjunto novo, mas não gravam na NVS.
        self.assertIsNone(session.state.saved_settings)
        state = self.wait(lambda value: value.calibration_status is not None
                          and value.calibration_status.state == 3)
        self.assertEqual(state.active_settings, calibrated)
        self.assertIsNone(state.saved_settings)
        self.assertNotIn("SAVE", self.board.command_actions())

    def test_failed_calibration_keeps_persistence_unknown(self):
        session = self.connect()
        self.request_encoder_calibration(session)
        calibrated = replace(BenchSettings(), pendulum_min_mv=358, pendulum_max_mv=2993)
        self.deliver_calibration(calibrated, state=4, error=0x103, samples=10)
        state = self.wait(lambda value: value.calibration_status is not None
                          and value.calibration_status.state == 4)
        self.assertIsNone(state.saved_settings)

    def test_rejected_request_keeps_persistence_unknown(self):
        session = self.connect()
        self.board.reply_enabled = False
        request_id = session.send_request("CALIBRATION", calibration=(1, 0, 1))
        self.assertTrue(self.board.wait_for_command("CALIBRATION"))
        self.board.push_reply("CALIBRATION", request_id, status=3)
        state = self.wait(lambda value: value.pending_request is None)
        self.assertEqual(state.request_outcome.status, "ERROR")
        self.assertIsNone(state.saved_settings)


class StateTests(SessionTestCase):
    def test_samples_keep_their_causal_control_and_settings_context(self):
        session = BenchSession()
        settings = BenchSettings()
        session._state = replace(session.state, active_settings=settings)
        first = parse_line(LINE)
        second = replace(first, sequence=2, time_us=21000,
                         pendulum_time_us=20500, motor_time_us=20000)
        first_control = ControlStatus(10000, *([0] * 14))
        second_control = replace(first_control, time_us=20000)
        session._publish("control", first_control, 1.0)
        session._publish_sample(first, session.state.stats, 1.1)
        session._publish("control", second_control, 1.2)
        session._publish_sample(second, session.state.stats, 1.3)
        state = session.poll()
        self.assertEqual(state.control_status, second_control)
        self.assertEqual(state.samples[0].control_status, first_control)
        self.assertEqual(state.samples[1].control_status, second_control)
        self.assertEqual(state.samples[0].active_settings, settings)
        self.assertEqual(state.samples[1].active_settings, settings)

    def test_board_reset_clears_balance_control_and_diagnostics(self):
        self.connect()
        self.receive_sample(parse_line(LINE))
        control = CONTROL.pack(
            10000, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        )
        balance = BALANCE.pack(10000, 0, 0, 0, 0, 0, 0, 0)
        self.board.push(frame_message(MSG_CONTROL, control))
        self.board.push(frame_message(MSG_BALANCE, balance))
        self.wait(lambda value: value.control_status is not None and value.balance_status is not None)
        # O relógio da placa recua: é um reinício, não uma amostra atrasada.
        self.receive_sample(replace(parse_line(LINE), sequence=2, time_us=1000,
                                    pendulum_time_us=500, motor_time_us=500,
                                    pendulum_i2c_time_us=0, motor_i2c_time_us=0))
        state = self.wait(lambda value: value.board_reset_count == 1)
        self.assertIsNone(state.control_status)
        self.assertIsNone(state.balance_status)
        self.assertIsNone(state.motion_status)
        self.assertEqual(state.latest_sample.time_us, 1000)

    def test_board_reset_discards_pending_request_and_ignores_late_reply(self):
        self.connect()
        self.receive_sample(parse_line(LINE))
        self.wait(lambda value: value.latest_sample is not None)
        self.board.reply_enabled = False
        wanted = replace(BenchSettings(), motor_period_us=7600)
        request_id = self.session.send_request("SET", wanted)
        self.assertTrue(self.board.wait_for_command("SET"))
        # O relógio recua: a placa reiniciou e o SET pendente foi perdido.
        self.receive_sample(replace(parse_line(LINE), sequence=2, time_us=1000,
                                    pendulum_time_us=500, motor_time_us=500,
                                    pendulum_i2c_time_us=0, motor_i2c_time_us=0))
        state = self.wait(lambda value: value.board_reset_count == 1)
        self.assertIsNone(state.active_settings)
        self.assertIsNone(state.saved_settings)
        self.assertEqual(state.pending_request.action, "GET")
        # O ACK antigo é injetado sem resposta automática do GET novo.
        self.board.push_reply("SET", request_id, settings=wanted)
        time.sleep(0.2)
        state = self.session.poll()
        # A resposta antiga não pode reativar ajustes nem disparar gravação.
        self.assertIsNone(state.last_reply)
        self.assertEqual(state.pending_request.action, "GET")
        self.assertIsNone(state.active_settings)
        self.assertNotIn("SAVE", self.board.command_actions())

    def test_disconnect_clears_pending_save_chain(self):
        session = self.connect()
        wanted = replace(BenchSettings(), motor_period_us=7600)
        self.board.reply_enabled = False
        session.send_request("SAVE", wanted)
        self.assertTrue(self.board.wait_for_command("SET"))
        self.board.close()
        state = self.wait(lambda value: value.connection == "disconnected")
        self.assertIsNone(state.pending_request)
        self.assertIsNone(state.saved_settings)
        self.assertNotIn("SAVE", self.board.command_actions())

    def test_disconnect_reports_link_error_and_clears_transient_state(self):
        self.connect()
        self.receive_sample(parse_line(LINE))
        self.wait(lambda value: value.latest_sample is not None)
        self.board.close()
        state = self.wait(lambda value: value.connection == "disconnected")
        self.assertIn("porta fechada", state.link_error)
        self.assertIsNone(state.control_status)
        self.assertIsNone(state.pending_request)

    def test_worker_exception_becomes_a_link_error_event(self):
        self.board.read_error = RuntimeError("falha fatal do worker")
        self.session = BenchSession(
            port="sintetica",
            open_connection=lambda *_args: self.board,
            scan=lambda *_args, **_kwargs: [],
        )
        self.session.start()
        state = self.wait(lambda value: value.connection == "disconnected")
        self.assertIn("RuntimeError", state.link_error)
        self.assertIn("falha fatal do worker", state.link_error)

    def test_heartbeat_is_visible_without_gui_or_telemetry(self):
        self.connect()
        state = self.wait(lambda value: value.heartbeats_sent >= 2)
        self.assertIsNotNone(state.last_heartbeat_s)
        self.assertGreaterEqual(self.board.heartbeats, 2)

    def test_sample_queue_drops_oldest_and_counts(self):
        session = self.connect(sample_queue_size=2)
        for sequence in range(1, 31):
            self.receive_sample(replace(parse_line(LINE), sequence=sequence,
                                        time_us=10000 + sequence * 5000,
                                        pendulum_time_us=9800 + sequence * 5000,
                                        motor_time_us=9900 + sequence * 5000))
        time.sleep(0.3)
        state = session.poll()
        self.assertLessEqual(len(state.samples), 2)
        self.assertGreaterEqual(state.dropped_samples, 20)
        self.assertEqual(state.stats.received_frames, 30)
        self.assertEqual(state.latest_sample.sequence, 30)

    def test_settings_change_does_not_discard_later_samples(self):
        session = self.connect()
        first = replace(parse_line(LINE), sequence=1, time_us=20000,
                        pendulum_time_us=19000, motor_time_us=19500)
        self.receive_sample(first)
        time.sleep(0.05)
        wanted = replace(BenchSettings(), motor_period_us=7500)
        session.send_request("SET", wanted)
        self.assertTrue(self.board.wait_for_command("SET"))
        second = replace(first, sequence=2, time_us=30000,
                         pendulum_time_us=29000, motor_time_us=29500)
        self.receive_sample(second)
        time.sleep(0.1)
        state = session.poll()
        records = {record.sample.sequence: record for record in state.samples}
        self.assertIn(1, records)
        self.assertIn(2, records)
        self.assertLess(records[1].settings_generation, records[2].settings_generation)
        self.assertEqual(state.active_settings, wanted)
        self.assertEqual(state.latest_sample.sequence, 2)
        self.assertEqual(state.settings_generation, records[2].settings_generation)

    def test_start_after_disconnect_discards_old_state_and_restarts_worker(self):
        session = self.connect()
        self.receive_sample(parse_line(LINE))
        self.wait(lambda value: value.latest_sample is not None)
        old_thread = session._thread  # noqa: SLF001 - verifica o worker encerrado
        self.board.close()
        self.wait(lambda value: value.connection == "disconnected")
        self.board = FakeBoard()
        session.start()
        state = self.wait(lambda value: value.connection == "connected"
                          and value.active_settings is not None)
        self.assertFalse(old_thread.is_alive())
        self.assertIsNone(state.latest_sample)
        self.assertEqual(state.stats.received_frames, 0)
        self.assertEqual(state.samples, ())
        self.assertEqual(state.dropped_samples, 0)
        self.assertIsNone(state.saved_settings)
        self.assertEqual(state.board_reset_count, 0)
        self.assertEqual(self.board.command_actions(), ["GET"])

    def test_close_observation_without_disarming_board(self):
        session = self.connect()
        thread = session._thread  # noqa: SLF001 - verifica o join do worker
        session.close()
        self.assertFalse(thread.is_alive())
        self.assertIsNone(session._thread)
        self.assertEqual(session.state.connection, "closed")
        self.assertIsNone(session.state.pending_request)
        self.assertIsNone(session.state.lqr_calibration)
        self.assertEqual(self.board.command_actions(), ["GET"])

    def test_terminal_feeder_can_stop_with_a_full_display_queue(self):
        pending = Queue(maxsize=1)
        pending.put("saída antiga")
        stop = threading.Event()

        def poll():
            stop.set()
            return SimpleNamespace(link_error=None, latest_sample=parse_line(LINE), stats=StreamStats())

        worker = threading.Thread(target=_feed_text, args=(SimpleNamespace(poll=poll), pending, stop),
                                  daemon=True)
        worker.start()
        worker.join(timeout=.5)
        self.assertFalse(worker.is_alive())
        self.assertEqual(pending.get_nowait()[0], parse_line(LINE))

    def test_read_serial_legacy_stats_are_not_shared(self):
        self.connect()
        self.receive_sample(parse_line(LINE))
        state = self.wait(lambda value: value.latest_sample is not None)
        self.assertIsInstance(state.stats.received_frames, int)
        self.assertNotIsInstance(state.stats, StreamStats)


class PortSearchTests(SessionTestCase):
    def test_search_cancellation_passes_stop_to_scan(self):
        # O stop do fechamento chega à varredura e interrompe a busca sem
        # esperar o timeout de porta.
        stop_seen = []

        def scan(baud, stop):
            stop_seen.append(stop)
            stop.set()
            return []

        self.session = BenchSession(port=None, baud=115200, scan=scan)
        self.session.start()
        thread = self.session._thread  # noqa: SLF001 - verifica o fim do worker
        thread.join(timeout=2)
        self.assertFalse(thread.is_alive())
        self.session.close()
        self.assertEqual(len(stop_seen), 1)
        self.assertTrue(stop_seen[0].is_set())
        self.assertEqual(self.session.state.connection, "closed")

    def test_multiple_boards_accept_only_compatible_port(self):
        # A GUI lista as placas vistas; só um dispositivo com firmware é aceito.
        matching = (PortResult("COM3", "First", "firmware"), PortResult("COM4", "Second", "firmware"))
        opened = []

        def open_connection(port, baud):
            opened.append((port, baud))
            return self.board

        self.session = BenchSession(port=None, baud=115200,
                                    scan=lambda *_args, **_kwargs: matching,
                                    open_connection=open_connection)
        self.session.start()
        state = self.wait(lambda value: value.ports == matching)
        self.assertEqual(state.connection, "searching")
        self.session.choose_port("COM5")
        self.session.choose_port("COM4")
        state = self.wait(lambda value: value.connection == "connected")
        self.assertEqual(opened, [("COM4", 115200)])
        self.assertEqual(state.port, "COM4")


if __name__ == "__main__":
    unittest.main()
