"""Valida a sessão de bancada sem serial real e sem interface gráfica."""

from dataclasses import replace
import threading
import time
import unittest
from types import SimpleNamespace
from queue import Queue

from pendulum_bench import StreamStats
from pendulum_bench.__main__ import _feed_text
from pendulum_bench.control import ControlStatus
from pendulum_bench.discovery import PortResult
from pendulum_bench.protocol import (
    BALANCE,
    COMMAND,
    CONTROL,
    FrameDecoder,
    MSG_BALANCE,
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
from pendulum_bench.session import BenchSession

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

    def test_get_does_not_mark_saved_settings(self):
        # Após conectar, a persistência é desconhecida. GET confirma só o ativo.
        self.board.settings = replace(BenchSettings(), motor_period_us=7500)
        session = self.connect()
        state = session.poll()
        self.assertEqual(state.active_settings, self.board.settings)
        self.assertIsNone(state.saved_settings)
        session.send_request("GET")
        state = self.wait(lambda value: value.pending_request is None
                          and value.request_outcome.action == "GET")
        self.assertEqual(state.active_settings, self.board.settings)
        self.assertIsNone(state.saved_settings)

    def test_status_does_not_mark_saved_settings(self):
        self.board.settings = replace(BenchSettings(), motor_period_us=7500)
        session = self.connect()
        self.assertIsNone(session.poll().saved_settings)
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

    def test_close_joins_worker_and_clears_transient_state(self):
        session = self.connect()
        thread = session._thread  # noqa: SLF001 - verifica o join do worker
        session.close()
        self.assertFalse(thread.is_alive())
        self.assertIsNone(session._thread)
        self.assertEqual(session.state.connection, "closed")
        self.assertIsNone(session.state.pending_request)
        self.assertIsNone(session.state.lqr_calibration)
        self.assertEqual(self.board.command_actions()[-1], "DISABLE")
        self.assertNotIn("SAVE", self.board.command_actions())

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
        # Recupera a cobertura do teste antigo removido: o stop do fechamento
        # chega à varredura e interrompe a busca sem esperar o timeout de porta.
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
