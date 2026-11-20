"""Testes da ponte local do agente: protocolo, servidor TCP, cliente e CLI."""

import ipaddress
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
import unittest

from pendulum_bench.agent_bridge import (DEFAULT_AGENT_HOST, AgentBridge, AgentError, call,
                                         validate_bind_host)

ROOT = Path(__file__).resolve().parents[1]
ENV = dict(os.environ, PYTHONPATH=str(ROOT) + os.pathsep + os.environ.get("PYTHONPATH", ""))


class FakeHandler:
    """Handler mínimo: registra as chamadas e devolve respostas previsíveis."""

    def __init__(self):
        self.calls = []

    def __call__(self, method, params):
        self.calls.append((method, params))
        if method == "echo":
            return {"method": method, "params": params}
        if method == "status":
            return {"armed": False, "mode": 0}
        if method == "fail":
            raise RuntimeError("falha inesperada do handler")
        if method == "bad_result":
            return object()
        raise ValueError(f"método desconhecido: {method}")


def start_bridge(handler, *, response_timeout_s=5.0):
    bridge = AgentBridge(handler, port=0, response_timeout_s=response_timeout_s)
    bridge.start()
    return bridge


class Drainer:
    """Chama handle_pending em outra thread, como a GUI faria em cada quadro."""

    def __init__(self, bridge):
        self.bridge = bridge
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="test-gui-drainer", daemon=True)
        self.thread.start()

    def _run(self):
        while not self.stop.is_set():
            self.bridge.handle_pending()
            self.stop.wait(0.002)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2.0)


class AgentBridgeTests(unittest.TestCase):
    def setUp(self):
        self.handler = FakeHandler()
        self.bridge = start_bridge(self.handler)
        self.addCleanup(self.bridge.close)
        self.drainer = Drainer(self.bridge)
        self.addCleanup(self.drainer.close)

    def request(self, method, params=None, timeout=5.0):
        return call(DEFAULT_AGENT_HOST, self.bridge.port, method, params, timeout=timeout)

    def test_wire_protocol_is_one_json_line_per_message(self):
        with socket.create_connection((DEFAULT_AGENT_HOST, self.bridge.port), timeout=2.0) as connection:
            reader = connection.makefile("rb")
            try:
                connection.sendall(b'{"id": 41, "method": "echo", "params": {"angle": 1.5}}\n')
                response = json.loads(reader.readline().decode("utf-8"))
                self.assertEqual(response, {"id": 41, "ok": True,
                                            "result": {"method": "echo", "params": {"angle": 1.5}}})
                # Sem params explícitos o pedido usa {} e continua uma linha só.
                connection.sendall(b'{"id": 42, "method": "status"}\n')
                response = json.loads(reader.readline().decode("utf-8"))
                self.assertEqual(response["id"], 42)
                self.assertEqual(response["result"], {"armed": False, "mode": 0})
            finally:
                reader.close()

    def test_call_executes_handler_and_returns_result(self):
        self.assertEqual(self.request("status"), {"armed": False, "mode": 0})
        self.assertEqual(self.handler.calls, [("status", {})])

    def test_call_passes_params(self):
        self.assertEqual(self.request("echo", {"a": [1, 2]}),
                         {"method": "echo", "params": {"a": [1, 2]}})
        self.assertEqual(self.handler.calls, [("echo", {"a": [1, 2]})])

    def test_handler_value_error_becomes_clear_agent_error(self):
        with self.assertRaises(AgentError) as caught:
            self.request("não-existe")
        self.assertIn("método desconhecido", str(caught.exception))
        self.assertEqual(self.handler.calls, [("não-existe", {})])

    def test_handler_crash_returns_generic_error_without_traceback(self):
        with self.assertLogs("pendulum_bench.agent_bridge", level="ERROR"):
            with self.assertRaises(AgentError) as caught:
                self.request("fail")
        message = str(caught.exception)
        self.assertIn("erro interno", message)
        self.assertNotIn("Traceback", message)
        self.assertNotIn("falha inesperada do handler", message)

    def test_unserializable_result_becomes_error(self):
        with self.assertRaises(AgentError) as caught:
            self.request("bad_result")
        self.assertIn("serializável", str(caught.exception))

    def test_invalid_requests_do_not_kill_the_server(self):
        with socket.create_connection((DEFAULT_AGENT_HOST, self.bridge.port), timeout=2.0) as connection:
            reader = connection.makefile("rb")
            try:
                cases = [
                    (b"{isto nao e json}\n", None, "JSON inválido"),
                    (b"[1, 2]\n", None, "objeto JSON"),
                    (b'{"id": 3, "params": {}}\n', 3, "method"),
                    (b'{"id": 4, "method": "status", "params": [1]}\n', 4, "params"),
                ]
                for raw_line, request_id, expected in cases:
                    connection.sendall(raw_line)
                    response = json.loads(reader.readline().decode("utf-8"))
                    self.assertFalse(response["ok"], raw_line)
                    self.assertEqual(response["id"], request_id)
                    self.assertIn(expected, response["error"])
                # Linha vazia é ignorada; a próxima linha válida é atendida.
                connection.sendall(b"\n")
                connection.sendall(b'{"id": 5, "method": "status"}\n')
                response = json.loads(reader.readline().decode("utf-8"))
                self.assertEqual(response, {"id": 5, "ok": True,
                                            "result": {"armed": False, "mode": 0}})
            finally:
                reader.close()
        self.assertEqual(self.request("status")["armed"], False)

    def test_two_sequential_clients(self):
        self.assertEqual(self.request("echo", {"n": 1}), {"method": "echo", "params": {"n": 1}})
        self.assertEqual(self.request("echo", {"n": 2}), {"method": "echo", "params": {"n": 2}})
        self.assertEqual([method for method, _ in self.handler.calls], ["echo", "echo"])

    def test_concurrent_clients_receive_their_own_responses(self):
        results = {}
        errors = []

        def run_client(index):
            try:
                results[index] = self.request("echo", {"index": index}, timeout=10.0)
            except Exception as error:  # noqa: BLE001 - o teste precisa relatar qualquer falha
                errors.append(error)

        threads = [threading.Thread(target=run_client, args=(index,), daemon=True) for index in range(4)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(timeout=10.0)
            self.assertFalse(thread.is_alive(), "cliente concorrente não terminou")
        self.assertEqual(errors, [])
        for index in range(4):
            self.assertEqual(results[index], {"method": "echo", "params": {"index": index}})


class AgentBridgeQueueTests(unittest.TestCase):
    def test_handle_pending_respects_limit(self):
        calls = []

        def handler(method, params):
            calls.append(params["index"])
            return {"index": params["index"]}

        bridge = start_bridge(handler)
        self.addCleanup(bridge.close)
        connections = []
        readers = []
        try:
            for index in range(3):
                connection = socket.create_connection((DEFAULT_AGENT_HOST, bridge.port), timeout=2.0)
                connections.append(connection)
                readers.append(connection.makefile("rb"))
                connection.sendall(json.dumps({"id": index, "method": "echo",
                                               "params": {"index": index}}).encode("utf-8") + b"\n")
            self._wait_pending(bridge, 3)
            self.assertEqual(bridge.handle_pending(limit=1), 1)
            self.assertEqual(calls, [0])
            self.assertEqual(bridge.handle_pending(limit=1), 1)
            self.assertEqual(calls, [0, 1])
            self.assertEqual(bridge.handle_pending(), 1)
            self.assertEqual(calls, [0, 1, 2])
            for index, reader in enumerate(readers):
                response = json.loads(reader.readline().decode("utf-8"))
                self.assertEqual(response, {"id": index, "ok": True, "result": {"index": index}})
        finally:
            for reader in readers:
                reader.close()
            for connection in connections:
                connection.close()

    def _wait_pending(self, bridge, count, timeout=2.0):
        # Estado interno: o teste unitário precisa saber quando os pedidos
        # chegaram à fila antes de chamar handle_pending com limite.
        deadline = time.monotonic() + timeout
        while bridge._requests.qsize() < count:
            self.assertLess(time.monotonic(), deadline, f"{count} pedidos não chegaram à fila")
            time.sleep(0.002)


class AgentBridgeTimeoutTests(unittest.TestCase):
    def test_timeout_without_gui_never_executes_the_request(self):
        calls = []

        def handler(method, params):
            calls.append(method)
            return {"ok": True}

        bridge = start_bridge(handler, response_timeout_s=0.2)
        self.addCleanup(bridge.close)
        started = time.monotonic()
        with self.assertRaises(AgentError) as caught:
            call(DEFAULT_AGENT_HOST, bridge.port, "enable", timeout=2.0)
        self.assertIn("tempo esgotado", str(caught.exception))
        self.assertLess(time.monotonic() - started, 1.5)
        # A GUI pode drenar depois do timeout: o pedido vencido é descartado.
        self.assertEqual(bridge.handle_pending(), 0)
        self.assertEqual(calls, [])

    def test_server_keeps_serving_after_a_timeout(self):
        bridge = start_bridge(lambda method, params: {"ok": True}, response_timeout_s=0.2)
        self.addCleanup(bridge.close)
        with self.assertRaises(AgentError):
            call(DEFAULT_AGENT_HOST, bridge.port, "enable", timeout=2.0)
        outcome = {}

        def client():
            try:
                outcome["result"] = call(DEFAULT_AGENT_HOST, bridge.port, "status", timeout=2.0)
            except Exception as error:  # noqa: BLE001 - o teste precisa relatar qualquer falha
                outcome["error"] = error

        thread = threading.Thread(target=client, daemon=True)
        thread.start()
        deadline = time.monotonic() + 5.0
        while thread.is_alive() and time.monotonic() < deadline:
            bridge.handle_pending()
            time.sleep(0.002)
        thread.join(timeout=1.0)
        self.assertFalse(thread.is_alive(), "pedido posterior ao timeout não terminou")
        self.assertEqual(outcome, {"result": {"ok": True}})

    def test_close_answers_pending_request_and_does_not_hang(self):
        calls = []

        def handler(method, params):
            calls.append(method)
            return None

        bridge = start_bridge(handler)
        outcome = {}

        def client():
            try:
                outcome["result"] = call(DEFAULT_AGENT_HOST, bridge.port, "enable", timeout=5.0)
            except Exception as error:  # noqa: BLE001 - o teste precisa relatar qualquer falha
                outcome["error"] = error

        thread = threading.Thread(target=client, daemon=True)
        thread.start()
        time.sleep(0.2)  # deixa o pedido entrar na fila da ponte
        started = time.monotonic()
        bridge.close()
        elapsed = time.monotonic() - started
        thread.join(timeout=2.0)
        self.assertFalse(thread.is_alive(), "cliente ficou pendurado no close")
        self.assertLess(elapsed, 2.0)
        self.assertIsInstance(outcome.get("error"), AgentError)
        self.assertEqual(calls, [])
        bridge.close()  # idempotente


class AgentBridgeLifecycleTests(unittest.TestCase):
    def test_lifecycle_and_ephemeral_port(self):
        bridge = AgentBridge(FakeHandler(), port=0)
        self.assertFalse(bridge.running)
        bridge.start()
        try:
            self.assertTrue(bridge.running)
            self.assertGreater(bridge.port, 0)
            port = bridge.port
        finally:
            bridge.close()
        self.assertFalse(bridge.running)
        bridge.close()
        with self.assertRaises(AgentError):
            call(DEFAULT_AGENT_HOST, port, "status", timeout=1.0)

    def test_close_before_start_does_nothing(self):
        bridge = AgentBridge(FakeHandler(), port=0)
        bridge.close()
        self.assertFalse(bridge.running)

    def test_start_on_busy_port_raises_os_error(self):
        blocker = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        blocker.bind((DEFAULT_AGENT_HOST, 0))
        blocker.listen(1)
        self.addCleanup(blocker.close)
        bridge = AgentBridge(FakeHandler(), port=blocker.getsockname()[1])
        with self.assertRaises(OSError):
            bridge.start()
        self.assertFalse(bridge.running)

    def test_handle_pending_without_requests_does_not_block(self):
        bridge = start_bridge(FakeHandler())
        self.addCleanup(bridge.close)
        started = time.monotonic()
        self.assertEqual(bridge.handle_pending(), 0)
        self.assertEqual(bridge.handle_pending(limit=0), 0)
        self.assertLess(time.monotonic() - started, 0.1)


class AgentClientTests(unittest.TestCase):
    def test_call_reports_connection_failure(self):
        probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        probe.bind((DEFAULT_AGENT_HOST, 0))
        port = probe.getsockname()[1]
        probe.close()
        with self.assertRaises(AgentError) as caught:
            call(DEFAULT_AGENT_HOST, port, "status", timeout=1.0)
        self.assertIn("não foi possível falar com a ponte", str(caught.exception))

    def test_call_times_out_when_server_does_not_answer(self):
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind((DEFAULT_AGENT_HOST, 0))
        listener.listen(1)
        port = listener.getsockname()[1]
        release = threading.Event()

        def hold_connection():
            try:
                connection, _address = listener.accept()
                try:
                    release.wait(2.0)
                finally:
                    connection.close()
            except OSError:
                pass

        worker = threading.Thread(target=hold_connection, daemon=True)
        worker.start()
        try:
            with self.assertRaises(AgentError) as caught:
                call(DEFAULT_AGENT_HOST, port, "status", timeout=0.2)
            self.assertIn("tempo esgotado", str(caught.exception))
        finally:
            release.set()
            listener.close()
            worker.join(timeout=2.0)

    def test_call_rejects_non_serializable_params(self):
        with self.assertRaises(AgentError) as caught:
            call(DEFAULT_AGENT_HOST, 1, "status", {"bad": object()})
        self.assertIn("serializável", str(caught.exception))

    def test_call_requires_method_name(self):
        with self.assertRaises(ValueError):
            call(DEFAULT_AGENT_HOST, 1, "")


class AgentCliTests(unittest.TestCase):
    def setUp(self):
        self.handler = FakeHandler()
        self.bridge = start_bridge(self.handler)
        self.drainer = Drainer(self.bridge)
        self.addCleanup(self.bridge.close)
        self.addCleanup(self.drainer.close)

    def run_cli(self, *args, timeout=15.0):
        return subprocess.run(
            [sys.executable, "-m", "pendulum_bench.agent", *args],
            capture_output=True, text=True, timeout=timeout, cwd=ROOT, env=ENV,
        )

    def test_cli_prints_result_json_and_exits_zero(self):
        completed = self.run_cli("--host", DEFAULT_AGENT_HOST, "--port", str(self.bridge.port),
                                 "echo", '{"a": 1}')
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertEqual(json.loads(completed.stdout), {"method": "echo", "params": {"a": 1}})
        self.assertEqual(completed.stderr, "")

    def test_cli_uses_default_params(self):
        completed = self.run_cli("--port", str(self.bridge.port), "echo")
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertEqual(json.loads(completed.stdout), {"method": "echo", "params": {}})

    def test_cli_reports_handler_error_and_exits_one(self):
        completed = self.run_cli("--port", str(self.bridge.port), "não-existe")
        self.assertEqual(completed.returncode, 1)
        self.assertEqual(completed.stdout, "")
        self.assertIn("erro:", completed.stderr)
        self.assertIn("método desconhecido", completed.stderr)

    def test_cli_rejects_invalid_params_without_connecting(self):
        completed = self.run_cli("--port", "1", "status", "[1, 2]")
        self.assertEqual(completed.returncode, 1)
        self.assertEqual(completed.stdout, "")
        self.assertIn("params deve ser um objeto JSON", completed.stderr)

    def test_cli_reports_connection_error_and_exits_one(self):
        probe = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        probe.bind((DEFAULT_AGENT_HOST, 0))
        port = probe.getsockname()[1]
        probe.close()
        completed = self.run_cli("--port", str(port), "status")
        self.assertEqual(completed.returncode, 1)
        self.assertIn("não foi possível falar com a ponte", completed.stderr)


class AgentBridgeLoopbackTests(unittest.TestCase):
    """A API não pode ser acessada pela rede local nem pela web."""

    @staticmethod
    def non_loopback_ipv4():
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.connect(("8.8.8.8", 80))
            address = probe.getsockname()[0]
        except OSError:
            return None
        finally:
            probe.close()
        try:
            return None if ipaddress.ip_address(address).is_loopback else address
        except ValueError:
            return None

    def test_validate_bind_host_accepts_only_loopback(self):
        self.assertEqual(validate_bind_host("127.0.0.1"), "127.0.0.1")
        self.assertEqual(validate_bind_host("127.0.0.5"), "127.0.0.5")
        self.assertEqual(validate_bind_host("localhost"), DEFAULT_AGENT_HOST)
        for host in ("0.0.0.0", "192.168.0.10", "10.1.2.3", "172.16.0.5",
                     "8.8.8.8", "::1", "exemplo.com", " ", ""):
            with self.subTest(host=host), self.assertRaises(ValueError):
                validate_bind_host(host)

    def test_bridge_refuses_non_loopback_bind(self):
        for host in ("0.0.0.0", "192.168.0.10", "8.8.8.8", "::1"):
            with self.subTest(host=host), self.assertRaises(ValueError):
                AgentBridge(FakeHandler(), host=host, port=0)

    def test_listener_only_answers_on_loopback(self):
        bridge = start_bridge(FakeHandler())
        self.addCleanup(bridge.close)
        self.assertEqual(bridge.host, DEFAULT_AGENT_HOST)
        drainer = Drainer(bridge)
        self.addCleanup(drainer.close)
        self.assertEqual(call(DEFAULT_AGENT_HOST, bridge.port, "status"),
                         {"armed": False, "mode": 0})
        address = self.non_loopback_ipv4()
        if address is None:
            self.skipTest("sem endereço IPv4 não-loopback para conferir o bind")
        with self.assertRaises(OSError):
            socket.create_connection((address, bridge.port), timeout=0.5)


if __name__ == "__main__":
    unittest.main()
