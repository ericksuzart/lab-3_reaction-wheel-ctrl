"""Acesso local do agente à bancada em execução (ponte, servidor e cliente).

A GUI é a única dona da serial. A ponte expõe um servidor TCP em 127.0.0.1 que
recebe pedidos JSON de um agente local, executados na thread da GUI, e devolve a
resposta. O agente lê o estado e envia os mesmos comandos que os botões da
interface. O protocolo é uma linha JSON por pedido/resposta:

    {"id": 1, "method": "status", "params": {}}
    {"id": 1, "ok": true, "result": {...}}
    {"id": 1, "ok": false, "error": "..."}

Contrato:
- AgentBridge(handler, host="127.0.0.1", port=47600): handler(method, params) roda
  na thread da GUI e devolve valor serializável em JSON; ValueError vira
  resposta de erro com a mensagem.
- AgentBridge.handle_pending(limit=8): chamada pela GUI a cada quadro; consome
  pedidos e enfileira respostas. Nunca bloqueia.
- AgentBridge.start()/close(): sobem/derrubam o servidor; start levanta OSError
  se a porta estiver ocupada.
- call(host, port, method, params): cliente síncrono usado pelo CLI.

Rede: o servidor só escuta em loopback (127.0.0.1/8). O host de bind é validado
e qualquer endereço de LAN, 0.0.0.0 ou público é recusado; a API não é
alcançável pela rede local nem pela web, apenas por processos da própria
máquina.

O módulo não importa Dear PyGui nem toca na serial: a GUI injeta o handler e a
serial continua sendo dela. Cada conexão tem uma thread daemon que espera a
resposta; a thread da GUI apenas retira pedidos da fila e executa o handler.
"""

from __future__ import annotations

import ipaddress
import itertools
import json
import logging
import queue
import socket
import threading
import time

DEFAULT_AGENT_HOST = "127.0.0.1"
DEFAULT_AGENT_PORT = 47600
AGENT_PROTOCOL_VERSION = 1

_ACCEPT_TIMEOUT_S = 0.2
_RESPONSE_POLL_S = 0.1
_CLOSE_JOIN_TIMEOUT_S = 2.0
_REQUEST_IDS = itertools.count(1)

_logger = logging.getLogger(__name__)


class AgentError(Exception):
    """Erro do protocolo ou devolvido pelo handler da GUI."""


def validate_bind_host(host):
    """Aceita apenas loopback IPv4 (127.0.0.1/8) ou 'localhost'.

    A API do agente não pode ser alcançada pela rede local nem pela web. Um modo
    LAN exigiria opt-in explícito com token e não é oferecido hoje.
    """
    if not isinstance(host, str) or not host.strip():
        raise ValueError("host da ponte deve ser um texto não vazio")
    candidate = host.strip().lower()
    if candidate == "localhost":
        return DEFAULT_AGENT_HOST
    try:
        address = ipaddress.IPv4Address(candidate)
    except ipaddress.AddressValueError:
        raise ValueError(f"host da ponte inválido: {host!r}") from None
    if not address.is_loopback:
        raise ValueError("a ponte do agente só escuta em loopback (127.0.0.1); "
                         "acesso pela rede local ou pela web não é permitido")
    return str(address)


def _is_loopback_address(host):
    try:
        return ipaddress.IPv4Address(host).is_loopback
    except ipaddress.AddressValueError:
        return False


class _PendingRequest:
    """Pedido recebido da rede aguardando execução na thread da GUI.

    A thread da GUI preenche `response_line` e sinaliza `done`. Se o agente
    desistir antes (timeout), `abandoned` é marcado para que o pedido não seja
    executado depois de velho — um comando de motor não pode disparar atrasado.
    """

    def __init__(self, request_id, method, params):
        self.request_id = request_id
        self.method = method
        self.params = params
        self.response_line = None
        self.done = threading.Event()
        self.abandoned = False
        self.lock = threading.Lock()


class AgentBridge:
    """Servidor local de pedidos do agente, drenado pela thread da GUI."""

    def __init__(self, handler, *, host=DEFAULT_AGENT_HOST, port=DEFAULT_AGENT_PORT,
                 response_timeout_s=5.0):
        if not callable(handler):
            raise TypeError("handler deve ser chamável")
        if response_timeout_s <= 0:
            raise ValueError("response_timeout_s deve ser positivo")
        self._handler = handler
        self._host = validate_bind_host(host)
        self._port = port
        self._bound_port = None
        self._bound_host = None
        self._response_timeout_s = response_timeout_s
        self._requests = queue.Queue()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._connections = set()
        self._listener = None
        self._thread = None

    def start(self):
        """Abre o servidor local; levanta OSError se a porta estiver ocupada."""
        with self._lock:
            if self._thread is not None:
                raise RuntimeError("a ponte já foi iniciada")
            listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                # SO_REUSEADDR evita TIME_WAIT entre execuções da GUI; o bind em
                # 127.0.0.1 impede acesso pela rede.
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                listener.bind((self._host, self._port))
                listener.listen(socket.SOMAXCONN)
                listener.settimeout(_ACCEPT_TIMEOUT_S)
            except OSError:
                listener.close()
                raise
            self._listener = listener
            bound_host, bound_port = listener.getsockname()[:2]
            if not _is_loopback_address(bound_host):
                listener.close()
                raise RuntimeError("a ponte do agente recusou escutar fora do loopback")
            self._bound_host = bound_host
            self._bound_port = bound_port
            self._requests = queue.Queue()
            self._connections.clear()
            self._stop.clear()
            self._thread = threading.Thread(target=self._serve, args=(listener,),
                                            name="agent-bridge", daemon=True)
            self._thread.start()

    def close(self):
        """Derruba o servidor; chamadas repetidas não fazem nada."""
        with self._lock:
            self._stop.set()
            listener = self._listener
            thread = self._thread
            self._listener = None
            self._thread = None
        if listener is None and thread is None:
            return
        if listener is not None:
            try:
                listener.close()
            except OSError:
                pass
        # Pedidos ainda na fila recebem erro imediato; a serial não é tocada.
        self._fail_pending("a ponte foi encerrada")
        with self._lock:
            connections = list(self._connections)
            self._connections.clear()
        for connection in connections:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                connection.close()
            except OSError:
                pass
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=_CLOSE_JOIN_TIMEOUT_S)

    def handle_pending(self, limit=8):
        """Executa até `limit` pedidos na thread chamadora (a da GUI).

        Devolve quantos pedidos foram executados. Pedidos cujo agente já
        desistiu (timeout) são descartados sem chamar o handler.
        """
        handled = 0
        for _ in range(max(0, limit)):
            try:
                request = self._requests.get_nowait()
            except queue.Empty:
                break
            if request.abandoned or self._stop.is_set():
                continue
            self._execute(request)
            handled += 1
        return handled

    @property
    def port(self):
        """Porta efetiva do servidor (importante quando port=0)."""
        return self._bound_port if self._bound_port is not None else self._port

    @property
    def host(self):
        """Endereço efetivo do bind (sempre loopback)."""
        return self._bound_host if self._bound_host is not None else self._host

    @property
    def running(self):
        return self._thread is not None and not self._stop.is_set()

    def _serve(self, listener):
        while not self._stop.is_set():
            try:
                connection, _address = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with self._lock:
                if self._stop.is_set():
                    keep = False
                else:
                    self._connections.add(connection)
                    keep = True
            if not keep:
                connection.close()
                break
            threading.Thread(target=self._serve_connection, args=(connection,),
                             name="agent-bridge-connection", daemon=True).start()

    def _serve_connection(self, connection):
        try:
            with connection:
                reader = connection.makefile("rb")
                try:
                    while not self._stop.is_set():
                        raw_line = reader.readline()
                        if not raw_line:
                            break
                        request, error_payload = self._parse_request(raw_line)
                        if request is None:
                            if error_payload is not None:
                                if not self._send_line(connection, _encode(error_payload)):
                                    break
                            continue
                        self._requests.put(request)
                        line = self._await_response(request)
                        if not self._send_line(connection, line):
                            break
                finally:
                    reader.close()
        except (OSError, ValueError):
            # A outra ponta pode fechar a conexão durante o close() da ponte.
            pass
        finally:
            with self._lock:
                self._connections.discard(connection)

    def _await_response(self, request):
        deadline = time.monotonic() + self._response_timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            if request.done.wait(min(remaining, _RESPONSE_POLL_S)):
                return request.response_line
            if self._stop.is_set():
                return _encode(_error_payload(request.request_id, "a ponte foi encerrada"))
        with request.lock:
            if request.done.is_set():
                return request.response_line
            request.abandoned = True
        # Responde o timeout mesmo assim: um leitor atrasado recebe o motivo.
        return _encode(_error_payload(request.request_id,
                                      "tempo esgotado aguardando a GUI processar o pedido"))

    @staticmethod
    def _parse_request(raw_line):
        try:
            text = raw_line.decode("utf-8").strip()
        except UnicodeDecodeError:
            return None, _error_payload(None, "pedido não está em UTF-8")
        if not text:
            return None, None
        try:
            payload = json.loads(text)
        except json.JSONDecodeError as error:
            return None, _error_payload(None, f"JSON inválido: {error.msg}")
        if not isinstance(payload, dict):
            return None, _error_payload(None, "pedido deve ser um objeto JSON")
        request_id = payload.get("id")
        method = payload.get("method")
        params = payload.get("params")
        if params is None:
            params = {}
        if not isinstance(method, str) or not method:
            return None, _error_payload(request_id, "method deve ser um texto não vazio")
        if not isinstance(params, dict):
            return None, _error_payload(request_id, "params deve ser um objeto JSON")
        return _PendingRequest(request_id, method, params), None

    def _execute(self, request):
        try:
            result = self._handler(request.method, request.params)
        except ValueError as error:
            message = str(error) or "pedido recusado"
            self._respond(request, _error_payload(request.request_id, message))
        except Exception:
            # A GUI não deve quebrar por um pedido; o agente recebe erro genérico
            # e o detalhe fica no log local.
            _logger.exception("falha inesperada no handler da ponte (método %r)", request.method)
            self._respond(request, _error_payload(request.request_id,
                                                  "erro interno no handler da GUI"))
        else:
            self._respond(request, {"id": request.request_id, "ok": True, "result": result})

    @staticmethod
    def _respond(request, payload):
        try:
            line = _encode(payload)
        except (TypeError, ValueError):
            line = _encode(_error_payload(request.request_id,
                                          "resultado do handler não é serializável em JSON"))
        with request.lock:
            if request.abandoned:
                return
            request.response_line = line
            request.done.set()

    def _fail_pending(self, message):
        while True:
            try:
                request = self._requests.get_nowait()
            except queue.Empty:
                return
            self._respond(request, _error_payload(request.request_id, message))

    @staticmethod
    def _send_line(connection, line):
        try:
            connection.sendall(line.encode("utf-8"))
        except OSError:
            return False
        return True


def _error_payload(request_id, message):
    return {"id": request_id, "ok": False, "error": message}


def _encode(payload):
    return json.dumps(payload, ensure_ascii=False) + "\n"


def call(host, port, method, params=None, *, timeout=5.0):
    """Envia um pedido à ponte e devolve o result; AgentError em qualquer falha."""
    if not isinstance(method, str) or not method:
        raise ValueError("method deve ser um texto não vazio")
    payload = {"id": next(_REQUEST_IDS), "method": method,
               "params": {} if params is None else params}
    try:
        request_line = _encode(payload).encode("utf-8")
    except (TypeError, ValueError):
        raise AgentError("params não é serializável em JSON") from None
    try:
        with socket.create_connection((host, port), timeout=timeout) as connection:
            connection.settimeout(timeout)
            connection.sendall(request_line)
            reader = connection.makefile("rb")
            try:
                response_line = reader.readline()
            finally:
                reader.close()
    except socket.timeout:
        raise AgentError(f"tempo esgotado aguardando a ponte em {host}:{port}") from None
    except OSError as error:
        raise AgentError(f"não foi possível falar com a ponte em {host}:{port}: {error}") from None
    if not response_line:
        raise AgentError("a ponte encerrou a conexão sem responder")
    try:
        response = json.loads(response_line.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise AgentError(f"resposta inválida da ponte: {error}") from None
    if not isinstance(response, dict) or response.get("id") != payload["id"]:
        raise AgentError("resposta da ponte fora do protocolo")
    if not response.get("ok"):
        message = response.get("error") or "pedido recusado pela GUI"
        raise AgentError(str(message))
    return response.get("result")
