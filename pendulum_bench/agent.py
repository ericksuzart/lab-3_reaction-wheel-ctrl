"""Cliente de linha de comando da ponte local do agente.

Exemplos:
    python3 -m pendulum_bench.agent status
    python3 -m pendulum_bench.agent samples '{"count": 20}'
    python3 -m pendulum_bench.agent apply '{"settings": {"current_limit_ma": 250}}'
    python3 -m pendulum_bench.agent lqr.start

Imprime o result em JSON na saída padrão e sai com código 1 em qualquer erro
(conexão, protocolo ou erro devolvido pelo handler da GUI).
"""

import argparse
import json
import sys

from .agent_bridge import DEFAULT_AGENT_HOST, DEFAULT_AGENT_PORT, AgentError, call


def main(argv=None):
    parser = argparse.ArgumentParser(description="Consulta a GUI da bancada pela ponte local.")
    parser.add_argument("--host", default=DEFAULT_AGENT_HOST, help=f"Endereço da ponte (padrão: {DEFAULT_AGENT_HOST})")
    parser.add_argument("--port", type=int, default=DEFAULT_AGENT_PORT,
                        help=f"Porta da ponte (padrão: {DEFAULT_AGENT_PORT})")
    parser.add_argument("--timeout", type=float, default=5.0,
                        help="Tempo limite em segundos para o pedido e a resposta (padrão: 5)")
    parser.add_argument("method", help="Método executado pelo handler da GUI")
    parser.add_argument("params", nargs="?", default="{}",
                        help="Parâmetros em JSON (objeto; padrão: {})")
    args = parser.parse_args(argv)
    if args.timeout <= 0:
        parser.error("--timeout deve ser positivo")
    try:
        params = json.loads(args.params)
    except json.JSONDecodeError as error:
        print(f"erro: params inválidos: {error}", file=sys.stderr)
        return 1
    if not isinstance(params, dict):
        print("erro: params deve ser um objeto JSON", file=sys.stderr)
        return 1
    try:
        result = call(args.host, args.port, args.method, params, timeout=args.timeout)
    except (AgentError, ValueError) as error:
        print(f"erro: {error}", file=sys.stderr)
        return 1
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
