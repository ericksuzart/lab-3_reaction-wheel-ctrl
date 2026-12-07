"""Gera os codecs C e Python a partir de proto/telemetry.bitproto.

O C fica em src/telemetry/generated/ e é compilado pelo firmware; o Python é o
módulo pendulum_bench/telemetry_bp.py do pacote instalável. O CMake chama este
script ao configurar o build.
"""

from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
SCHEMA = ROOT / "proto/telemetry.bitproto"
C_OUTPUT = ROOT / "src/telemetry/generated"
PYTHON_MODULE = ROOT / "pendulum_bench/telemetry_bp.py"


def generate(language, output):
    """Executa o compilador bitproto para uma linguagem e diretório de saída."""
    subprocess.run(["bitproto", *language, str(SCHEMA), str(output)], check=True)


def prepare_python_codec(source):
    """Acrescenta a supressão do lint ao código gerado, que não é editado à mão."""
    if not source.endswith(b"\n"):
        source += b"\n"
    return b"# ruff: noqa\n" + source


def main():
    C_OUTPUT.mkdir(parents=True, exist_ok=True)
    # O C otimizado não precisa da biblioteca de runtime no alvo.
    generate(["-O", "--endian=little", "c"], C_OUTPUT)
    # O gerador Python 1.3.2 não aceita -O: o codec usa bitprotolib, declarada
    # nas dependências do pacote. Gerar em diretório temporário evita deixar um
    # módulo parcial no pacote se o compilador falhar.
    with tempfile.TemporaryDirectory() as folder:
        generate(["py"], Path(folder))
        generated = prepare_python_codec((Path(folder) / "telemetry_bp.py").read_bytes())
    if not PYTHON_MODULE.exists() or PYTHON_MODULE.read_bytes() != generated:
        PYTHON_MODULE.write_bytes(generated)


if __name__ == "__main__":
    main()
