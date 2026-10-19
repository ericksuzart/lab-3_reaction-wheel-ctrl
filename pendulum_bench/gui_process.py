"""Executa a GUI em outro processo para manter Ctrl+C disponível."""

import json
import subprocess
import sys

from .display import check_display
from .process_control import stop_process, wait_process


def run_gui(args):
    check_display()
    # Só o filho carrega Dear PyGui e usa serial/CSV. O pai atende o terminal.
    process = subprocess.Popen([sys.executable, "-m", "pendulum_bench.gui", json.dumps(vars(args), default=str)],
                               start_new_session=True)
    try:
        return_code = wait_process(process)
    finally:
        stop_process(process)
    if return_code != 0:
        raise RuntimeError(f"A interface encerrou com erro ({return_code}).")
