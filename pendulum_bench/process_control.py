"""Espera e encerra os processos."""

import subprocess
import time


def wait_process(process, timeout_s=None):
    deadline = time.monotonic() + timeout_s if timeout_s is not None else None
    while process.poll() is None:
        if deadline is not None and time.monotonic() >= deadline:
            raise subprocess.TimeoutExpired(process.args, timeout_s)
        # Popen.wait() pode esperar 250 ms após SIGINT antes de devolvê-lo ao Python.
        time.sleep(0.01)
    return process.returncode


def stop_process(process):
    if process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=0.25)
    except (subprocess.TimeoutExpired, KeyboardInterrupt):
        process.kill()
        process.wait(timeout=0.25)
