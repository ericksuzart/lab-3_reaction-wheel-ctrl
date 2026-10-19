"""Limita a espera por conexões X11."""

import ctypes
import os
import subprocess
import sys

from .process_control import stop_process, wait_process


DISPLAY_TIMEOUT_S = 3


def display_is_available():
    x11 = ctypes.CDLL("libX11.so.6")
    x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
    x11.XOpenDisplay.restype = ctypes.c_void_p
    x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
    display = x11.XOpenDisplay(os.environ["DISPLAY"].encode())
    if not display:
        return False
    x11.XCloseDisplay(display)
    return True


def check_display():
    if not sys.platform.startswith("linux"):
        return
    guidance = ("No host, execute 'xhost +local:docker'. Se o erro persistir, confira DISPLAY e o mount "
                "de /tmp/.X11-unix no Devcontainer."
                if os.environ.get("DEVCONTAINER") else "Verifique DISPLAY e XAUTHORITY da sessão gráfica.")
    if not os.environ.get("DISPLAY"):
        raise RuntimeError(f"DISPLAY não definido. {guidance}")
    # XOpenDisplay pode bloquear sem atender SIGINT; o processo principal fica livre.
    process = subprocess.Popen([sys.executable, "-m", "pendulum_bench.display"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        return_code = wait_process(process, DISPLAY_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f"X11 não respondeu em {DISPLAY_TIMEOUT_S} s. {guidance}") from None
    finally:
        stop_process(process)
    if return_code != 0:
        raise RuntimeError(f"Display X11 {os.environ['DISPLAY']} inacessível. {guidance}")


if __name__ == "__main__":
    sys.exit(0 if display_is_available() else 1)
