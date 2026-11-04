"""Valida prazo de abertura e Ctrl+C com X11 bloqueado e com a GUI aberta."""

import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import time
import unittest


class GuiStartupTests(unittest.TestCase):
    def start_bench(self, environment):
        process = subprocess.Popen([sys.executable, "-m", "pendulum_bench", "--port", "loop://"],
                                   env=environment, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.addCleanup(self.stop_bench, process)
        self.assertTrue(select.select([process.stdout], [], [], 5)[0], "Sem mensagem de inicialização")
        self.assertIn("Inicializando", process.stdout.readline())
        return process

    @staticmethod
    def stop_bench(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=1)
        process.stdout.close()
        process.stderr.close()

    def stalled_display(self):
        # O socket X11 do host está montado como somente leitura no devcontainer.
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.addCleanup(server.close)
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        server.settimeout(5)
        number = server.getsockname()[1] - 6000
        environment = dict(os.environ, DISPLAY=f"127.0.0.1:{number}")
        return server, environment

    def test_missing_display_has_actionable_error(self):
        environment = os.environ.copy()
        environment.pop("DISPLAY", None)
        result = subprocess.run([sys.executable, "-m", "pendulum_bench"], env=environment,
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 1)
        self.assertIn("DISPLAY não definido", result.stderr)

    def test_unresponsive_x11_exits_with_timeout(self):
        server, environment = self.stalled_display()
        process = self.start_bench(environment)
        connection, _ = server.accept()
        self.addCleanup(connection.close)
        output, error = process.communicate(timeout=5)
        self.assertEqual(process.returncode, 1, output)
        self.assertIn("X11 não respondeu em 3 s", error)

    def test_ctrl_c_cancels_native_x11_call_without_waiting_for_timeout(self):
        server, environment = self.stalled_display()
        process = self.start_bench(environment)
        connection, _ = server.accept()
        self.addCleanup(connection.close)
        started = time.monotonic()
        process.send_signal(signal.SIGINT)
        process.communicate(timeout=1)
        self.assertEqual(process.returncode, 0)
        self.assertLess(time.monotonic() - started, 1)

    def test_ctrl_c_closes_visible_gui_and_its_worker(self):
        process = self.start_bench(os.environ.copy())
        self.assertTrue(select.select([process.stdout], [], [], 5)[0], "A janela não iniciou")
        self.assertIn("Interface aberta", process.stdout.readline())
        children_path = Path(f"/proc/{process.pid}/task/{process.pid}/children")
        children = children_path.read_text().split()
        self.assertTrue(children)
        started = time.monotonic()
        process.send_signal(signal.SIGINT)
        process.communicate(timeout=1)
        self.assertEqual(process.returncode, 0)
        self.assertLess(time.monotonic() - started, 1)
        for child in children:
            self.assertFalse(Path(f"/proc/{child}").exists(), "Processo da GUI ficou ativo")


if __name__ == "__main__":
    unittest.main()
