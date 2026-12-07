"""Verifica a configuração do clangd e a ausência de erros falsos em std::atomic."""

import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import unittest


PROJECT_ROOT = Path(__file__).resolve().parents[1]


class ClangdConfigTests(unittest.TestCase):
    def test_clangd_file_defines_xtensa_and_does_not_suppress_missing_headers(self):
        text = (PROJECT_ROOT / ".clangd").read_text(encoding="utf-8")
        self.assertIn('"-D__XTENSA__"', text)
        self.assertIn('"-D__xtensa__"', text)
        self.assertIn('"-D__XTENSA_EL__"', text)
        self.assertNotIn("pp_file_not_found", text)
        self.assertNotIn("bad_member_call", text)

    def test_compiledb_and_clangd_resolve_std_atomic_without_toolchain_in_path(self):
        cdb_path = PROJECT_ROOT / "compile_commands.json"
        clangd = shutil.which("clangd")
        if not cdb_path.is_file() or clangd is None:
            self.skipTest("clangd ou compile_commands.json indisponível neste ambiente")

        entries = {
            entry["file"]: entry for entry in json.loads(cdb_path.read_text(encoding="utf-8"))
        }
        sources = (
            "src/main.cpp",
            "src/control/control_loop.cpp",
            "src/encoders/encoder_acquisition.cpp",
        )
        for source in sources:
            self.assertIn(source, entries)
            tokens = shlex.split(entries[source]["command"])
            self.assertTrue(
                os.path.isabs(tokens[0]),
                f"Compilador deve usar caminho absoluto no CDB: {tokens[0]}",
            )
            self.assertIn("-isystem", tokens)

        # Reproduz o ambiente do VS Code quando a toolchain Xtensa não está no PATH.
        env = dict(os.environ)
        env["PATH"] = "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
        for rel_path in (*sources, "src/telemetry/bench_link.h"):
            result = subprocess.run(
                [
                    clangd,
                    "--clang-tidy",
                    "--completion-style=detailed",
                    "--header-insertion=never",
                    "--all-scopes-completion",
                    "--query-driver=**/.platformio/packages/toolchain-xtensa-esp-elf/bin/*",
                    f"--check={rel_path}",
                ],
                cwd=PROJECT_ROOT,
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                check=False,
            )
            diagnostics = [
                line
                for line in result.stdout.splitlines()
                if (line.startswith("E[") or line.startswith("W["))
                and "tweak:" not in line
                and 'invalid target "xtensa-esp-elf"' not in line
            ]
            self.assertEqual(
                diagnostics,
                [],
                f"Diagnósticos inesperados do clangd em {rel_path}:\n" + "\n".join(diagnostics),
            )


if __name__ == "__main__":
    unittest.main()
