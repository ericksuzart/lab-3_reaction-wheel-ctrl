#!/bin/sh
# Gera compile_commands.json com caminhos absolutos da toolchain Xtensa para o clangd.
set -e

cd "$(dirname "$0")/.."

TOOLCHAIN_BIN="$HOME/.platformio/packages/toolchain-xtensa-esp-elf/bin"
export PATH="$HOME/.platformio/penv/bin:$TOOLCHAIN_BIN:$PATH"

echo "==> Gerando compile_commands.json via PlatformIO..."
pio run -t compiledb

echo "==> Resolvendo caminhos e includes de sistema da toolchain em compile_commands.json..."
python3 - <<'PY'
import json
import os
import shlex
import shutil
import subprocess
from pathlib import Path

cdb_path = Path("compile_commands.json")
entries = json.loads(cdb_path.read_text(encoding="utf-8"))
resolved = {}
sys_includes_cache = {}
changed = False


def extract_system_includes(compiler_path, is_cpp):
    key = (compiler_path, is_cpp)
    if key in sys_includes_cache:
        return sys_includes_cache[key]
    lang = "c++" if is_cpp else "c"
    result = subprocess.run(
        [compiler_path, "-E", "-Wp,-v", "-x", lang, "/dev/null"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
        check=True,
    )
    includes = []
    in_block = False
    for line in result.stderr.splitlines():
        if line.strip() == "#include <...> search starts here:":
            in_block = True
            continue
        if line.strip() == "End of search list.":
            break
        if in_block:
            inc = os.path.normpath(line.strip())
            if os.path.isdir(inc):
                includes.append(inc)
    sys_includes_cache[key] = includes
    return includes


for entry in entries:
    command = entry.get("command")
    if not command:
        continue
    tokens = shlex.split(command)
    if not tokens:
        continue
    entry_changed = False
    compiler = tokens[0]
    full_path = compiler
    if "/" not in compiler:
        full_path = resolved.get(compiler)
        if full_path is None:
            full_path = shutil.which(compiler) or compiler
            resolved[compiler] = full_path
        if full_path != compiler:
            tokens[0] = full_path
            entry_changed = True

    base = os.path.basename(full_path)
    is_cpp = base.endswith(("g++", "c++"))
    if os.path.isfile(full_path) and "xtensa-" in base:
        includes = extract_system_includes(full_path, is_cpp)
        existing = set()
        for idx, tok in enumerate(tokens[:-1]):
            if tok == "-isystem":
                existing.add(tokens[idx + 1])
        extra = []
        for inc in includes:
            if inc not in existing:
                extra.extend(["-isystem", inc])
        if extra:
            # Insere antes do arquivo fonte (último argumento) para preservar a
            # ordem de busca e manter os -isystem também ao transferir comandos
            # para headers (.h) no clangd.
            tokens = tokens[:-1] + extra + tokens[-1:]
            entry_changed = True

    if entry_changed:
        entry["command"] = shlex.join(tokens)
        changed = True

if changed:
    cdb_path.write_text(json.dumps(entries, indent=4) + "\n", encoding="utf-8")
PY

echo "==> Pronto. compile_commands.json está atualizado."
