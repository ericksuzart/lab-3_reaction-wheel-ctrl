#!/bin/sh
# Gera compile_commands.json com a toolchain Xtensa no PATH do clangd.
set -e

cd "$(dirname "$0")/.."

export PATH="$HOME/.platformio/penv/bin:$HOME/.platformio/packages/toolchain-xtensa-esp-elf/bin:$PATH"

echo "==> Gerando compile_commands.json via PlatformIO..."
pio run -t compiledb

echo "==> Pronto. compile_commands.json está atualizado."
