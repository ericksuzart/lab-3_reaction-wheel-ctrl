#!/bin/sh
set -e

cd "$WORKSPACE_FOLDER"

sudo udevadm control --reload 2>/dev/null || true

# Atualiza o índice do clangd ao conectar.
./scripts/regenerate_compiledb.sh || echo "Falha ao gerar compile_commands.json."
