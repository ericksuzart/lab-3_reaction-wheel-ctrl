#!/bin/sh
set -e

# O bind-mount de ~/.ssh exige o diretório no host.
mkdir -p "$HOME/.ssh"

# Autoriza o acesso ao X11 do host antes de iniciar o container.
if [ -n "${DISPLAY:-}" ]; then
    xhost +local:docker
fi
