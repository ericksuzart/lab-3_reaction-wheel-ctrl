"""Espelha o tema claro/escuro do GNOME em .cache/system_theme.json.

Roda no host (fora do container), onde gsettings/dconf enxergam a sessão do
usuário. O GUI, dentro do container, lê o arquivo pelo workspace compartilhado e
troca a paleta sozinho. Com o arquivo ausente ou vencido, o GUI usa as fontes
locais e cai no escuro.
"""

import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / ".cache" / "system_theme.json"


def gsettings(key):
    try:
        result = subprocess.run(
            ["gsettings", "get", "org.gnome.desktop.interface", key],
            capture_output=True, text=True, timeout=2.0, check=False)
    except (OSError, subprocess.SubprocessError):
        return ""
    return result.stdout.strip().replace("'", "")


def main():
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    while True:
        scheme = gsettings("color-scheme")
        gtk_theme = gsettings("gtk-theme")
        dark = scheme == "prefer-dark" or "dark" in gtk_theme.lower()
        payload = {
            "theme": "dark" if dark else "light",
            "color-scheme": scheme,
            "gtk-theme": gtk_theme,
            "updated": time.time(),
        }
        temporary = OUTPUT.with_suffix(".tmp")
        try:
            temporary.write_text(json.dumps(payload), encoding="utf-8")
            os.replace(temporary, OUTPUT)
        except OSError:
            pass
        time.sleep(1.0)


if __name__ == "__main__":
    main()
