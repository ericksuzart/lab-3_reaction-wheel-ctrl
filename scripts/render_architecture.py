#!/usr/bin/env python3
"""Verifica a sintaxe ou gera SVG/PNG com PlantUML."""
import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

PROJECT_DIR = Path(__file__).resolve().parents[1]
DIAGRAM_DIR = PROJECT_DIR / "docs" / "architecture" / "diagrams"
PREVIEW_DIR = PROJECT_DIR / "docs" / "architecture" / "rendered"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verificar a sintaxe sem gerar imagens")
    parser.add_argument("--format", choices=("svg", "png"), default="svg")
    args = parser.parse_args()
    for executable in ("java", "dot", "plantuml"):
        if not shutil.which(executable):
            sys.exit(f"Ferramenta ausente: {executable}. Reabra este projeto no devcontainer.")
    diagrams = sorted(DIAGRAM_DIR.glob("*.puml"))
    if not diagrams:
        sys.exit("Nenhum diagrama PlantUML encontrado.")
    # O PlantUML 1.2020.02 do Debian gera PNGs ao combinar -failfast2
    # com -checkonly. -failfast verifica apenas a sintaxe e mantém os fontes limpos.
    common = ["plantuml", "-charset", "UTF-8", "-failfast"]
    subprocess.run(common + ["-checkonly"] + [str(p) for p in diagrams], check=True)
    if args.check:
        print("Sintaxe PlantUML válida.")
        return
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    # Remove primeiro as saídas selecionadas para não confundir imagens antigas com sucesso.
    for diagram in diagrams:
        (PREVIEW_DIR / f"{diagram.stem}.{args.format}").unlink(missing_ok=True)
    subprocess.run(common + [f"-t{args.format}", "-o", str(PREVIEW_DIR)]
                   + [str(p) for p in diagrams], check=True)
    for diagram in diagrams:
        rendered = PREVIEW_DIR / f"{diagram.stem}.{args.format}"
        if not rendered.is_file() or rendered.stat().st_size == 0:
            sys.exit(f"Saída ausente: {rendered}")
        if args.format == "svg":
            # O PlantUML inclui CRLF nos comentários com o fonte do diagrama.
            rendered.write_text(rendered.read_text(encoding="utf-8"), encoding="utf-8")
            if ET.parse(rendered).getroot().tag != "{http://www.w3.org/2000/svg}svg":
                sys.exit(f"SVG inválido: {rendered}")
    print(f"Diagramas {args.format.upper()}: {PREVIEW_DIR}")


if __name__ == "__main__":
    main()
