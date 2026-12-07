#!/usr/bin/env python3
"""Verifica a sintaxe ou gera SVG/PNG com PlantUML."""
import argparse
from pathlib import Path
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

PROJECT_DIR = Path(__file__).resolve().parents[1]
DIAGRAM_DIR = PROJECT_DIR / "docs" / "architecture" / "diagrams"
PREVIEW_DIR = PROJECT_DIR / "docs" / "architecture" / "rendered"
# O PlantUML 1.2020.02 não emite fundo no SVG, só no PNG. Sem ele o texto preto
# fica ilegível no tema escuro; o retângulo vale em qualquer visualizador.
SVG_BACKGROUND = "#FFFFFF"
SVG_OPEN = re.compile(r"<svg\b[^>]*>")
SVG_CANVAS = re.compile(r'\bviewBox="0 0 (\d+(?:\.\d+)?) (\d+(?:\.\d+)?)"')


def embed_background(svg_path):
    """Pinta o fundo do SVG e normaliza as quebras de linha do arquivo."""
    text = svg_path.read_text(encoding="utf-8")
    opening = SVG_OPEN.search(text)
    canvas = SVG_CANVAS.search(opening.group(0)) if opening else None
    if canvas is None:
        sys.exit(f"SVG sem tamanho de tela: {svg_path}")
    if 'id="svg_background"' in text:
        return
    width, height = canvas.groups()
    rect = (f'<rect id="svg_background" width="{width}" height="{height}" '
            f'fill="{SVG_BACKGROUND}"/>')
    svg_path.write_text(text[:opening.end()] + rect + text[opening.end():], encoding="utf-8")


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
            # O PlantUML inclui CRLF nos comentários com o fonte do diagrama;
            # a regravação em embed_background() normaliza as quebras.
            embed_background(rendered)
            if ET.parse(rendered).getroot().tag != "{http://www.w3.org/2000/svg}svg":
                sys.exit(f"SVG inválido: {rendered}")
    print(f"Diagramas {args.format.upper()}: {PREVIEW_DIR}")


if __name__ == "__main__":
    main()
