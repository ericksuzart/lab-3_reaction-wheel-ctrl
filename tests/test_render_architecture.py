"""Valida o fundo embutido e a coerência do diagrama de arquitetura."""

import re
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from scripts.render_architecture import embed_background


SVG = (
    '<?xml version="1.0" encoding="UTF-8" standalone="no"?>'
    '<svg xmlns="http://www.w3.org/2000/svg" height="120px" '
    'preserveAspectRatio="none" style="width:200px;height:120px;" '
    'viewBox="0 0 200 120" width="200px" zoomAndPan="magnify">'
    '<defs/><g><text fill="#000000" x="10" y="20">Classe</text></g></svg>'
)

SVG_NAMESPACE = "{http://www.w3.org/2000/svg}"

PROJECT_DIR = Path(__file__).resolve().parents[1]
FIRMWARE_DIAGRAM = PROJECT_DIR / "docs" / "architecture" / "diagrams" / "firmware.puml"
FIRMWARE_HEADERS = tuple((PROJECT_DIR / "src").rglob("*.h")) + tuple(
    (PROJECT_DIR / "include").rglob("*.h")
)

# Só a declaração de classe cria uma caixa no PlantUML; citar o tipo em um
# atributo não basta. As relações usadas no diagrama estão listadas para que a
# checagem não dependa de uma sintaxe que o arquivo não usa.
CLASS_DECLARATION = re.compile(r"^\s*class\s+(\w+)")
CLASS_RELATION = re.compile(r"^\s*(\w+)\s+(?:\*--|-->|<-->|\.\.>|<--)\s+(\w+)")
CLASS_IN_HEADER = re.compile(r"^\s*class\s+(\w+)\s*(?::|\{|;|$)", re.MULTILINE)


def diagram_classes_and_relations():
    """Separa as classes declaradas das que aparecem em alguma relação."""
    declared = set()
    related = set()
    inside_class = False
    for line in FIRMWARE_DIAGRAM.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("'"):
            continue
        declaration = CLASS_DECLARATION.match(line)
        if declaration:
            declared.add(declaration.group(1))
            inside_class = True
            continue
        if inside_class:
            if stripped == "}":
                inside_class = False
            continue
        relation = CLASS_RELATION.match(line)
        if relation:
            related.update(relation.groups())
    return declared, related


class DiagramCoherenceTest(unittest.TestCase):
    """O diagrama precisa declarar as classes e todas precisam estar ligadas."""

    def test_every_declared_class_has_a_relationship(self):
        declared, related = diagram_classes_and_relations()

        self.assertEqual(sorted(declared - related), [])

    def test_declares_every_firmware_class(self):
        declared, _ = diagram_classes_and_relations()
        firmware = set()
        for header in FIRMWARE_HEADERS:
            firmware.update(CLASS_IN_HEADER.findall(header.read_text(encoding="utf-8")))

        self.assertEqual(sorted(firmware - declared), [])


class EmbedBackgroundTest(unittest.TestCase):
    """O PlantUML não pinta o fundo do SVG; o texto preto sumiria no tema escuro."""

    def embed(self, content):
        """Grava o SVG em um diretório temporário e aplica embed_background()."""
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "firmware.svg"
        path.write_bytes(content.encode("utf-8"))
        embed_background(path)
        return path

    def test_paints_the_whole_canvas_before_any_content(self):
        root = ET.parse(self.embed(SVG)).getroot()

        self.assertEqual([child.tag for child in root],
                         [f"{SVG_NAMESPACE}rect", f"{SVG_NAMESPACE}defs",
                          f"{SVG_NAMESPACE}g"])
        rect = root[0]
        self.assertEqual(rect.get("id"), "svg_background")
        self.assertEqual(rect.get("width"), "200")
        self.assertEqual(rect.get("height"), "120")
        self.assertEqual(rect.get("fill"), "#FFFFFF")

    def test_keeps_the_diagram_after_the_background(self):
        root = ET.parse(self.embed(SVG)).getroot()

        self.assertEqual(root[-1][0].text, "Classe")
        self.assertEqual(root[-1][0].get("fill"), "#000000")

    def test_does_not_duplicate_the_background(self):
        path = self.embed(SVG)
        embed_background(path)

        self.assertEqual(path.read_text(encoding="utf-8").count('id="svg_background"'), 1)

    def test_normalizes_line_breaks(self):
        path = self.embed(SVG.replace("<defs/>", "<defs/><!--MD5=x-->\r\n"))

        self.assertNotIn(b"\r", path.read_bytes())
