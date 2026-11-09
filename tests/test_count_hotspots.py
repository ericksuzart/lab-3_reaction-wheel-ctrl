"""Valida a contagem de hotspots com saída falsa de objdump/nin (sem toolchain)."""

import contextlib
import io
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

from scripts.count_hotspots import (
    ROM_ELF,
    build_report,
    call_target,
    main,
    merge_symbols,
    normalize_target,
    parse_disassembly,
    render_markdown,
    summarize,
)


FAKE_ELF = Path("/fake/firmware.elf")

FIRMWARE_NM = "400d2000 T _Z9hot_fastv\n400d3000 T _Z8hot_slowv"
FIRMWARE_NM_DEMANGLED = "400d2000 T hot_fast()\n400d3000 T hot_slow()"
ROM_NM = "3ff90000 T __divdf3"

FIRMWARE_DISASSEMBLY = {
    "_Z9hot_fastv": "\n".join((
        "400d2000 <_Z9hot_fastv>:",
        "400d2000: 004136      entry a1, 32",
        "400d2003: 00a022      movi a2, 0",
        "400d2006: 0000c5      call8 3ff90000 <__divdf3>",
        "400d2009: f00d        retw.n",
        "400d200c: 0008        ret.n",
        "",
    )),
    "_Z8hot_slowv": "\n".join((
        "400d3000 <_Z8hot_slowv>:",
        "400d3000: 004136      entry a1, 32",
        "400d3003: 0a1df0      l32r a15, 400d1000 <__divdf3>",
        "400d3006: 0000c5      call8 3ff90000 <__divdf3>",
        "400d3009: 0000c5      call8 3ff90004 <__divdf3+0x4>",
        "400d300c: 0000c5      call8 3ff90008 <__divdf3>",
        "400d300f: f00d        callx8 a15",
        "400d3012: 0008        ret.n",
        "400d3015: 3f8c0000    .literal 0x3f8c0000",
        "",
    )),
}

ROM_DISASSEMBLY = {
    "__divdf3": "\n".join((
        "3ff90000 <__divdf3>:",
        "3ff90000: 004136      entry a1, 32",
        "3ff90003: 00a022      movi a2, 0",
        "3ff90006: f00d        retw.n",
        "3ff90009: 0008        ret.n",
        "",
    )),
}


def fake_toolchain(command):
    """Responde nm e objdump com as fixtures, sem executar nenhuma ferramenta real."""
    parts = [str(item) for item in command]
    program = Path(parts[0]).name
    elf = Path(parts[-1])
    if program == "xtensa-esp32-elf-nm":
        demangled = "-C" in parts
        if elf == ROM_ELF:
            return SimpleNamespace(stdout=ROM_NM)
        return SimpleNamespace(stdout=FIRMWARE_NM_DEMANGLED if demangled else FIRMWARE_NM)
    symbol = parts[2].partition("=")[2]
    table = ROM_DISASSEMBLY if elf == ROM_ELF else FIRMWARE_DISASSEMBLY
    return SimpleNamespace(stdout=table[symbol])


class HotspotCountingTests(unittest.TestCase):
    def test_disassembly_parser_skips_literals_and_sums_bytes(self):
        instructions = parse_disassembly(FIRMWARE_DISASSEMBLY["_Z8hot_slowv"])
        self.assertEqual(len(instructions), 7)
        self.assertEqual(sum(instruction["bytes"] for instruction in instructions), 19)
        self.assertNotIn(".literal", " ".join(instruction["text"] for instruction in instructions))

    def test_summary_counts_direct_and_register_calls(self):
        summary = summarize(parse_disassembly(FIRMWARE_DISASSEMBLY["_Z8hot_slowv"]))
        self.assertEqual(summary["static_instructions"], 7)
        self.assertEqual(summary["bytes"], 19)
        # O resumo preserva o alvo como o objdump anota; o relatório normaliza +0x4.
        self.assertEqual(summary["calls"], {"__divdf3": 3, "__divdf3+0x4": 1})

    def test_call_target_and_offset_normalization(self):
        self.assertEqual(call_target({"text": "call8 3ff90004 <__divdf3+0x4>"}), "__divdf3+0x4")
        self.assertIsNone(call_target({"text": "callx8 a15"}))
        self.assertEqual(normalize_target("__divdf3+0x4"), "__divdf3")


class HotspotReportTests(unittest.TestCase):
    def build(self, symbols):
        with patch("scripts.count_hotspots.run", side_effect=fake_toolchain):
            return build_report(FAKE_ELF, symbols)

    def test_report_orders_by_estimated_cost_and_prices_expensive_calls(self):
        report = self.build({"fast": "hot_fast", "slow": "hot_slow"})
        self.assertEqual([row["key"] for row in report["hotspots"]], ["slow", "fast"])
        slow, fast = report["hotspots"]
        self.assertEqual(slow["static_instructions"], 7)
        self.assertEqual(slow["bytes"], 19)
        self.assertEqual(slow["expensive_calls"], {"__divdf3": 4})
        self.assertEqual(slow["estimated_cost"], 7 + 4 * 4)
        self.assertEqual(fast["static_instructions"], 5)
        self.assertEqual(fast["estimated_cost"], 5 + 4)
        self.assertEqual(report["routine_costs"]["__divdf3"], {"source": "rom", "static_instructions": 4})
        self.assertEqual(report["missing"], [])

    def test_missing_symbol_is_reported_and_not_ranked(self):
        report = self.build({"fast": "hot_fast", "ghost": "hot_ghost"})
        self.assertEqual([row["key"] for row in report["hotspots"]], ["fast"])
        self.assertEqual(len(report["missing"]), 1)
        self.assertIn("não encontrado", report["missing"][0]["error"])

    def test_markdown_has_columns_and_respects_cost_order(self):
        report = self.build({"fast": "hot_fast", "slow": "hot_slow"})
        text = render_markdown(report, FAKE_ELF, top=5)
        self.assertIn("| Função | Instruções | Chamadas caras | Bytes | Custo estimado |", text)
        self.assertLess(text.index("hot_slow()"), text.index("hot_fast()"))
        self.assertIn("__divdf3×4", text)
        limited = render_markdown(report, FAKE_ELF, top=1)
        self.assertIn("hot_slow()", limited)
        self.assertNotIn("hot_fast()", limited)


class HotspotCliTests(unittest.TestCase):
    def test_missing_elf_explains_how_to_build(self):
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "firmware.elf"
            stderr = io.StringIO()
            with contextlib.redirect_stderr(stderr):
                code = main(["--elf", str(missing)])
        self.assertEqual(code, 1)
        self.assertIn("não encontrado", stderr.getvalue())
        self.assertIn("pio run -e esp32dev", stderr.getvalue())

    def test_extra_symbols_are_merged_with_the_default_set(self):
        symbols = merge_symbols(["extra=MinhaFuncao", "low_pass_filter_process=OutroFiltro"])
        self.assertEqual(symbols["extra"], "MinhaFuncao")
        self.assertEqual(symbols["low_pass_filter_process"], "OutroFiltro")
        self.assertIn("controller_update", symbols)

    def test_malformed_extra_symbol_is_rejected(self):
        with self.assertRaises(ValueError):
            merge_symbols(["sem_sinal"])


if __name__ == "__main__":
    unittest.main()
