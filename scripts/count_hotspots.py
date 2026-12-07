#!/usr/bin/env python3
"""Conta hotspots do firmware: instruções estáticas, chamadas caras e custo.

Lê o firmware.elf compilado para o ESP32 (pio run -e esp32dev) e o ELF da ROM
do ESP32, conta instruções e chamadas por função com objdump/nm e soma o custo
estático das rotinas de soft-float/libm chamadas. Gera hotspots.json e
hotspots.md ordenados por custo estimado. Não usa hardware.
"""

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys


PROJECT_DIR = Path(__file__).resolve().parents[1]
TOOLCHAIN_DIR = Path.home() / ".platformio" / "packages" / "toolchain-xtensa-esp-elf" / "bin"
NM = TOOLCHAIN_DIR / "xtensa-esp32-elf-nm"
OBJDUMP = TOOLCHAIN_DIR / "xtensa-esp32-elf-objdump"
ROM_ELF = Path.home() / ".platformio" / "packages" / "tool-esp-rom-elfs" / "esp32_rev0_rom.elf"
DEFAULT_ELF = PROJECT_DIR / ".pio" / "build" / "esp32dev" / "firmware.elf"
DEFAULT_RESULTS = PROJECT_DIR / ".cache" / "timing" / "hotspots"

# Funções quentes do firmware: chave do relatório -> trecho do nome desmanglado.
HOT_FUNCTIONS = {
    "low_pass_filter_process": "LowPassFilter::process",
    "low_pass_filter_configure": "LowPassFilter::configure",
    "controller_update": "LqrController::update",
    "controller_estimate_speed": "LqrController::estimate_speed",
    "controller_check_samples": "LqrController::check_samples",
    "controller_update_balance": "LqrController::update_balance",
    "controller_enable": "LqrController::enable",
    "motor_update": "MotorController::update",
    "foc_update": "MotorController::update_foc",
    "foc_update_currents": "MotorController::update_foc_currents",
    "motion_update": "MotorController::update_motion",
    "motor_calibration_update": "MotorCalibration::update",
    "motor_read_currents": "MotorDriver::read_currents",
    "motor_set_voltage": "MotorDriver::set_voltage",
    "motor_record_timing": "MotorController::record_timing",
    "motor_record_bridge": "MotorDriver::record_bridge",
    "motor_check_sample": "MotorController::check_sample",
    "motor_valid_sample_interval": "MotorController::valid_sample_interval",
    "motor_record_currents": "MotorDriver::record_currents",
    "as5600_read_angle": "AS5600_driver::read_angle",
    "as5600_read_analog": "AS5600_driver::read_analog",
    "as5600_read_i2c": "AS5600_driver::read_i2c",
    "as5600_filter_angle": "AS5600_driver::filter_angle",
    "as5600_adjust_angle": "AS5600_driver::adjust_angle",
    "serial_encode_telemetry": "encode_telemetry",
}

# Rotinas caras do caminho quente: soft-float da ROM do ESP32 e libm/newlib que
# fica em .flash.text do próprio firmware. O custo delas entra no custo estimado.
EXPENSIVE_ROM = (
    "__adddf3", "__subdf3", "__muldf3", "__divdf3", "__extendsfdf2",
    "__truncdfsf2", "__floatsidf", "__fixdfsi", "__fixunsdfsi", "__divsf3",
    "__mulsf3", "__addsf3", "__subsf3", "__ltdf2", "__gtdf2", "__ledf2",
    "__gedf2", "__eqdf2", "__unorddf2", "remainder", "fmod", "sqrt", "sqrtf",
    "sinf", "cosf", "tan", "lround",
)
EXPENSIVE_FIRMWARE = (
    "remainder", "fmod", "sqrt", "sqrtf", "sinf", "cosf", "tan", "lround",
    "wrap_angle(double)", "angle_difference(double, double)",
)

INSTRUCTION = re.compile(r"^\s*([0-9a-f]{8}):\s+([0-9a-f]{2,16})\s+(.*)$")
CALL_TARGET = re.compile(r"<([^>]+)>")
ANNOTATED_SYMBOL = re.compile(r"([0-9a-f]{8}) <([^>]+)>")


def run(command):
    """Executa um comando da toolchain e devolve o resultado sem levantar exceção."""
    return subprocess.run([str(item) for item in command], capture_output=True, text=True, check=False)


def symbol_maps(elf):
    """Mapeia nome desmanglado para o símbolo mangled usando o endereço do nm."""
    plain = run([NM, elf]).stdout
    demangled = run([NM, "-C", elf]).stdout
    address_to_mangled = {}
    for line in plain.splitlines():
        parts = line.split()
        if len(parts) >= 3 and re.fullmatch(r"[0-9a-f]+", parts[0]):
            address_to_mangled[int(parts[0], 16)] = parts[2]
    mapping = {}
    for line in demangled.splitlines():
        parts = line.split(None, 2)
        if len(parts) >= 3 and re.fullmatch(r"[0-9a-f]+", parts[0]):
            mangled = address_to_mangled.get(int(parts[0], 16))
            if mangled:
                mapping[parts[2]] = mangled
    return mapping


def resolve(mapping, needle):
    """Escolhe o símbolo desmanglado mais curto que contém o trecho pedido."""
    candidates = [name for name in mapping if needle in name]
    if not candidates:
        return None
    exact = [name for name in candidates if name.startswith(needle) and len(name) > len(needle)
             and name[len(needle)] in "(<"]
    return min(exact or candidates, key=len)


def parse_disassembly(output):
    """Converte a saída de objdump -d em instruções (endereço, bytes e texto).

    Linhas de literais/pools (objdump mostra .literal/.word/.byte ou comentários)
    não são instruções executáveis e ficam de fora da contagem.
    """
    instructions = []
    for line in output.splitlines():
        match = INSTRUCTION.match(line)
        if not match:
            continue
        text = match.group(3).strip()
        if not text or text[0] in ".#":
            continue
        instructions.append({
            "address": int(match.group(1), 16),
            "bytes": len(match.group(2)) // 2,
            "text": text,
        })
    return instructions


def disassemble(elf, symbol):
    """Desmonta uma função do ELF e devolve as instruções executáveis."""
    return parse_disassembly(run([OBJDUMP, "-d", f"--disassemble={symbol}", elf]).stdout)


def call_target(instruction):
    """Alvo anotado de uma chamada direta, se o objdump anotar o símbolo."""
    match = CALL_TARGET.search(instruction["text"])
    return match.group(1) if match else None


def annotation_symbol(text):
    """Símbolo carregado por um l32r (pode ser uma rotina chamada por registro)."""
    match = ANNOTATED_SYMBOL.search(text)
    return match.group(2) if match else None


def summarize(instructions):
    """Conta instruções, bytes e chamadas de uma função.

    Chamadas diretas usam o símbolo anotado pelo objdump; chamadas por registro
    (callx) usam o símbolo literal carregado pelo l32r anterior.
    """
    calls = {}
    register_symbols = {}
    for instruction in instructions:
        mnemonic = instruction["text"].split()[0]
        operands = instruction["text"][len(mnemonic):]
        if mnemonic == "l32r":
            register = operands.split(",")[0].strip()
            register_symbols[register] = annotation_symbol(instruction["text"])
            continue
        if not mnemonic.startswith("call"):
            continue
        target = call_target(instruction)
        if target:
            calls[target] = calls.get(target, 0) + 1
        elif mnemonic.startswith("callx"):
            register = operands.strip().split(",")[0].strip()
            target = register_symbols.get(register) or f"indireto({register})"
            calls[target] = calls.get(target, 0) + 1
    return {
        "static_instructions": len(instructions),
        "bytes": sum(instruction["bytes"] for instruction in instructions),
        "calls": calls,
    }


def normalize_target(target):
    """Remove o deslocamento do alvo anotado (ex.: foo+0x4 vira foo)."""
    return target.split("+")[0].strip()


def expensive_routine_costs(elf, firmware_map):
    """Custo estático de cada rotina cara, pela ROM e pela libm do firmware."""
    costs = {}
    rom_map = symbol_maps(ROM_ELF)
    for name in EXPENSIVE_ROM:
        mangled = rom_map.get(name)
        if mangled is None:
            continue
        instructions = disassemble(ROM_ELF, mangled)
        if instructions:
            costs[name] = {"source": "rom", "static_instructions": len(instructions)}
    for needle in EXPENSIVE_FIRMWARE:
        demangled = resolve(firmware_map, needle)
        if demangled is None:
            continue
        mangled = firmware_map[demangled]
        instructions = disassemble(elf, mangled)
        if instructions:
            costs[mangled] = {"source": "firmware", "static_instructions": len(instructions)}
    return costs


def hotspot_row(elf, firmware_map, key, needle, routine_costs):
    """Uma linha do relatório: contagem estática e custo das chamadas caras."""
    demangled = resolve(firmware_map, needle)
    if demangled is None:
        return {"key": key, "symbol": needle, "error": f"símbolo não encontrado: {needle}"}
    mangled = firmware_map[demangled]
    instructions = disassemble(elf, mangled)
    if not instructions:
        return {"key": key, "symbol": demangled, "error": "objdump não retornou instruções"}
    summary = summarize(instructions)
    expensive_calls = {}
    estimated_cost = summary["static_instructions"]
    for target, count in summary["calls"].items():
        routine = normalize_target(target)
        routine_cost = routine_costs.get(routine)
        if routine_cost is None:
            continue
        expensive_calls[routine] = expensive_calls.get(routine, 0) + count
        estimated_cost += count * routine_cost["static_instructions"]
    return {
        "key": key,
        "symbol": demangled,
        "mangled": mangled,
        "address": f"0x{instructions[0]['address']:08x}",
        "static_instructions": summary["static_instructions"],
        "bytes": summary["bytes"],
        "calls": summary["calls"],
        "expensive_calls": expensive_calls,
        "estimated_cost": estimated_cost,
    }


def build_report(elf, symbols):
    """Mede as funções pedidas e ordena por custo estimado (maior primeiro)."""
    firmware_map = symbol_maps(elf)
    routine_costs = expensive_routine_costs(elf, firmware_map)
    rows = [hotspot_row(elf, firmware_map, key, needle, routine_costs)
            for key, needle in symbols.items()]
    hotspots = sorted((row for row in rows if "error" not in row),
                      key=lambda row: (-row["estimated_cost"], row["key"]))
    missing = [row for row in rows if "error" in row]
    return {"routine_costs": dict(sorted(routine_costs.items())),
            "hotspots": hotspots,
            "missing": missing}


def merge_symbols(extra_symbols):
    """Junta as funções padrão com os --symbols no formato chave=substring."""
    symbols = dict(HOT_FUNCTIONS)
    for item in extra_symbols:
        key, separator, needle = item.partition("=")
        key, needle = key.strip(), needle.strip()
        if not separator or not key or not needle:
            raise ValueError(f"--symbols espera chave=substring; recebido: {item}")
        symbols[key] = needle
    return symbols


def format_calls(expensive_calls):
    """Lista compacta das chamadas caras para a tabela do markdown."""
    if not expensive_calls:
        return "—"
    return ", ".join(f"{name}×{count}" for name, count in sorted(expensive_calls.items()))


def render_markdown(report, elf, top):
    """Relatório markdown com a tabela ordenada por custo estimado."""
    lines = [
        "# Hotspots do firmware (estimativa estática)",
        "",
        f"Firmware: `{elf}`  ",
        f"ROM: `{ROM_ELF}`  ",
        f"Top {top} por custo estimado, de {len(report['hotspots'])} funções medidas.",
        "",
        "Custo estimado = instruções estáticas + Σ (chamadas caras × instruções da rotina).",
        "",
        "| Função | Instruções | Chamadas caras | Bytes | Custo estimado |",
        "| --- | ---: | --- | ---: | ---: |",
    ]
    for row in report["hotspots"][:top]:
        lines.append(f"| `{row['symbol']}` | {row['static_instructions']} | "
                     f"{format_calls(row['expensive_calls'])} | {row['bytes']} | {row['estimated_cost']} |")
    if report["missing"]:
        lines += ["", "## Símbolos não encontrados", ""]
        lines += [f"- `{row['key']}`: {row['error']}" for row in report["missing"]]
    if report["routine_costs"]:
        lines += ["", "## Rotinas caras usadas no custo", "",
                  "| Rotina | Origem | Instruções |", "| --- | --- | ---: |"]
        for name, cost in report["routine_costs"].items():
            lines.append(f"| `{name}` | {cost['source']} | {cost['static_instructions']} |")
    lines.append("")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--elf", type=Path, default=DEFAULT_ELF,
                        help="ELF do firmware (padrão: .pio/build/esp32dev/firmware.elf)")
    parser.add_argument("--results", type=Path, default=DEFAULT_RESULTS,
                        help="Diretório de saída (padrão: .cache/timing/hotspots)")
    parser.add_argument("--top", type=int, default=20, help="Funções na tabela (padrão: 20)")
    parser.add_argument("--symbols", action="append", default=[], metavar="CHAVE=SUBSTRING",
                        help="Função extra a medir; pode repetir")
    args = parser.parse_args(argv)
    if args.top < 1:
        parser.error("--top deve ser positivo")
    try:
        symbols = merge_symbols(args.symbols)
    except ValueError as error:
        parser.error(str(error))
    if not args.elf.is_file():
        print(f"ELF do firmware não encontrado: {args.elf}\n"
              "Compile antes de medir os hotspots: pio run -e esp32dev", file=sys.stderr)
        return 1
    missing_tools = [tool.name for tool in (NM, OBJDUMP) if not tool.is_file()]
    if missing_tools:
        print(f"Toolchain Xtensa ausente em {TOOLCHAIN_DIR}: {', '.join(missing_tools)}. "
              "Rode dentro do devcontainer.", file=sys.stderr)
        return 1
    if not ROM_ELF.is_file():
        print(f"ELF da ROM não encontrado: {ROM_ELF}; custos de soft-float da ROM omitidos.",
              file=sys.stderr)
    report = build_report(args.elf, symbols)
    args.results.mkdir(parents=True, exist_ok=True)
    output = {"elf": str(args.elf), "rom": str(ROM_ELF), "top": args.top, **report}
    (args.results / "hotspots.json").write_text(
        json.dumps(output, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    (args.results / "hotspots.md").write_text(render_markdown(report, args.elf, args.top), encoding="utf-8")
    print(f"Hotspots (top {args.top}): {args.results / 'hotspots.md'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
