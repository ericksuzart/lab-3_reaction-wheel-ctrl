"""Verifica conflitos entre pinos da placa e ligações do projeto.

Pinout da placa: components/mks_dual_foc_v32/Kconfig.projbuild
Ligações do projeto: src/Kconfig.projbuild
"""

import re
import sys

BOARD_KCONFIG = "components/mks_dual_foc_v32/Kconfig.projbuild"
PROJECT_KCONFIG = "src/Kconfig.projbuild"

STRAPPING = (0, 2, 5, 12, 15)
FLASH = range(6, 12)
INPUT_ONLY = range(34, 40)

# Nets dos conectores disponíveis para ligações do projeto.
REUSABLE = {"I_0_GPIO", "I_1_GPIO", "TXD_GPIO", "RXD_GPIO", "SDA_0_GPIO", "SCL_0_GPIO", "SDA_1_GPIO", "SCL_1_GPIO"}


def pins_from_kconfig(path):
    text = open(path, encoding="utf-8").read()
    vals = {}
    for name, val in re.findall(r"config (\w+_GPIO)\b[\s\S]*?default (\d+)\b", text):
        vals.setdefault(name, int(val))
    return vals


def duplicates(pins):
    by_num = {}
    for name, num in pins.items():
        by_num.setdefault(num, []).append(name)
    return {num: names for num, names in by_num.items() if len(names) > 1}


board = pins_from_kconfig(BOARD_KCONFIG)
project = pins_from_kconfig(PROJECT_KCONFIG)
print("board pins:", len(board), "| project pins:", len(project))

errors = []
for scope, pins in (("board", board), ("project", project)):
    for num, names in sorted(duplicates(pins).items()):
        errors.append(f"{scope}: GPIO {num} used by {', '.join(names)}")

board_by_num = {}
for name, num in board.items():
    board_by_num.setdefault(num, []).append(name)

for name, num in sorted(project.items()):
    print(f"project pin: {name} = {num}")
    if num in FLASH:
        errors.append(f"project: {name} = {num} is a flash pin")
    if num in INPUT_ONLY:
        errors.append(f"project: {name} = {num} is input-only")
    taken = [n for n in board_by_num.get(num, []) if n not in REUSABLE]
    if taken:
        errors.append(f"project: {name} = {num} collides with board {', '.join(taken)}")
    reused = [n for n in board_by_num.get(num, []) if n in REUSABLE]
    if reused:
        print(f"note: {name} = {num} reuses board net {', '.join(reused)}")
    if num in STRAPPING:
        print(f"note: {name} = {num} is a strapping pin")

if errors:
    print("CONFLICTS:")
    for e in errors:
        print(" ", e)
    sys.exit(1)
print("conflicts: none")
