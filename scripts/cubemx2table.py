#!/usr/bin/env python3
"""CubeMX MCU database -> scripts/stm32-mcus.csv, the table ioc2cross.py reads.

Usage: cubemx2table.py <CubeMX>/db/mcu > scripts/stm32-mcus.csv

One row per part key: family + line + flash-size letter + any suffix after the
temperature letter (STM32F411RETx -> F411E, STM32G491RETxZ -> G491EZ), the part
number characters that decide core, flash and RAM. The RAM is the largest piece
without a hole (RAM below), as the linker script has one region. Exits if a key would map to
two different rows. STM32MP (Cortex-A) and parts without flash are skipped.
"""

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

NS = "{http://mcd.rou.st.com/modules.php?name=mcu}"
# Dual-core parts link the main core first.
CORES = {"Cortex-M7": "cortex-m7", "Cortex-M55": "cortex-m55", "Cortex-M33": "cortex-m33",
         "Cortex-M4": "cortex-m4", "Cortex-M3": "cortex-m3", "Cortex-M0+": "cortex-m0plus",
         "Cortex-M0": "cortex-m0"}
# STM32 <family><line> <pins> <flash> <package> <temperature>
NAME = re.compile(r"STM32(WBA|WB|WL|GB|[A-Z]\d)([0-9A-Z]{2})([A-Z])([A-Z0-9])([A-Z])")

# The largest piece of RAM where CubeMX's figure is something else: the sum of
# separate RAMs, F72x to F77x without the DTCM in front, or just wrong (H742,
# G41x, G491, G4A1). By start of the key, first match wins. From ST's headers,
# manuals and linker scripts. H7: AXI SRAM, which every DMA but BDMA reaches (DTCM: MDMA only).
# shortcut: not checked: N6 (runs from RAM), WLE with 64 or 128 KB flash.
SRAM = 0x20000000
AXI = 0x24000000
RAM = {
    "F72": (SRAM, 256), "F73": (SRAM, 256), "F76": (SRAM, 512), "F77": (SRAM, 512),
    "G411C": (SRAM, 112), "G414": (SRAM, 40), "G491": (SRAM, 112), "G4A1": (SRAM, 112),
    "H72": (AXI, 320), "H73": (AXI, 320), "H742": (AXI, 384), "H74": (AXI, 512),
    "H75": (AXI, 512), "H7A": (AXI, 1024), "H7B": (AXI, 1024), "H7R": (AXI, 456),
    "H7S": (AXI, 456),
    "L47": (SRAM, 96), "L48": (SRAM, 96),
    "U535": (SRAM, 256), "U545": (SRAM, 256), "U575": (SRAM, 768), "U585": (SRAM, 768),
    "U59": (SRAM, 2496), "U5A": (SRAM, 2496), "U5F": (SRAM, 3008), "U5G": (SRAM, 3008),
    "WB1": (SRAM, 12), "WB3": (SRAM, 32), "WB50": (SRAM, 64), "WB55C": (SRAM, 64),
    "WBA50": (0x20010000, 48),
}


def expand(ref: str) -> list[str]:
    """STM32F411R(C-E)Tx -> [STM32F411RCTx, STM32F411RETx]."""
    m = re.search(r"\(([^)]*)\)", ref)
    if not m:
        return [ref]
    return [ref[: m.start()] + v + ref[m.end():] for v in m.group(1).split("-")]


def key(part: str) -> str | None:
    m = NAME.match(part.upper())
    return m and f"{m.group(1)}{m.group(2)}{m.group(4)}{part[m.end() + 1:].upper()}"


def main() -> None:
    rows: dict[str, tuple[str, int, int, int]] = {}
    for path in sorted(Path(sys.argv[1]).glob("STM32*.xml")):
        root = ET.parse(path).getroot()
        found = [c.text.split()[-1] for c in root.iter(NS + "Core")]
        core = next((CORES[c] for c in CORES if c in found), None)
        flash = [int(e.text) for e in root.iter(NS + "Flash")]
        ram = [int(e.text) for e in root.iter(NS + "Ram")]
        if core is None or not flash or not ram or path.name.startswith("STM32MP"):
            continue
        parts = expand(root.get("RefName"))
        for i, part in enumerate(parts):
            k = key(part)
            if k is None:
                sys.exit(f"Error: cannot parse {part} ({path.name})")
            total = ram[min(i, len(ram) - 1)]
            origin, size = next((r for p, r in RAM.items() if k.startswith(p)), (SRAM, total))
            row = (core, flash[min(i, len(flash) - 1)], size, origin)
            if rows.setdefault(k, row) != row:
                sys.exit(f"Error: {k} is {rows[k]} and {row} ({path.name})")
    print("key,core,flash_kb,ram_kb,ram_origin")
    for k, (core, flash, ram, origin) in sorted(rows.items()):
        print(f"{k},{core},{flash},{ram},{origin:#010x}")


if __name__ == "__main__":
    main()
