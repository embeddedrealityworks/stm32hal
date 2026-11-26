#!/usr/bin/env python3
"""CubeMX MCU database -> scripts/stm32-mcus.csv, the table ioc2cross.py reads.

Usage: cubemx2table.py <CubeMX>/db/mcu > scripts/stm32-mcus.csv

One row per part key: family + line + flash-size letter + any suffix after the
temperature letter (STM32F411RETx -> F411E, STM32G491RETxZ -> G491EZ), the part
number characters that decide core, flash and RAM. Exits if a key would map to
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
    rows: dict[str, tuple[str, int, int]] = {}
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
            row = (core, flash[min(i, len(flash) - 1)], ram[min(i, len(ram) - 1)])
            if rows.setdefault(k, row) != row:
                sys.exit(f"Error: {k} is {rows[k]} and {row} ({path.name})")
    print("key,core,flash_kb,ram_kb")
    for k, (core, flash, ram) in sorted(rows.items()):
        print(f"{k},{core},{flash},{ram}")


if __name__ == "__main__":
    main()
