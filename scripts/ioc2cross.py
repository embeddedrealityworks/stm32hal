#!/usr/bin/env python3
"""STM32CubeMX .ioc -> meson board cross file for stm32hal.

Usage: ioc2cross.py <board.ioc> [board.ini]   (stdout without output)
       meson setup build --cross-file toolchain.txt --cross-file board.ini

The board file holds what the toolchain file does not: the CPU flags
(cpu_args, appended to the toolchain's common_args/link_args), the stm32_*
properties (part, peripherals, clock tree) and the memory layout for the linker
script. Core, flash and RAM come from scripts/stm32-mcus.csv (cubemx2table.py).
Clock settings the .ioc leaves out (CubeMX omits its defaults) are left out, so
the stm32 subproject takes the family default, except the PLL source and the HSE
frequency: their CubeMX default differs from the reset value (F3: HSE), so they
are recovered from the PLL input frequency CubeMX writes. stm32_sysclk_hz carries
CubeMX's SYSCLK, which the stm32 subproject checks against its own result.

Peripherals use the stm32 header naming: the lowercased CubeMX IP name
(USART2 -> usart2); the stm32 subproject resolves numberless and split
peripherals (can -> can1, otg_fs -> otg_fs_*) and rejects names the part lacks.
shortcut: fractional PLL settings and PLL2/PLL3/SAI PLLs are not carried over;
add keys to CLOCK_KEYS when a build needs them.
"""

import argparse
import csv
import re
import sys
from pathlib import Path

TABLE = Path(__file__).with_name("stm32-mcus.csv")

# shortcut: one flash and one RAM region at the usual addresses; parts with split
# SRAM (H7: 128 KB DTCM at 0x20000000) need ram_kb edited by hand.
FLASH_ORIGIN = "0x08000000"
RAM_ORIGIN = "0x20000000"

# Mcu.IP entries that are not peripheral instances.
NOT_INSTANCES = {
    "nvic", "sys", "rcc", "gpio", "debug",
    "freertos", "fatfs", "lwip", "mbedtls", "usb_device", "usb_host",
    "libjpeg", "pdm2pcm", "touchsensing", "graphics", "touchgfx", "threadx",
}
# CubeMX IP name -> stm32 header name, where they differ.
RENAMES = {"eth": "ethernet", "usb_otg_fs": "otg_fs", "usb_otg_hs": "otg_hs"}

# property -> RCC keys, first present wins (names differ between families)
CLOCK_KEYS = {
    "pll_m": ("PLLM", "DIVM1", "PLLM1", "HSEDivPLL", "PREDIV"),
    "pll_n": ("PLLN", "DIVN1", "PLL1N", "PLLMUL"),
    "pll_p": ("PLLP", "DIVP1", "PLL1P"),
    "pll_q": ("PLLQ", "DIVQ1", "PLL1Q"),
    "pll_r": ("PLLR", "DIVR1", "PLL1R", "PLLDIV"),
    "ahb_div": ("AHBCLKDivider", "HPRE"),
    "apb1_div": ("APB1CLKDivider", "D2PPRE1", "PPRE1"),
    "apb2_div": ("APB2CLKDivider", "D2PPRE2", "PPRE2"),
    "apb3_div": ("APB3CLKDivider", "D1PPRE", "PPRE3"),
    "hsi_div": ("HSIDiv",),
    "hse_hz": ("HSE_VALUE",),
    "msi_hz": ("MSI_VALUE",),
}
SOURCES = ("hsi48", "hsi", "hse", "msi")  # hsi48 before hsi: RCC_SYSCLKSOURCE_HSI48
SUPPLY = {"PWR_LDO_SUPPLY": "ldo", "PWR_DIRECT_SMPS_SUPPLY": "direct-smps"}

# STM32 <family><line> <pins> <flash> <package> <temperature> [suffix]
NAME = re.compile(r"STM32(WBA|WB|WL|GB|[A-Z]\d)([0-9A-Z]{2})([A-Z])([A-Z0-9])([A-Z])")


def parse_ioc(text: str) -> dict[str, str]:
    lines = (l.strip() for l in text.splitlines())
    return dict(l.split("=", 1) for l in lines if "=" in l and not l.startswith("#"))


def mcu_row(part: str) -> dict[str, str]:
    """Core, flash and RAM for a part number, from stm32-mcus.csv."""
    m = NAME.match(part.upper())
    if not m:
        sys.exit(f"Error: cannot parse STM32 part number {part!r}")
    key = f"{m.group(1)}{m.group(2)}{m.group(4)}{part[m.end() + 1:].upper()}"
    with TABLE.open() as f:
        row = next((r for r in csv.DictReader(f) if r["key"] == key), None)
    if row is None:
        sys.exit(f"Error: {part} ({key}) is not in {TABLE.name}")
    return row


def cpu_args(core: str, part: str) -> list[str]:
    """-mcpu/-mfpu/-mfloat-abi for the part. CubeMX does not say whether there
    is an FPU; it follows from the core and the line."""
    line = part.upper()[5:9]
    if core in ("cortex-m0", "cortex-m0plus", "cortex-m3") or line.startswith("WL"):
        return [f"-mcpu={core}", "-mfloat-abi=soft"]  # WL: Cortex-M4 without FPU
    if core == "cortex-m55":
        return [f"-mcpu={core}", "-mfloat-abi=hard"]  # -mcpu implies the FPU
    fpu = {"cortex-m4": "fpv4-sp-d16", "cortex-m33": "fpv5-sp-d16"}.get(core)
    if core == "cortex-m7":  # double precision on H7 and F76x/F77x
        fpu = "fpv5-d16" if line.startswith(("H7", "F76", "F77")) else "fpv5-sp-d16"
    return [f"-mcpu={core}", f"-mfpu={fpu}", "-mfloat-abi=hard"]


def peripherals(raw: dict[str, str]) -> list[str]:
    ips = {raw[f"Mcu.IP{i}"].lower() for i in range(int(raw.get("Mcu.IPNb", 0)))}
    names = {RENAMES.get(ip, re.sub(r"_n?s$", "", ip)) for ip in ips - NOT_INSTANCES}
    # I2S runs on an SPI block (i2s3 -> spi3): the headers name the SPI.
    names = {re.sub(r"^i2s(\d)$", r"spi\1", n) for n in names}
    return sorted(names)


def number(value: str) -> int:
    """Trailing integer of a CubeMX value: RCC_PLLP_DIV4 -> 4, RCC_PLL_MUL9 -> 9, 336."""
    m = re.search(r"(\d+)$", value)
    if not m:
        sys.exit(f"Error: no number in {value!r}")
    return int(m.group(1))


def source(value: str) -> str:
    """RCC_SYSCLKSOURCE_PLLCLK -> pll, RCC_PLL1_SOURCE_HSE -> hse, ..._HSI_DIV2 -> hsi."""
    tail = value.rsplit("SOURCE_", 1)[-1].lower()
    return "pll" if tail.startswith("pll") else next((s for s in SOURCES if tail.startswith(s)), "")


def pll_input_hz(raw: dict[str, str], props: dict[str, object]) -> int:
    """The PLL source frequency before the M/PREDIV divider, from the frequencies
    CubeMX writes: VCO input x M (F2/F4/F7...) or PLL output / PLLMUL (F0/F1/F3).
    0 when the .ioc does not say."""
    m = int(props.get("pll_m", 1))
    if (vco_in := raw.get("RCC.VCOInputFreq_Value")) and "pll_m" in props:
        return int(vco_in) * m
    if "RCC.PLLMUL" in raw and (pll := raw.get("RCC.PLLCLKFreq_Value")):
        return int(pll) // int(props["pll_n"]) * m
    return 0


def secure_value(value: str) -> str:
    """TrustZone .ioc files give one value per context (M33S-0x400,M33NS-0x400);
    a single-image build runs secure."""
    return dict(p.split("-", 1) for p in value.split(",") if "-" in p).get("M33S", value)


def properties(raw: dict[str, str]) -> dict[str, object]:
    mcu = raw.get("Mcu.UserName") or sys.exit("Error: no Mcu.UserName in the .ioc")
    row = mcu_row(mcu)
    props: dict[str, object] = {"mcu": mcu, "peripherals": peripherals(raw)}

    sysclk = raw.get("RCC.SYSCLKSource") or raw.get("RCC.SYSCLKSourceVirtual")
    props["sysclk_source"] = source(sysclk) if sysclk else "reset"
    if not props["sysclk_source"]:
        sys.exit(f"Error: unknown SYSCLK source {sysclk!r}")
    if pll := raw.get("RCC.PLLSourceVirtual") or raw.get("RCC.PLLSource"):
        props["pll_source"] = source(pll) or sys.exit(f"Error: unknown PLL source {pll!r}")
    for prop, keys in CLOCK_KEYS.items():
        if value := next((raw[f"RCC.{k}"] for k in keys if f"RCC.{k}" in raw), None):
            props[prop] = number(value)
    if props["sysclk_source"] == "pll" and (pll_in := pll_input_hz(raw, props)):
        if "pll_source" not in props and pll_in == props.get("hse_hz"):
            props["pll_source"] = "hse"
        if props.get("pll_source") == "hse" and "hse_hz" not in props:
            props["hse_hz"] = pll_in
    if sysclk_hz := raw.get("RCC.SYSCLKFreq_VALUE"):
        props["sysclk_hz"] = int(sysclk_hz)
    hse = {v for k, v in raw.items() if k.endswith(".Mode") and v.startswith("HSE-")}
    if hse:
        props["hse_mode"] = "bypass" if any("Clock-Source" in v for v in hse) else "crystal"
    if supply := raw.get("RCC.SupplySource"):
        props["supply"] = SUPPLY.get(supply) or sys.exit(f"Error: unknown supply {supply!r}")

    props["flash_origin"] = FLASH_ORIGIN
    props["flash_kb"] = int(row["flash_kb"])
    props["ram_origin"] = RAM_ORIGIN
    props["ram_kb"] = int(row["ram_kb"])
    if stack := raw.get("ProjectManager.StackSize"):
        props["stack_size"] = int(secure_value(stack), 0)
    return props


def to_meson(value: object) -> str:
    if isinstance(value, list):
        return "[" + ", ".join(map(to_meson, value)) + "]"
    return repr(value) if isinstance(value, str) else str(value)


def cross_file(raw: dict[str, str], name: str) -> str:
    props = properties(raw)
    cpu = cpu_args(mcu_row(str(props["mcu"]))["core"], str(props["mcu"]))
    return "".join([
        f"# Generated by ioc2cross.py from {name}; layer it on a toolchain file:\n",
        "# meson setup build --cross-file toolchain.txt --cross-file <this file>\n",
        "[constants]\n",
        f"cpu_args = {to_meson(cpu)}\n\n",
        "[built-in options]\n",
        "c_args = common_args + cpu_args\n",
        "cpp_args = common_args + cpu_args\n",
        "c_link_args = common_args + link_args + cpu_args\n",
        "cpp_link_args = common_args + link_args + cpu_args\n\n",
        "[properties]\n",
        *(f"stm32_{k} = {to_meson(v)}\n" for k, v in props.items()),
    ])


def main() -> None:
    ap = argparse.ArgumentParser(description="STM32CubeMX .ioc to meson board cross file")
    ap.add_argument("ioc", type=Path)
    ap.add_argument("output", type=Path, nargs="?")
    args = ap.parse_args()
    if not args.ioc.is_file():
        sys.exit(f"Error: {args.ioc} not found")
    text = cross_file(parse_ioc(args.ioc.read_text()), args.ioc.name)
    if args.output:
        args.output.write_text(text)
    else:
        print(text, end="")


if __name__ == "__main__":
    main()
