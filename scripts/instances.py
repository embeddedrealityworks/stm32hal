#!/usr/bin/env python3
"""Prints the instances a part has enabled, comma-separated: what
stm32/common/instances.hpp makes real groups. Meson needs them to pick the
host tests and the probe's classes.

usage: instances.py <stm32<family>.hpp> <line, e.g. stm32f411> <stm32_peripherals, comma-separated>
"""
import re
import sys

ALWAYS_ON = re.compile(r"gpio.|rcc|flash|pwr|flash_ctrl|pwrc")


def expands(word, name):
    """can -> can1, can2; otg_fs -> otg_fs_global; tim1 does not take tim15."""
    if not word or name == word or not name.startswith(word):
        return False
    rest = name[len(word):]
    if not word[-1].isdigit():
        rest = rest.strip("0123456789")
    return not rest or (rest[0] == "_" and rest not in ("_s", "_ns"))


def instances(header, line, words):
    column = re.search(r"^// lines: (.*)$", header, re.M)[1].split().index(line)
    names = [
        name
        for name, versions in re.findall(r'^\s*\{"(\w+)",\s*\{([^}]*)\}\}', header, re.M)
        if int(versions.split(",")[column]) >= 0
    ]
    return [
        n
        for n in names
        if ALWAYS_ON.fullmatch(n) or any(w == n or (w not in names and expands(w, n)) for w in words)
    ]


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as f:
        print(",".join(instances(f.read(), sys.argv[2], sys.argv[3].split(","))))
