#!/usr/bin/env python3
"""Prints the instances a part has, comma-separated. Meson needs them to pick the
host tests and the probe's classes.

usage: instances.py <stm32<family>.hpp> <line, e.g. stm32f411>
"""
import re
import sys


def instances(header, line):
    column = re.search(r"^// lines: (.*)$", header, re.M)[1].split().index(line)
    return [
        name
        for name, versions in re.findall(r'^\s*\{"(\w+)",\s*\{([^}]*)\}\}', header, re.M)
        if int(versions.split(",")[column]) >= 0
    ]


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as f:
        print(",".join(instances(f.read(), sys.argv[2])))
