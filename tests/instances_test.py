#!/usr/bin/env python3
"""scripts/instances.py on a two-line family table."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent.parent / "scripts"))
from instances import instances

HEADER = """// lines: stm32x1 stm32x2
inline constexpr std::array<member<2>, 3> members{{
  {"can1",   {   0,   -1}},
  {"can",    {  -1,    0}},
  {"gpioa",  {   0,    1}},
}};
"""

assert instances(HEADER, "stm32x1") == ["can1", "gpioa"]
assert instances(HEADER, "stm32x2") == ["can", "gpioa"]
