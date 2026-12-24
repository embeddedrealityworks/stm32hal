#!/usr/bin/env python3
"""scripts/instances.py on a two-line family table."""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent.parent / "scripts"))
from instances import instances

HEADER = """// lines: stm32x1 stm32x2
inline constexpr std::array<member<2>, 7> members{{
  {"can1",   {   0,   -1}},
  {"can2",   {   1,   -1}},
  {"can",    {  -1,    0}},
  {"gpioa",  {   0,    0}},
  {"otg_fs_global", {   0,    0}},
  {"tim1",   {   0,    0}},
  {"tim15",  {   0,    0}},
}};
"""

assert instances(HEADER, "stm32x1", ["can", "tim1"]) == ["can1", "can2", "gpioa", "tim1"]
assert instances(HEADER, "stm32x2", ["can", "otg_fs"]) == ["can", "gpioa", "otg_fs_global"]
