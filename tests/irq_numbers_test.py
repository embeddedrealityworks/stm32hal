# irq_numbers.py self-check, stdlib only: python3 tests/irq_numbers_test.py
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location('irq_numbers', ROOT / 'scripts' / 'irq_numbers.py')
irq_numbers = importlib.util.module_from_spec(spec)
spec.loader.exec_module(irq_numbers)

for part in ['f1/stm32f103', 'f4/stm32f411']:
    irqs = dict(irq_numbers.parse((ROOT / 'src' / part / 'irq_vector.cpp').read_text()))
    assert irqs['wwdg'] == 0 and irqs['usart2'] == 38, (part, irqs)
# Reserved slots are skipped; the last entry has no comma.
f411 = dict(irq_numbers.parse((ROOT / 'src/f4/stm32f411/irq_vector.cpp').read_text()))
assert 19 not in f411.values() and f411['spi5'] == 85, f411
print('irq_numbers ok')
