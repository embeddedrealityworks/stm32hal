# ioc2cross.py self-check, stdlib only: python3 tests/ioc2cross_test.py
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location('ioc2cross', ROOT / 'scripts' / 'ioc2cross.py')
ioc2cross = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ioc2cross)

data = ROOT / 'tests' / 'data'
f411 = ioc2cross.properties(ioc2cross.parse_ioc((data / 'nucleo-f411re.ioc').read_text()))
assert f411 == {
    'mcu': 'STM32F411RETx', 'peripherals': ['usart2'], 'sysclk_source': 'pll',
    'pll_n': 336, 'pll_p': 4, 'apb1_div': 2, 'hse_hz': 8000000, 'hse_mode': 'bypass',
    'flash_origin': '0x08000000', 'flash_kb': 512, 'ram_origin': '0x20000000', 'ram_kb': 128,
    'stack_size': 1024,
}, f411
f103 = ioc2cross.properties(ioc2cross.parse_ioc((data / 'nucleo-f103rb.ioc').read_text()))
assert (f103['mcu'], f103['pll_n'], f103['flash_kb'], f103['ram_kb']) == \
    ('STM32F103RBTx', 16, 128, 20), f103

# Table key: the suffix after the temperature letter changes the RAM.
assert ioc2cross.mcu_row('STM32G491RETx')['ram_kb'] == '128'
assert ioc2cross.mcu_row('STM32G491RETxZ')['ram_kb'] == '112'

assert ioc2cross.cpu_args('cortex-m3', 'STM32F103RBTx') == ['-mcpu=cortex-m3', '-mfloat-abi=soft']
assert ioc2cross.cpu_args('cortex-m4', 'STM32WLE5JCIx')[-1] == '-mfloat-abi=soft'
assert '-mfpu=fpv5-d16' in ioc2cross.cpu_args('cortex-m7', 'STM32H743ZITx')
assert '-mfpu=fpv5-sp-d16' in ioc2cross.cpu_args('cortex-m7', 'STM32F746ZGTx')

raw = {'Mcu.IPNb': '5', 'Mcu.IP0': 'NVIC', 'Mcu.IP1': 'CAN', 'Mcu.IP2': 'USB_OTG_FS',
       'Mcu.IP3': 'FREERTOS', 'Mcu.IP4': 'USART3_NS'}
assert ioc2cross.peripherals(raw) == ['can', 'otg_fs', 'usart3'], ioc2cross.peripherals(raw)
raw = {'Mcu.IPNb': '2', 'Mcu.IP0': 'I2S3', 'Mcu.IP1': 'SPI2'}
assert ioc2cross.peripherals(raw) == ['spi2', 'spi3'], ioc2cross.peripherals(raw)
assert ioc2cross.source('RCC_PLLSOURCE_HSI_DIV2') == 'hsi'
assert ioc2cross.number('RCC_PLL_MUL9') == 9
print('ioc2cross: ok')
