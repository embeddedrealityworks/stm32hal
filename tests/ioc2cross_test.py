# ioc2cross.py self-check, stdlib only: python3 tests/ioc2cross_test.py
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location('ioc2cross', ROOT / 'scripts' / 'ioc2cross.py')
ioc2cross = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ioc2cross)

data = ROOT / 'tests' / 'data'
def board(name):
    return ioc2cross.properties(ioc2cross.parse_ioc((data / f'{name}.ioc').read_text()))


memory = {'flash_origin': '0x08000000', 'ram_origin': '0x20000000', 'stack_size': 1024}
# F4 PLL from HSI (CubeMX's F4 default, so not in the .ioc): stays hsi.
f411 = board('nucleo-f411re')
assert f411 == {
    'mcu': 'STM32F411RETx', 'peripherals': ['adc1', 'i2c1', 'spi2', 'usart2'],
    'sysclk_source': 'pll', 'pll_m': 8, 'pll_n': 100, 'apb1_div': 2, 'hse_hz': 8000000,
    'sysclk_hz': 100000000, 'hse_mode': 'bypass', 'flash_kb': 512, 'ram_kb': 128, **memory,
}, f411
# F1: HSE_VALUE left out (8 MHz is CubeMX's F1 default), recovered from PLLCLK / PLLMUL.
f103 = board('nucleo-f103rb')
assert f103 == {
    'mcu': 'STM32F103RBTx',
    'peripherals': ['adc1', 'adc2', 'can', 'dma', 'i2c1', 'i2c2', 'spi2', 'usart2'],
    'sysclk_source': 'pll', 'pll_source': 'hse', 'pll_n': 9, 'apb1_div': 2, 'hse_hz': 8000000,
    'sysclk_hz': 72000000, 'hse_mode': 'bypass', 'flash_kb': 128, 'ram_kb': 20, **memory,
}, f103
# F3: the PLL source left out (HSE is CubeMX's F3 default), recovered; I2S3 -> spi3.
f303 = board('stm32f3discovery')
assert f303 == {
    'mcu': 'STM32F303VCTx',
    'peripherals': ['adc1', 'adc2', 'can', 'dac', 'dma', 'i2c1', 'iwdg', 'spi1', 'spi3', 'usart1',
                    'usb', 'wwdg'],
    'sysclk_source': 'pll', 'pll_n': 9, 'apb1_div': 2, 'hse_hz': 8000000, 'pll_source': 'hse',
    'sysclk_hz': 72000000, 'hse_mode': 'bypass', 'flash_kb': 256, 'ram_kb': 40, **memory,
}, f303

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
