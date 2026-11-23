# stm32hal
STM32 implementation of the portable `hal` interfaces: `<hal/platform/...>`
headers, register definitions from the `stm32` subproject, and the runtime:
startup code, vector tables (`src/`), `clockconfig()` and the linker script.

## Part and clocks

The part, the peripherals to instantiate and the clock tree come from the
`stm32_*` properties in the board cross file, as `tests/data/nucleo-f411re.ini`
does. The board file also sets the CPU flags (`cpu_args`) and the memory
layout for the linker script (`stm32_flash_origin`, `stm32_flash_kb`,
`stm32_ram_origin`, `stm32_ram_kb`, optional `stm32_stack_size`).

Configure with a toolchain file from the stm32 subproject:

```bash
meson setup build --cross-file subprojects/stm32/tests/data/toolchain.txt \
                  --cross-file tests/data/nucleo-f411re.ini
meson test -C build   # host tests on mock registers
```

## IP selection

The implementation is picked from the registers the
part has, not from the family name: F1 and F4 share I2C v1 (SR1/SR2), SPI v1
(CR1.DFF), USART v1 (SR/DR/BRR) and bxCAN, and differ in GPIO (CRL/CRH or
MODER) and RCC names. A family with another IP fails to compile with
`hal: ... not implemented yet`.
