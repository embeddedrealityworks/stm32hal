# stm32hal
STM32 implementation of the portable `hal` interfaces: `<hal/platform/...>`
headers, register definitions from the `stm32` subproject, and the runtime:
startup code (`src/`) and the linker script.

Applications run through `cib::top` with the `hal::system` component
(`<hal/platform/system.hpp>`), which applies the clock tree in
`cib::EarlyRuntimeInit`, and `hal::interrupts<Irqs...>`
(`<hal/platform/interrupt.hpp>`), which generates the vector table from cib's
`interrupt::manager` and enables the listed IRQs; every image lists it, with no
IRQs if it needs none. See `examples/empty.cpp`. IRQ numbers come from the
part's `src/<family>/<part>/irq_vector.cpp` (svd2groov output), turned into
`irq_numbers.hpp` by `scripts/irq_numbers.py`.

`hal::clock` (`<hal/platform/time.hpp>`) adds SysTick at 1 kHz (its IRQ is
`hal::clock::irq`), `delay()` and `deadline()`;
`hal::swo<Hz>` (`<hal/platform/swo.hpp>`) sends cib logs out on SWO (ITM port 0,
NRZ, `Hz` from HCLK, default 2 MHz) for `hal::log::config` or cib's binary
logger. Both are cib components listed next to `hal::system`.

`hal::usart<G, C>` (`<hal/platform/usart.hpp>`) is a `hal::serial_base`
(USART v1: SR/DR/BRR, or ISR/TDR/RDR on F0/F3), BRR from the bus clock at compile time: polled
`write`/`read`, and `async_write` on the TXE interrupt when listed as a cib
component with its `irq` in `hal::interrupts`. The application sets its pins
and calls `init()`.

`hal::i2c<G, C>` (`<hal/platform/i2c.hpp>`: I2C v1, SR1/SR2/CCR, F1/F2/F4;
I2C v2, TIMINGR/ISR, F0/F3 at 100 or 400 kHz from HSI) and `hal::spi<G, C>`
(`<hal/platform/spi.hpp>`: SPI with CR1.DFF, or with CR2.DS and a FIFO, F0/F3)
are polled controllers with timeouts on `hal::clock`, so they need
`hal::clock` running. I2C v1 also has `async_write` on its event and error
interrupts when listed as a cib component with its `ev_irq` and `er_irq` in
`hal::interrupts`.

`hal::adc<G, C>` (`<hal/platform/adc.hpp>`, ADC v1: F1, F2/F4; ADC v3: F3)
is a `hal::adc_device`: `init()` sets the ADC clock (F1: RCC CFGR, 14 MHz at
most; F2/F4: the ADC common block, 36 MHz; F3: HCLK / 2) and calibrates (F1,
F3, which also starts its voltage regulator); `convert(channel, timeout)` is one software-started 12-bit conversion,
`read_millivolts` scales by `C.vref`. `hal::dac<G, C>` (`<hal/platform/dac.hpp>`,
DAC v1: F1 high density, F2, F3, F4, L1) is a `hal::dac_device`, two
untriggered 12-bit channels. The application sets the pins (`analog()`).

Host tests of the drivers the configured part has (`tests/host/`, on stm32's
mock registers) run with `meson test` in a cross build: ADC v1 with `adc1`
(F1/F2/F4), ADC v3 with `adc2` (F3), DAC with `dac`, I2C v2 with `i2c1` and
the SPI FIFO with `spi1` (F0/F3) in `stm32_peripherals`.
The application sets the pins (`alternate()`, open drain for I2C,
`alternate_input()` for MISO) and calls `init()`.

## Part and clocks

The part, the peripherals to instantiate and the clock tree come from the
`stm32_*` properties in the board cross file, which `scripts/ioc2cross.py`
generates (below). The board file also sets the CPU flags (`cpu_args`) and the memory
layout for the linker script (`stm32_flash_origin`, `stm32_flash_kb`,
`stm32_ram_origin`, `stm32_ram_kb`, optional `stm32_stack_size`).

Generate the board file from a STM32CubeMX project:

```bash
python3 scripts/ioc2cross.py board.ioc board.ini
```

Core, flash and RAM come from `scripts/stm32-mcus.csv`; regenerate it after a
CubeMX update with `python3 scripts/cubemx2table.py <CubeMX>/db/mcu > scripts/stm32-mcus.csv`.
Self-check: `python3 tests/ioc2cross_test.py`.

Configure with a toolchain file from the stm32 subproject:

```bash
meson setup build --cross-file subprojects/stm32/tests/data/toolchain.txt \
                  --cross-file board.ini
meson test -C build   # ioc2cross self-check
```

## IP selection

The implementation is picked from the registers the
part has, not from the family name: F1 and F4 share I2C v1 (SR1/SR2), SPI v1
(CR1.DFF), USART v1 (SR/DR/BRR) and bxCAN; F3 has I2C v2, the SPI FIFO,
the ISR/TDR USART and ADC v3, and differ in GPIO (CRL/CRH or
MODER) and RCC names. DMA v1 (CCRx channels, F1/F3) and v2 (SxCR
streams, F4) likewise. A family with another IP fails to compile with
`hal: ... not implemented yet`.

## CAN

`hal::can<G, {.bitrate, .mode}>` is bxCAN (F1 `can1`, F3 `can`, F4 `can1`):
an exact bit timing from APB1 at compile time, one filter bank taking every
frame, blocking `send(frame, timeout)` (done when acknowledged, aborted
otherwise) and `receive(timeout)` (0 ms polls once). `CanMode::silent_loopback`
self-tests without a bus; a second type with another mode on the same
instance switches by calling its `init()`.

## Watchdogs

`hal::iwdg<G, {.timeout}>` (LSI, up to about 26 s; F3's has the window too)
and `hal::wwdg<G, {.timeout, .window}>` (PCLK1, at most 64 counts: about
58 ms at 36 MHz): `start()`, then `kick()` within the timeout, and not
before `window`. Neither can be stopped. `hal::reset_cause()` reads and
clears the RCC reset flags; call it once at start. Add `iwdg`/`wwdg` to
`stm32_peripherals`.

```cpp
using dog = hal::iwdg<mcu::iwdg, {.timeout = 2000 * ms}>;
if (hal::reset_cause() == hal::ResetCause::iwdg) { /* hung last time */ }
dog::start();  // then dog::kick() each loop
```

## Touch sensing

`hal::touch_key<G, Group, SamplingIo, ChannelIo>` is one TSC key: the group
and IOs of the datasheet's `TSC_Gx_IOy` pins, a sampling capacitor (10 to
47 nF to GND) on one IO and the electrode on another. The app sets the pins
(sampling IO alternate open drain, key alternate push-pull; AF3 on F3).
`acquire(timeout)` returns the charge-transfer count, which falls on touch;
`Error::bus` means the maximum count (no capacitor). Baseline and threshold
are the app's. Add `tsc` to `stm32_peripherals`.

```cpp
using key = hal::touch_key<mcu::tsc, 6, 1, 2>;  // F303: PB11 cap, PB12 pad
key::init();
auto c = key::acquire(50 * ms);
```

## DMA

`hal::dma<G, N, Request>` is a channel (F1/F3, N 1 to 7) or a stream (F4, N 0
to 7, Request its channel select), from the reference manual's request
table. A driver takes it as its last parameter and uses it for bulk
transfers, polled to the end:

```cpp
using spi2_t = hal::spi<mcu::spi2, {}, hal::dma<mcu::dma1, 4, 0>>;        // F4 SPI2 TX
using adc1_t = hal::adc<mcu::adc1, {}, hal::dma<mcu::dma1, 1>>;           // F1 ADC1
std::array<std::uint8_t, 2> const ch{0, 17};
std::array<std::uint16_t, 2>      codes{};
auto r = adc1_t::scan(ch, codes, 2 * ms);  // then adc1_t{}.to_millivolts(codes[i])
```

`hal::spi` sends writes without a read by DMA (reads stay polled);
`hal::adc` v1 scans up to 16 channels. Add `dma` to `stm32_peripherals`.

## Audio

`hal::audio_out<G, C, Handler, Dma>` is SPI in I2S mode (F2, F4, F7), a
`hal::audio_port`: transmit, the MCU driving the clocks, PLLI2S and the
prescaler picked at compile time for `C.rate` (within 0.1% or an error). A
circular DMA v2 buffer of two halves; the stream's interrupt calls
`Handler::render(half)` for the one just sent. List the port as a cib
component and its `irq` in `hal::interrupts`:

```cpp
struct sine { static void render(std::span<hal::frame<std::int32_t, 2>>); };
using out = hal::audio_out<mcu::spi2, {.rate = 48'000 * Hz, .bits = 24, .mclk = false},
                           sine, hal::dma<mcu::dma1, 4, 0>>;       // F4 SPI2 TX
out::start();   // after the pins (AF5 on the F411's PB10, PB12, PB15)
```

SYSCLK must come from the PLL (PLLI2S shares its input). Host test:
`i2s` with `spi2` in `stm32_peripherals`.

## API reference

The headers carry Doxygen comments: in a stm32hal build directory,
`ninja docs`, then open `docs/html/index.html`.
