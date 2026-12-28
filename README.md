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
`hal::clock::irq`), `delay()` and `deadline()`, and the timers behind `hal::delay`
and `hal::timeout_after`, which run in PendSV: list `hal::clock::timer_irq` too,
or they never fire;
`hal::swo<Hz>` (`<hal/platform/swo.hpp>`) sends cib logs out on SWO (ITM port 0,
NRZ, `Hz` from HCLK, default 2 MHz) for `hal::log::config` or cib's binary
logger. Both are cib components listed next to `hal::system`.

The buses implement hal's sender interfaces and run on their interrupts. Each
is a cib component: list it, and its interrupts in `hal::interrupts`; an
operation whose interrupt is not listed never completes. The application sets
the pins (`alternate()`, open drain for I2C, `alternate_input()` for MISO) and
calls `init()`.

| Type | hal interface | Interrupts |
|---|---|---|
| `hal::usart<G, C, Mode>` (`<hal/platform/usart.hpp>`) | `serial_driver` | `irq` |
| `hal::i2c_controller<G, C>` (`<hal/platform/i2c.hpp>`) | `i2c_driver` | `ev_irq`, `er_irq` (the same type on parts with one I2C vector: list it once) |
| `hal::spi_controller<G, C, TxDma>` (`<hal/platform/spi.hpp>`) | `spi_driver` | `irq`, and `dma_irq` with a `TxDma` |

```cpp
using bus_t = hal::i2c_controller<mcu::i2c1, {.max_speed = 400 * kHz}>;
constexpr bus_t bus{};
std::array<std::byte, 2> rx{};                 // outlives the operation
static_cast<void>(bus.read(0x48, rx) | async::then([] { /* use rx */ }) | async::start_detached());
```

Received UART bytes and line errors go to the `hal::serial_received<port_t>`
service. `Mode` is `hal::serial_mode::uart`, `rs485` or `half_duplex`. I2C runs
at the fastest standard speed (100 or 400 kHz) not above `max_speed`. There is
no timeout in the drivers: compose one with `hal::timeout_after`; a stopped
operation resets or quiets the peripheral and leaves the buffers alone.

`hal::adc<G, C>` (`<hal/platform/adc.hpp>`, ADC v1: F1, F2/F4; ADC v3: F3)
is a `hal::adc_device`: `init()` sets the ADC clock (F1: RCC CFGR, 14 MHz at
most; F2/F4: the ADC common block, 36 MHz; F3: HCLK / 2) and calibrates (F1,
F3, which also starts its voltage regulator); `convert(channel, timeout)` is one software-started 12-bit conversion,
`read_millivolts` scales by `C.vref`. `hal::dac<G, C>` (`<hal/platform/dac.hpp>`,
DAC v1: F1 high density, F2, F3, F4, L1) is a `hal::dac_device`, two
untriggered 12-bit channels, its operations senders. The application sets the pins (`analog()`).

Host tests of the drivers the configured part has (`tests/host/`, on stm32's
mock registers) run with `meson test` in a cross build: ADC v1 with `adc1`
(F1/F2/F4), ADC v3 with `adc2` (F3), DAC with `dac`, I2C v2 with `i2c1` and
the SPI FIFO with `spi1` (F0/F3).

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

The linker script has one RAM region: the part's largest without a hole, which on H7 is
the AXI SRAM at 0x24000000 (DTCM would be faster for the stack, but DMA1 and DMA2 do not
reach it) and on L47x and L48x SRAM1. For another one, change `stm32_ram_origin` and
`stm32_ram_kb`.

Core, flash and RAM come from `scripts/stm32-mcus.csv`; regenerate it after a
CubeMX update with `python3 scripts/cubemx2table.py <CubeMX>/db/mcu > scripts/stm32-mcus.csv`.
Self-check: `python3 tests/ioc2cross_test.py`.

Configure with a toolchain file from the stm32 subproject:

```bash
meson setup build --cross-file subprojects/stm32/tests/data/toolchain.txt \
                  --cross-file board.ini
meson test -C build   # ioc2cross self-check
```

Peripherals with a clock selector in RCC (F0, F3, F4, F7, G0, G4, H5, H7, L0, L4,
L5) get a kernel clock that runs: `hal::enable_clock<G>()` selects it, HSI48
included for USB and the RNG, and the drivers compute from `hal::kernel_hz<G>`.
Choose another with `stm32_kernel_clocks = ['spi1=pll2_p']` in the board file
(stm32's usage document has the sources and the PLL2/PLL3 properties, which
`ioc2cross.py` does not carry over yet; on F4, F7, L4 and L5 they are PLLI2S and
the PLLSAIs). An SD card needs its clock running too: H5 and H7 from PLL1Q or
PLL2R, F7, L4, L5 and F412, F413, F446 and F469 from a 48 MHz one.

## IP selection

The implementation is picked from the registers the
part has, not from the family name: F1 and F4 share I2C v1 (SR1/SR2), SPI v1
(CR1.DFF), USART v1 (SR/DR/BRR) and bxCAN; F3 has I2C v2, the SPI FIFO,
the ISR/TDR USART and ADC v3, and differ in GPIO (CRL/CRH or
MODER) and RCC names. DMA v1 (CCRx channels, F1/F3) and v2 (SxCR
streams, F4) likewise. A family with another IP fails to compile with
`hal: ... not implemented yet`.

## High-speed USB device

F723, F730 and F733 have a 480 Mbit/s PHY inside, on `mcu::otg_hs_global` (PB14, PB15; no
pin setup). `hal::usb<mcu::otg_hs_global>` runs it, and falls back to full speed on a
full-speed port. The clock must come from HSE, at 12, 12.5, 16, 24, 25 or 32 MHz. The
middleware's classes need larger buffers for it:

```cpp
using ctrl = hal::usb<mcu::otg_hs_global>;
usb::cdc_serial<ctrl, hal::clock> port;                       // picks them itself
usb::device<ctrl, usb::midi<1, usb::bulk_size<ctrl>>> synth;  // or a class alone
```

Not as a host yet, and packets go through the CPU, without DMA. Host test: `otg_hs`.

## USB host

`hal::usb_host<G>` is a `hal::usb_host_controller` for one low- or full-speed
device, no hub, for the middleware's `usb::host` (keyboards, sticks). Its calls
wait: call them from the main loop.

| Parts | Instance |
|---|---|
| F107, F2, F4, F7, L4 (L47x and up) | `mcu::otg_fs_global`, `mcu::otg_hs_global`; F107 `mcu::usb_otg_global` |
| H7 (not H7R, H7S) | `mcu::otg1_hs_global` |
| U5 | `mcu::otg_fs` |
| C0, G0, H5, U3 with USB | `mcu::usb` |

The USB of F0, F1 (but F107), F3, G4, L0, L1, L4x2, L4x3 and L5 is a device
only. OTG pins need their alternate function (10, on the OTG HS cores 12), the
board gives the device its 5 V, and, as for `hal::usb`, the application turns the
USB supply on where PWR has one. Host tests: `otg_host`, `usb_drd_host`.

```cpp
usb::host<hal::usb_host<mcu::otg_fs_global>, hal::clock, usb::keyboard> host;
host.init();
for (;;) { host.task(); /* host.get<usb::keyboard>().next() */ }
```

## CAN

`hal::can<G, {.bitrate, .mode}>` is bxCAN (F1, F2, F4, F7, L4 `can1`, F0, F3 `can`;
`can2` and `can3` where the chip has them):
an exact bit timing from APB1 at compile time, one filter bank taking every
frame, and the senders `send(frame)` (done when acknowledged, aborted when
stopped) and `receive()`. Both look at the controller every 1 to 2 ms, so a busy
bus can overflow the receive FIFO. `CanMode::silent_loopback`
self-tests without a bus; a second type with another mode on the same
instance switches by calling its `init()`.

CAN2 works through CAN1: its `init()` turns CAN1's clock on and takes filter bank
14 there, whether CAN1 is used or not. Host tests: `can`, `can2`.

## Watchdogs

`hal::iwdg<G, {.timeout}>` (LSI, up to about 26 s; F3's has the window too)
and `hal::wwdg<G, {.timeout, .window}>` (PCLK1, at most 64 counts: about
58 ms at 36 MHz): `start()`, then `kick()` within the timeout, and not
before `window`. Neither can be stopped. `hal::reset_cause()` reads and
clears the RCC reset flags; call it once at start.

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
are the app's.

```cpp
using key = hal::touch_key<mcu::tsc, 6, 1, 2>;  // F303: PB11 cap, PB12 pad
key::init();
auto c = key::acquire(50 * ms);
```

## DMA

`hal::dma<G, N, Request>` is a channel (F1/F3, N 1 to 7) or a stream (F4, N 0
to 7, Request its channel select), from the reference manual's request
table. A driver takes it as its last parameter and uses it for bulk
transfers:

```cpp
using spi2_t = hal::spi_controller<mcu::spi2, {}, hal::dma<mcu::dma1, 4, 0>>;        // F4 SPI2 TX
using adc1_t = hal::adc<mcu::adc1, {}, hal::dma<mcu::dma1, 1>>;           // F1 ADC1
std::array<std::uint8_t, 2> const ch{0, 17};
std::array<std::uint16_t, 2>      codes{};
auto r = adc1_t::scan(ch, codes, 2 * ms);  // then adc1_t{}.to_millivolts(codes[i])
```

`hal::spi_controller` sends writes without a read by DMA and finishes on the
channel's interrupt (`dma_irq`); reads go byte by byte.
`hal::adc` v1 scans up to 16 channels.

## Audio

`hal::audio_out<G, C, Handler, Dma>` and `hal::audio_in<...>` are SPI in I2S mode
(every F, G and H family, L0 and L1) or SAI (L4, L5 and the larger F4, F7, G4, H5, H7), each a
`hal::audio_port`. A circular DMA buffer of two halves; the channel's interrupt
calls `Handler::render(half)` for the one just sent, or
`Handler::consume(half)` for the one just filled. List the port as a cib
component and its `irq` in `hal::interrupts`:

```cpp
struct sine { static void render(std::span<hal::frame<std::int32_t, 2>>); };
using out = hal::audio_out<mcu::spi2, {.rate = 48'000 * Hz, .bits = 24, .mclk = false},
                           sine, hal::dma<mcu::dma1, 4, 0>>;       // F4 SPI2 TX
out::start();   // after the pins (AF5 on the F411's PB10, PB12, PB15)
```

`C.rate` is made within 0.1%, or the build stops and says the nearest rate: ask for
that one (47872 Hz from 72 MHz). F2, F4 and F7 pick PLLI2S, and SYSCLK must come
from the PLL, whose input it shares; ports that run together need one rate, or
`stm32_pll2_*`. H5 and H7 use the SPI's kernel clock, G0 and G4 the one
`stm32_kernel_clocks` gives `i2s1`, `i2s2` or `i2s3` (else SYSCLK), F410 the PLL's R
(`stm32_pll_r`), the others SYSCLK. F103 has I2S from 256 KB of flash on: not the F103RB.

In and out at once take two ports on one set of clock wires, the second with
`.role = hal::audio_role::target`: another SPI, or on F3 and F4 the port's other half:

```cpp
using mic = hal::audio_in<mcu::i2s2ext, {.bits = 24, .role = hal::audio_role::target},
                          recorder, hal::dma<mcu::dma1, 3, 3>>;   // F4 I2S2_EXT_RX
mic::start();   // the target first, then the controller
out::start();
```

On SAI the output is block A and the input block B of the same instance. With
`.role = hal::audio_role::linked` B runs on A's clocks and needs only its SD pin; give both
the same settings, and start the linked one first. The last argument is the SAI's kernel
clock where `stm32_kernel_clocks` doesn't set it:

```cpp
using play = hal::audio_out<mcu::sai1, {.bits = 24}, sine, hal::dma<mcu::dma2, 1, 0>, 49'152'000>;
using rec  = hal::audio_in<mcu::sai1, {.bits = 24, .role = hal::audio_role::linked},
                           recorder, hal::dma<mcu::dma2, 5, 0>>;   // F7 SAI1_A, SAI1_B
rec::start();
play::start();
```

Host tests: `i2s`, `i2s_ports`, `sai`.

## Timers

`<hal/platform/timer.hpp>`: one timer (TIMx with capture/compare channels,
F1, F3, F4) in one role, channels 1 to 4, PSC and ARR picked at compile
time from the timer clock (`timer_hz<G>`: the APB clock, doubled when its
prescaler isn't 1). The app sets the pins (alternate function).

```cpp
using led  = hal::pwm<mcu::tim2, {.frequency = 1'000 * Hz}>;   // hal::pwm_output
led::init();  led::duty(1, 250);                               // CH1 25 %
using half = hal::bridge<mcu::tim1, {.dead_time_ns = 500}>;    // CHx + CHxN
half::init(); half::duty(1, 500); half::outputs(true);
using knob = hal::encoder<mcu::tim4, {.filter = 6}>;           // 4 counts a detent
knob::init(); auto n = knob::count();
using fan  = hal::capture<mcu::tim3, 1>;                       // CH1 or CH2, 1 us, to 65 ms
fan::init();  auto p = fan::read(100 * ms);                    // p->period_us, p->width_us
using shot = hal::pulse_out<mcu::tim3>;                        // one pulse, CH1
shot::init(150); shot::fire();                                 // 150 us
using tick = hal::periodic<mcu::tim3, 100 * Hz>;               // and TRGO
tick::start(); tick::wait(20 * ms);
```

Host test: `tim` with `tim1` and `tim3`.

## SPI

`hal::spi_controller<G, C, TxDma>` (`<hal/platform/spi.hpp>`) sends writes by DMA
when it has a `hal::dma` channel; reads and transfers go by its interrupt.
`hal::spi_target<G, Handler, Mode>` answers another controller byte by byte. Both
work on every SPI: with CR1/CR2, and with CFG1/CFG2 (H5, H7, U3, U5, N6, WBA).

```cpp
using bus = hal::spi_controller<mcu::spi1, {}, hal::dma<mcu::gpdma1, 1, request>>;
// a component; hal::interrupts<..., bus::irq, bus::dma_irq>
```

`request` is the SPI's TX line in the reference manual's DMA request table. The DMA
does not see the data cache: on H7 and N6 clean the bytes out of it first, and on
H7 keep them out of the DTCM RAM. Host tests: `spi_async`, `spi_v2`, `targets`.

## Internal flash

`hal::flash<mcu::flash, kb>` erases and programs in units that `block_at(addr)` gives.
On F42x, F43x, F469, F479, F76x and F77x the option bytes (DB1M, nDBANK) can cut the
flash into two banks with other sectors: the driver looks at them, so one program
fits both. Give the chip's whole size as `kb`. The CPU can run code in one bank while
the other is erased, but `erase` itself waits.

Most parts with two banks can update themselves by swapping them:

| Parts | Flash |
|---|---|
| F42x, F43x, F469, F479, F76x, F77x | 2 MB |
| G0B1, G0C1, L5 | 256, 512 KB |
| G47x, G48x | all |
| L47x to L4Ax | 1 MB |
| L4P to L4S, H5 | all |
| H742, H743, H753, H7A3, H7B3 | 1, 2 MB |

Both images are linked at 0x08000000; the running one is always at address 0, the other
one at half the flash. Addresses here have no gap, though the chip has one before bank 2
on H7 with 1 MB (0x08100000) and on G47x and G48x with 256 KB or less (0x08040000); there
a program can only be as large as bank 1:

```cpp
using flash   = hal::flash<mcu::flash, 2048>;
using options = hal::options<mcu::flash, 2048>;
// erase and program from flash::size / 2 on, check the image, then:
if (options::swap_banks(1000 * ms)) options::apply();  // resets into the other bank
```

`swap_banks` is refused when the other bank's first two words are not a stack in RAM and
a reset handler in flash; whether the image is whole and yours is for you to check. The
next call swaps back. G0, L5, H5 and H7 swap by themselves. On the others the boot ROM
does it, by BFB2 on F4, G4 and L4 (BOOT0 low; not with G47x's first ROM, V13.3) and by
nDBOOT and BOOT_ADD0 on F7 (first clear nDBANK with a programmer, which moves the
sectors). There is no way back by itself from an image that starts but doesn't work.
Write protection stays with the bank, not the address. On F4 and F7 with 1 MB `erase`
is refused once booting from bank 2 is on. The dual-core H7 don't swap: their second bank
has the other core's program.
Host tests: `flash`, `flash_v2`, `flash_words`, `flash_pecr`.

## Option bytes

`hal::options<mcu::flash, kb>` (`<hal/platform/flash.hpp>`: every F, G, H and L
family but H7R and H7S; F needs no `kb`, but to swap banks) reads and stores the read-out
protection, write protection, hardware watchdog and resets in stop and standby;
the other option bytes keep their values.

```cpp
using options = hal::options<mcu::flash, 512>;       // the flash size, in KB
auto s = options::read();
s.write_protected |= options::write_bit(0);          // the unit that holds address 0
if (options::write(s, 1000 * ms)) options::apply();  // resets; nothing stored if unchanged
```

A bit of `write_protected` is 4 KB on F0, F1 and F3, a sector on F2, F4 and F7 (two
sectors on F76x and F77x in two banks, which need `kb`), and
`options::write_unit` bytes on the others: a 32nd of the flash, or what the chip can
protect at least. G0, G4, L4 and L5 have two ranges for each bank; a
`write_protected` that needs more is refused.

`protect(level1, ...)` keeps debuggers out; going back to `none` erases the whole
flash. Level 2, which is for ever, is never written. H5 has product states
instead, which `protect()` leaves alone: a closed H5 opens again only with keys
stored in it before. On F0, F1, F3, L0 and L1 a power cut while storing can leave
read-out protection on. `set_boot_from_flash(true, ...)` makes G0, G4, L4 (not L47x,
L48x) and L5 ignore the BOOT0 pin. Host tests: `options`, `options_v3`.

## RTC and supply monitor

`hal::rtc<mcu::rtc>` (`<hal/platform/rtc.hpp>`) keeps the date and time, an alarm and
backup registers on every F, G, H and L family. All but F1, F03x, F04x and F05x also
have a wakeup timer, which runs on in stop and standby:

```cpp
using rtc  = hal::rtc<mcu::rtc>;                     // LSE; {.source = hal::rtc_source::lsi}
using tick = hal::rtc_wakeup_irq<rtc>;               // a component; tick::irq in hal::interrupts
rtc::init(2000 * ms);
rtc::wakeup(5000 * ms, 10 * ms);                     // every 5 s; 0 ms: off
cib::extend<hal::rtc_wakeup<rtc>>([] { sample(); }); // or poll rtc::wakeup_fired()
```

Periods go up to 131072 s: steps of 0.5 ms below 32 s, whole seconds above.

`hal::pvd<mcu::pwr, {.level = 6}>` (`<hal/platform/power.hpp>`) watches the supply:
`low()`, and as a component `hal::supply_low` when it falls under the level (the
datasheet's VPVD0 to VPVD7). F0x0, L0x0, G030, G050, G070 and G0B0 have none.

```cpp
using brownout = hal::pvd<mcu::pwr, {.level = 6}>;   // F4: 2.8 V
brownout::enable();
cib::extend<hal::supply_low>([] { save(); });
```

Host tests: `rtc`, `pvd`.

## Tamper pins

`hal::tamper<G, N, C>` (`<hal/platform/tamp.hpp>`) watches a pin (F1 to L4: PC13 is number
1) for a case being opened, also while only the backup battery runs. Tampering erases the
backup registers. `G` is `mcu::tamp` on G0, G4, H5, H7A3 and L5, `mcu::bkp` on F1, and
`mcu::rtc` on the others.

```cpp
// a case switch to ground that opens
using lid = hal::tamper<mcu::rtc, 1, {.active_high = true, .samples = 8}>;
rtc::init(2000 * ms);                                   // first (not on F1)
lid::enable();
if (lid::take()) { report(); }                          // opened while the device was off
cib::extend<hal::tamper_detected<1>>([] { report(); }); // a component; lid::irq in hal::interrupts
```

- `.samples` 2, 4 or 8 wants the level held for that many 1/128 s, through the pin's own
  pull-up, and reports it again for as long as it lasts. 0 (F1, F2: always) takes one edge
  and has no pull-up: fit a resistor. All filtered pins share one setting.
- `.keep_backups` leaves the backup registers alone (F7, G, H, L0, L4, L5).
- On F1, call `enable()` again after `take()` before writing backup registers.
- L412, L422, L4P5, L4Q5 (no TAMP in the part data) and H7R/S aren't supported.

Host test: `tamper`.

## Backup SRAM

`hal::backup_sram<mcu::pwr>` (`<hal/platform/power.hpp>`) is the RAM that a backup
battery (VBAT) keeps: 4 KB on F2, F405 to F479, F7 and H7, 2 or 4 KB on H5, 2 KB on U5.
Other parts have none, and it does not compile there.

```cpp
using ram = hal::backup_sram<mcu::pwr>;
ram::enable();
while (not ram::ready()) {} // before standby or losing power
auto &saved = *reinterpret_cast<settings *>(ram::data().data());
```

It holds random bytes after the first power-up: keep a magic number or a CRC with the
data. Keep the data aligned. On H7 clean the data cache after writing, and write whole
words: the memory's ECC may hold back a part of one until the next write. On U5 it is
kept only when the core runs from the LDO. For a few words on any other part, use the
RTC's `backup()` or `hal::tamp`. Host test: `backup_sram`.

## Pin interrupts

`hal::pin_irq<Pin, Edge>` (`<hal/platform/exti.hpp>`) is a pin's EXTI line:
`enable()`, `disable()`, and `wait(timeout)` to poll it (0 ms only looks). As
a cib component with its `irq` in `hal::interrupts` it calls
`hal::gpio_changed<press::pin_t>` on each edge instead; one such component per
vector (F4's lines 10 to 15 share one). One pin
per line number (PA13 and PC13 share line 13). The stm32
subproject names the EXTICR block (AFIO, SBS or SYSCFG) `mcu::exticr`.

```cpp
constexpr hal::pin<mcu::gpioc, 13> button{};
using press = hal::pin_irq<button, hal::Edge::falling>;
press::enable();
if (press::wait(0 * ms)) { /* pressed since the last look */ }
```

## SD card

`hal::sd_card<G, KernelHz, Dma>` (`<hal/platform/sd.hpp>`) is a `hal::block_device` on SDIO
or SDMMC. Without a `Dma` it is polled, 8 MHz, a command a block. With one a whole span is
one command at up to 25 MHz and the CPU is free meanwhile; the card is then a cib component
with an `irq` for `hal::interrupts`:

```cpp
using card = hal::sd_card<mcu::sdio, 0, hal::dma<mcu::dma2, 3, 4>>;  // F2, F4, F7
// F1, L1: hal::dma<mcu::dma2, 4>; L4: hal::dma<mcu::dma2, 4, 7>; L4+, L5, H5, H7: hal::sd_idma
alignas(4) std::array<std::byte, 4096> buffer;   // not word aligned: polled after all
card::read(0, buffer) | hal::timeout_after(500 * ms);
```

With the Cortex-M7's data cache on (F7, H7), clean the span before `write` and invalidate it
around `read`. On H7 SDMMC1 reaches only the AXI SRAM. Host test: `sd`.

## QSPI flash

`hal::qspi<G, C, Dma>` (`<hal/platform/qspi.hpp>`) is a `hal::qspi_bus` on QUADSPI or
OCTOSPI: `transfer()` is polled and `map()` makes the flash readable as memory. With a `Dma`
it also has `read(cmd, rx)` and `write(cmd, tx)`, senders that leave the CPU free; it is then
a cib component with an `irq` for `hal::interrupts`.

| Part | `Dma` |
|---|---|
| F4, F7 | `hal::dma<mcu::dma2, 7, 3>` |
| G4 | `hal::dma<mcu::dma1, 1, 40>`, any channel |
| L4 | `hal::dma<mcu::dma1, 5, 5>` or `hal::dma<mcu::dma2, 7, 3>` |
| L4+, L5 | `hal::dma<mcu::dma1, 1, 40>`, `41` on L5, any channel |
| H5 | `hal::dma<mcu::gpdma1, 0, 57>`, any channel |
| H7 | `hal::dma<mcu::mdma, 0, 22>`, any channel; OCTOSPI2: `32` |

On F412, F413, F446, F469 and F479 no other DMA2 stream may serve an APB2 peripheral at the
same time (ES0305). With the Cortex-M7's data cache on, clean the span before `write` and
invalidate it around `read`. Host tests: `qspi`, `qspi_dma`.

## LIN

`hal::lin<G, C>` (`<hal/platform/lin.hpp>`) is a LIN 2.x commander on a USART with LIN mode,
every F, G, H and L family: `send(frame)` and `request(id, size)` are senders.
`hal::lin<G, C, Handler>` is a responder; its Handler answers or takes frames by identifier.
It needs a LIN transceiver, which gives the USART its own bytes back: without one nothing ever
completes. A cib component; list its `irq` in `hal::interrupts`. Host test: `lin`.

```cpp
using bus = hal::lin<mcu::usart1>;                       // 19200 baud
bus::send({.id = 0x10, .size = 1, .data = {level}});
bus::request(0x11, 2) | hal::timeout_after(10 * ms);     // nobody there: Error::timeout
```

## ADC stream

`hal::adc_scan<G, {channels, rate, order, frames}, Handler, Dma>` scans
`order` on every TIM3 update (TRGO; TIM2 on L0 and L41x to L44x) into a circular DMA buffer and calls
`Handler::consume(half)` for each finished half, on every F, G, H (not H7R, H7S) and
L family: ADC1 on F1, ADC1 and ADC2 on H5, H72x, H73x, H7A3 and H7B, every ADC on the
others. F0, G0 and L0 convert from the lowest channel to the highest, so `order` has to be
sorted. A cib component; list its `irq` in `hal::interrupts`. Host tests: `adc`, `adc_v3`,
`adc_upper`, `adc_scan`.

ADCs that scan at once share that one timer: give them the same `rate`, and `stop()` of
one stops both. On F303 the DMA channels are fixed: ADC1 `hal::dma<mcu::dma1, 1>`, ADC2,
ADC3 and ADC4 `hal::dma<mcu::dma2, 1>`, `5` and `2`.

```cpp
struct pots { static void consume(std::span<hal::frame<std::uint16_t, 2> const>); };
using scan = hal::adc_scan<mcu::adc1, {.channels = 2, .rate = 100 * Hz, .order = {0, 1}},
                           pots, hal::dma<mcu::dma2, 0, 0>>;   // F0, F1, F3, L0, L1, L4: hal::dma<mcu::dma1, 1>
// G0, G4, L4+, L5: hal::dma<mcu::dma1, 1, 5>; H7: hal::dma<mcu::dma1, 0, 9>;
// H5: hal::dma<mcu::gpdma1, 0, 0>: any channel or stream with the ADC's request
scan::start();
```

Every channel is sampled as long as the ADC can, right for any source.
`.sample_ns` in `adc_config` or the scan's settings asks for less, rounded up to what the
ADC has; the datasheet's RAIN table says what a source needs.

`hal::adc<G>::inject(channel, timeout)` gets one reading while a scan runs (not on F0, G0,
L0, which can't); on H7 only of a channel the scan has.

`hal::adc_watchdog<G, {.low, .high, .channel}>` calls the
`hal::adc_out_of_range<adc_watchdog<...>>` service for every code outside its limits;
`enable()` it before the scan's `start()`. Host test of these three: `adc_more`.

With the Cortex-M7's data cache on (F7, H7), invalidate the half at the start of
`consume`; on H7 keep the buffer out of the DTCM RAM.

## DAC stream

`hal::dac_wave<G, {channels, rate, frames}, Handler, Dma>`
(`<hal/platform/dac_wave.hpp>`) plays a circular DMA
buffer, one frame on every TIM6 update, and calls `Handler::render(half)` to
refill each half (every F, G, H and L part with this DAC and TIM6). Codes are 0 to 4095; with two channels both outputs
change at once. A cib component; list its `irq` in `hal::interrupts`. Host test:
`dac_wave`.

```cpp
struct tone { static void render(std::span<hal::frame<std::uint16_t, 1>>); };
using wave = hal::dac_wave<mcu::dac, {.rate = 48000 * Hz}, tone,
                           hal::dma<mcu::dma2, 3>>;   // F2, F4: hal::dma<mcu::dma1, 5, 7>
// L4: hal::dma<mcu::dma1, 3, 6>; H5: hal::dma<mcu::gpdma1, 0, 2>, any channel;
// ip::dac_wave_v1's reference lists every family's.
hal::pin<mcu::gpioa, 4>{}.analog();
wave::start();
```

The DMA does not see the Cortex-M7's data cache: with it on (F7, H7), clean the
half at the end of `render`, and on H7 keep the buffer out of the DTCM RAM.

## API reference

The headers carry Doxygen comments: in a stm32hal build directory,
`ninja docs` (Doxygen 1.18 or newer), then open `docs/reference/index.html`.
