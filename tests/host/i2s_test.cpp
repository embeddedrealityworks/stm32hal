// I2S out on mock registers (F4: SPI2, DMA1 stream 4 channel 0): the clock
// search, start() (PLLI2S, I2SCFGR, I2SPR, both halves rendered and put in
// wire order, circular DMA), and the interrupt rendering the finished half.
#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
constexpr auto within = [](hal::detail::i2s_clock c, std::uint32_t rate) {
  auto const e = c.hz > rate ? c.hz - rate : rate - c.hz;
  return c.hz != 0 and e * 1000 <= rate and c.n >= 50 and c.n <= 432 and
         c.r >= 2 and c.r <= 7 and c.div >= 2;
};
// 1 MHz in (8 MHz HSE / PLLM 8, the NUCLEO-F411RE file).
static_assert(within(hal::detail::i2s_divider(1'000'000, 48000, 256), 48000));
static_assert(within(hal::detail::i2s_divider(1'000'000, 44100, 256), 44100));
static_assert(within(hal::detail::i2s_divider(1'000'000, 96000, 64), 96000));
static_assert(within(hal::detail::i2s_divider(1'000'000, 8000, 32), 8000));
// RM0383's table entry (N 258, R 3, 2 x 3 + 1) is 47.991 kHz; ours is at least
// as close.
static_assert([] {
  auto const hz = hal::detail::i2s_divider(1'000'000, 48000, 256).hz;
  return (hz > 48000 ? hz - 48000 : 48000 - hz) <= 9;
}());
static_assert(hal::detail::i2s_divider(1'000'000, 10, 256).hz ==
              0); // prescaler past 511
// PLLI2S from the board file: 16 / 16 * 258 / 3 = 86 MHz, only divided here.
namespace clk = hal::detail::clk;
using base    = mcu::config::clocks;
using board =
  clk::tree<base::family,
            typename base::sysclk,
            clk::pll2<clk::hsi<0>, clk::m<16>, clk::n<258>, clk::r<3>>>;
constexpr auto fixed = hal::detail::i2s_clock_of<board, mcu::spi2>(48000, 256);
static_assert(fixed.n == 0 and fixed.div == 3 and fixed.odd and
              fixed.hz == 47991);

// Each render writes calls * 0x10000 + i (channel 0) and its negative (channel
// 1).
struct counter {
  static inline std::uint32_t calls = 0;

  static void render(std::span<hal::frame<std::int32_t, 2>> half) {
    ++calls;
    for (std::size_t i = 0; i < half.size(); ++i) {
      half[i].ch[0] = static_cast<std::int32_t>(calls << 16U | i);
      half[i].ch[1] = -half[i].ch[0];
    }
  }
};

using dma_t = hal::dma<mcu::dma1, 4, 0>;
using out =
  hal::audio_out<mcu::spi2,
                 {.rate = 48000 * Hz, .bits = 24, .mclk = false, .frames = 4},
                 counter,
                 dma_t>;
static_assert(hal::audio_port<out>);

auto rcc(auto r) {
  return mock::address(mcu::rcc, r);
}

auto spi(auto r) {
  return mock::address(mcu::spi2, r);
}

template <stdx::ct_string R>
auto dma() -> std::uintptr_t {
  return hal::detail::reg_address<"dma", R>(mcu::dma1);
}

// The sample as memory holds it after the swap: MSB halfword first.
constexpr auto wire(std::int32_t s) {
  auto const u = static_cast<std::uint32_t>(s);
  return static_cast<std::int32_t>(u << 16U | u >> 16U);
}

void start() {
  mock::reset();
  counter::calls              = 0;
  mock::on_store[rcc("cr"_r)] = [](std::uint32_t &cr) { // PLLI2SON -> PLLI2SRDY
    cr = (cr & (1U << 26U)) != 0 ? cr | 1U << 27U : cr & ~(1U << 27U);
  };
  out::start();
}
} // namespace

auto main() -> int {
  "start: PLLI2S, controller transmit, 24 bits in 32-bit channels, I2S on"_test =
    [] {
      start();
      constexpr auto c = out::clock;
      expect(mock::regs[rcc("plli2scfgr"_r)] ==
             (c.r << 28U | c.n << 6U |
              hal::detail::pll_m<mcu::config::clocks, mcu::spi2>()));
      expect((mock::regs[rcc("cr"_r)] & (1U << 27U)) != 0U);
      // I2SMOD, I2SE, I2SCFG 10, Philips, DATLEN 01, CHLEN.
      expect(mock::regs[spi("i2scfgr"_r)] ==
             (1U << 11U | 1U << 10U | 2U << 8U | 1U << 1U | 1U));
      expect(mock::regs[spi("i2spr"_r)] ==
             (c.div | (c.odd ? 1U << 8U : 0U)));     // no MCKOE
      expect((mock::regs[spi("cr2"_r)] & 2U) != 0U); // TXDMAEN
    };

  "start: both halves rendered in wire order, circular DMA from them"_test =
    [] {
      start();
      expect(counter::calls == 2U);
      expect(out::buffer[0].ch[0] == wire(1 << 16));
      expect(out::buffer[1].ch[1] == wire(-((1 << 16) | 1)));
      expect(out::buffer[4].ch[0] == wire(2 << 16));
      expect(mock::regs[dma<"s4par">()] == spi("dr"_r));
      expect(mock::regs[dma<"s4ndtr">()] ==
             32U); // 8 frames x 2 channels x 2 halfwords
      // Channel 0, 16-bit both sides, memory increment, circular, to the
      // peripheral, TCIE, HTIE, enabled.
      expect(mock::regs[dma<"s4cr">()] ==
             (1U << 13U | 1U << 11U | 1U << 10U | 1U << 8U | 1U << 6U |
              1U << 4U | 1U << 3U | 1U));
      expect(out::running());
    };

  "interrupt: HTIF renders the first half, TCIF the second"_test = [] {
    start();
    mock::regs[dma<"hisr">()] = 0x10U; // stream 4 HTIF
    out::on_half();
    expect(counter::calls == 3U);
    expect(out::buffer[0].ch[0] == wire(3 << 16));
    expect(out::buffer[4].ch[0] == wire(2 << 16)); // second half untouched
    expect(mock::regs[dma<"hifcr">()] == 0x10U);

    mock::regs[dma<"hisr">()] = 0x20U; // TCIF
    out::on_half();
    expect(counter::calls == 4U);
    expect(out::buffer[4].ch[0] == wire(4 << 16));
    expect(out::buffer[0].ch[0] == wire(3 << 16));
  };

  "interrupt: a transfer error stops the stream, renders nothing"_test = [] {
    start();
    mock::regs[dma<"hisr">()] = 0x08U | 0x10U; // TEIF with HTIF
    out::on_half();
    expect(counter::calls == 2U);
    expect(mock::regs[dma<"s4cr">()] == 0U);
    expect(not out::running());
  };

  "stop: I2SE, DMA and TXDMAEN off"_test = [] {
    start();
    out::stop();
    expect((mock::regs[spi("i2scfgr"_r)] & (1U << 10U)) == 0U);
    expect((mock::regs[spi("cr2"_r)] & 2U) == 0U);
    expect(not out::running());
  };
}
