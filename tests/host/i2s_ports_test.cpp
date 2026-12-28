// I2S in and out on mock registers, on every IP and DMA it comes with: the
// controller's prescaler from SYSCLK, PLLI2S or the SPI's kernel clock, a
// target, the other half of a port (I2SxEXT), and halves handed to the
// handler. Register bits from ST's headers. PLLI2S and output on it: i2s_test.
#include <hal/platform/audio.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <algorithm>
#include <cstdint>
#include <span>
#include <string_view>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
#if defined(HOST_FAMILY_G0)
constexpr auto port = mcu::spi1; // SPI2 has no I2S on most
#else
constexpr auto port = mcu::spi2;
#endif

template <auto G, stdx::ct_string P, stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::reg_address<P, R>(G)];
}

// The DMA of the family: its interrupt flags, peripheral address and count.
#if defined(HOST_FAMILY_F2) or defined(HOST_FAMILY_F4) or                      \
  defined(HOST_FAMILY_F7) or defined(HOST_FAMILY_H7)
using dma_t = hal::dma<mcu::dma1, 3, 0>;

void raise(bool tc) {
  reg<mcu::dma1, "dma", "lisr">() = (tc ? 0x20U : 0x10U) << dma_t::shift;
}

auto periph() {
  return reg<mcu::dma1, "dma", dma_t::par>();
}

auto count() {
  return reg<mcu::dma1, "dma", dma_t::ndtr>();
}

auto to_memory() {
  return (reg<mcu::dma1, "dma", dma_t::cr>() >> 6U & 3U) == 0U;
}
#elif defined(HOST_FAMILY_H5)
constexpr auto dma_g = mcu::gpdma1;
using dma_t          = hal::dma<dma_g, 0, 8>;

void raise(bool tc) {
  reg<dma_g, "gpdma", dma_t::sr>() = tc ? dma_t::tcf : dma_t::htf;
}
#else
using dma_t = hal::dma<mcu::dma1, 4>;

void raise(bool tc) {
  reg<mcu::dma1, "dma", "isr">() = (tc ? 2U : 4U) << dma_t::shift;
}

auto periph() {
  return reg<mcu::dma1, "dma", dma_t::cpar>();
}

auto count() {
  return reg<mcu::dma1, "dma", dma_t::cndtr>();
}

auto to_memory() {
  return (reg<mcu::dma1, "dma", dma_t::ccr>() >> 4U & 1U) == 0U;
}
#endif

struct sink {
  static inline int                         calls = 0;
  static inline hal::frame<std::int32_t, 2> first{};

  static void consume(std::span<hal::frame<std::int32_t, 2> const> half) {
    ++calls;
    first = half[0];
  }
};

struct source {
  static inline int calls = 0;

  static void render(std::span<hal::frame<std::int32_t, 2>> half) {
    ++calls;
    half[0].ch = {0x1234'5600, 0x2345'6700};
  }
};

struct sink16 {
  static inline hal::frame<std::int16_t, 2> first{};

  static void consume(std::span<hal::frame<std::int16_t, 2> const> half) {
    first = half[0];
  }
};

// 800 kHz of I2SCLK a step: exact from 8, 16, 64 and 72 MHz.
constexpr hal::audio_config wide{
  .rate = 12500 * Hz, .bits = 24, .mclk = false, .frames = 4};
constexpr hal::audio_config follower{
  .bits = 24, .role = hal::audio_role::target, .frames = 4};
constexpr hal::audio_config narrow{.rate   = 12500 * Hz,
                                   .bits   = 16,
                                   .format = hal::audio_format::left_justified,
                                   .mclk   = false,
                                   .frames = 4};

using in        = hal::audio_in<port, wide, sink, dma_t>;
using out       = hal::audio_out<port, wide, source, dma_t>;
using slave     = hal::audio_in<port, follower, sink, dma_t>;
using slave_out = hal::audio_out<port, follower, source, dma_t>;
using in16      = hal::audio_in<port, narrow, sink16, dma_t>;
static_assert(hal::audio_port<in> and hal::audio_port<out> and
              hal::audio_port<slave>);

template <auto G>
constexpr bool v2 = d::has_reg<"spi", "cfg1", G>;

void chip() {
  mock::reset();
  sink::calls = source::calls = 0;
  if constexpr (d::has_reg<"rcc", "plli2scfgr", mcu::rcc>) {
    auto const cr      = d::reg_address<"rcc", "cr">(mcu::rcc);
    mock::on_store[cr] = [](std::uint32_t &v) { // PLLI2SON -> PLLI2SRDY
      v = (v & (1U << 26U)) != 0 ? v | 1U << 27U : v & ~(1U << 27U);
    };
  }
}

// The port's registers: I2SCFG (0 to 3), and 2 x I2SDIV + ODD.
template <auto G>
void configured(std::uint32_t mode, std::uint32_t divider) {
  if constexpr (v2<G>) {
    // DATFMT, CHLEN, DATLEN 01, I2SCFG, I2SMOD.
    expect(reg<G, "spi", d::i2scfgr<G>>() ==
           ((divider & 1U) << 24U | divider / 2 << 16U | 1U << 14U | 1U << 10U |
            1U << 8U | mode << 1U | 1U));
    expect((reg<G, "spi", "cr1">() & 0x201U) == 0x201U); // SPE, CSTART
    expect(reg<G, "spi", "cfg1">() ==
           ((mode & 1U) != 0 ? 1U << 14U : 1U << 15U));
    expect(reg<G, "spi", "cr2">() == 0U);
  } else {
    // I2SMOD, I2SE, I2SCFG, DATLEN 01, CHLEN.
    expect(reg<G, "spi", "i2scfgr">() ==
           (1U << 11U | 1U << 10U | mode << 8U | 1U << 1U | 1U));
    expect((reg<G, "spi", "cr2">() & 3U) == ((mode & 1U) != 0 ? 1U : 2U));
    if (divider != 0) {
      expect(reg<G, "spi", "i2spr">() == (divider / 2 | (divider & 1U) << 8U));
    }
  }
}

// I2SCLK over 800 kHz, worked out here.
auto divider() -> std::uint32_t {
  if constexpr (v2<port>) {
    return hal::kernel_hz<port> / 800'000U;
  } else if constexpr (d::has_reg<"rcc", "plli2scfgr", mcu::rcc>) {
    return in::clock.div * 2 + (in::clock.odd ? 1U : 0U); // i2s_test has it
  } else if constexpr (d::has_field<"rcc", "dckcfgr", "i2ssrc", mcu::rcc>) {
    // F410: the PLL's R.
    return d::clk::source_hz<mcu::config::clocks, d::rcc_t>(
             d::clk::source::pll1_r) /
           800'000U;
  } else {
    return mcu::config::clocks::sysclk_hz / 800'000U;
  }
}

template <auto G>
void data_register(bool receive) {
#if not defined(HOST_FAMILY_H5)
  std::uint32_t const base = d::reg_address<"spi", "cr1">(G);
  expect(periph() == base + (v2<G> ? (receive ? 0x30U : 0x20U) : 0x0CU));
  // 8 frames of 2: samples, or halfwords.
  expect(count() == (v2<G> ? 16U : 32U));
  expect(to_memory() == receive);
#endif
}

template <auto G>
void other_half() {
  if constexpr (d::has_reg<"spi", "i2scfgr", G>) {
    "I2S2EXT: a target on SPI2's clock enable"_test = [] {
      chip();
      using ext = hal::audio_in<G, follower, sink, dma_t>;
      ext::start();
      expect(d::get<"rcc", "apb1enr", "spi2en">(mcu::rcc) == 1U);
      configured<G>(1, 0);
      expect(reg<G, "spi", "i2spr">() == 0U);
      expect(reg<mcu::spi2, "spi", "i2scfgr">() == 0U);
    };
  }
}
} // namespace

auto main() -> int {
  "in, controller: the prescaler, receive, DMA from the port"_test = [] {
    chip();
    in::start();
    configured<port>(3, divider());
    data_register<port>(true);
    expect(sink::calls == 0 and in::running());
    if constexpr (d::has_field<"rcc", "dckcfgr", "i2ssrc", mcu::rcc>) {
      expect((mock::regs[0x4002'3800 + 0x8C] >> 25U & 3U) == 0U); // PLLR
    }
  };

  "in: each finished half, samples in memory order"_test = [] {
    chip();
    in::start();
    constexpr bool     whole = v2<port>;
    std::int32_t const s     = whole ? 0x1234'5600 : 0x5600'1234;
    in::buffer[0].ch         = {s, 0};
    in::buffer[4].ch         = {0, s};
    raise(false);
    in::on_half();
    expect(sink::calls == 1 and sink::first.ch[0] == 0x1234'5600);
    raise(true);
    in::on_half();
    expect(sink::calls == 2 and sink::first.ch[1] == 0x1234'5600 and
           sink::first.ch[0] == 0);
  };

  "in, 16 bits left justified: half the clock, samples as they are"_test = [] {
    chip();
    in16::start();
    if constexpr (v2<port>) {
      expect(reg<port, "spi", d::i2scfgr<port>>() ==
             ((divider() * 2 & 1U) << 24U | divider() << 16U | 1U << 14U |
              1U << 4U | 3U << 1U | 1U));
    } else {
      expect(reg<port, "spi", "i2scfgr">() ==
             (1U << 11U | 1U << 10U | 3U << 8U | 1U << 4U));
    }
    in16::buffer[0].ch = {0x1234, -2};
    raise(false);
    in16::on_half();
    expect(sink16::first.ch[0] == 0x1234 and sink16::first.ch[1] == -2);
  };

  "out: both halves rendered first, transmit"_test = [] {
    chip();
    out::start();
    configured<port>(2, divider());
    data_register<port>(false);
    expect(source::calls == 2);
    expect(out::buffer[4].ch[0] == (v2<port> ? 0x1234'5600 : 0x5600'1234));
    raise(true);
    out::on_half();
    expect(source::calls == 3);
  };

  "target: no clock of its own"_test = [] {
    chip();
    slave::start();
    configured<port>(1, 0);
    if constexpr (d::has_reg<"rcc", "plli2scfgr", mcu::rcc>) {
      expect(reg<mcu::rcc, "rcc", "plli2scfgr">() == 0U);
    }
    chip();
    slave_out::start();
    configured<port>(0, 0);
  };

  "stop: port, requests and DMA off"_test = [] {
    chip();
    in::start();
    in::stop();
    expect(not in::running());
    if constexpr (v2<port>) {
      expect(reg<port, "spi", "cr1">() == 0U and
             reg<port, "spi", "cfg1">() == 0U);
    } else {
      expect((reg<port, "spi", "i2scfgr">() & 1U << 10U) == 0U);
      expect((reg<port, "spi", "cr2">() & 3U) == 0U);
    }
  };

  "a second port leaves the running PLLI2S alone"_test = [] {
    if constexpr (d::has_reg<"rcc", "plli2scfgr", mcu::rcc>) {
      chip();
      out::start();
      auto const cr = d::reg_address<"rcc", "cr">(mcu::rcc);
      mock::log.clear();
      in::start();
      expect(std::ranges::none_of(mock::log, [&](auto const &a) {
        return a.store and a.address == cr;
      }));
    }
  };

#if defined(HOST_FAMILY_F3) or defined(HOST_FAMILY_F4)
  other_half<mcu::i2s2ext>();
#endif
}
