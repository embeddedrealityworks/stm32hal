// DMA on mock registers: an ADC1 scan (F1, F4) and an SPI write through a
// DMA channel (F1, F3) or stream (F4). A hook plays the controller: enabling
// the channel sets its transfer-complete flag (or the error flag) at once.
#include <hal/platform/adc.hpp>
#include <hal/platform/spi.hpp>

#include "run.hpp"

#include <boost/ut.hpp>

#include <array>
#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
using namespace hal::units;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

// The spellings of a vector shared by channels: a list, or its ends.
using hal::detail::serves_channel;
constexpr auto g0 = "dma1_channel4_5_6_7_dmamux_dma2_channel1_2_3_4_5";
static_assert(serves_channel("dma1_channel2_3", "dma1", 3) and
              not serves_channel("dma1_channel2_3", "dma1", 1) and
              not serves_channel("dma1_channel2_3", "dma2", 2));
static_assert(serves_channel(g0, "dma1", 7) and
              serves_channel(g0, "dma2", 1) and
              not serves_channel(g0, "dma1", 1) and
              not serves_channel(g0, "dma2", 6));
static_assert(serves_channel("dma1_channel4_7", "dma1", 6) and
              serves_channel("dmamux_dma1_channel4_5", "dma1", 5) and
              serves_channel("dma1_ch1_irq", "dma1", 1) and
              not serves_channel("dmamux1_ovr", "dma1", 1));

namespace {
constexpr bool streams = hal::detail::has_reg<"dma", "s0cr", mcu::dma1>;

// The request table: F1/F3 SPI2 TX channel 5, SPI1 TX 3, ADC1 1; F4 SPI2 TX
// DMA1 stream 4 channel 0, ADC1 DMA2 stream 0 channel 0.
template <bool Streams, bool Spi2>
struct pick;

template <>
struct pick<true, true> {
  static constexpr auto spi = mcu::spi2;
  using tx                  = hal::dma<mcu::dma1, 4, 0>;
  using scan                = hal::dma<mcu::dma2, 0, 0>;
};

template <>
struct pick<false, true> {
  static constexpr auto spi = mcu::spi2;
  using tx                  = hal::dma<mcu::dma1, 5>;
  using scan                = hal::dma<mcu::dma1, 1>;
};

template <>
struct pick<false, false> {
  static constexpr auto spi = mcu::spi1;
  using tx                  = hal::dma<mcu::dma1, 3>;
  using scan                = hal::dma<mcu::dma1, 1>;
};

using p = pick<streams, hal::detail::group<mcu::spi2>>;

// Register names, channel (CCRx) or stream (SxCR) kind.
template <typename D>
constexpr auto ctl() {
  if constexpr (requires { D::ccr; }) {
    return D::ccr;
  } else {
    return D::cr;
  }
}

template <typename D>
constexpr auto count() {
  if constexpr (requires { D::cndtr; }) {
    return D::cndtr;
  } else {
    return D::ndtr;
  }
}

template <typename D>
constexpr auto periph() {
  if constexpr (requires { D::cpar; }) {
    return D::cpar;
  } else {
    return D::par;
  }
}

template <typename D>
constexpr auto isr() {
  if constexpr (not streams) {
    return stdx::ct_string{"isr"};
  } else if constexpr (D::high) {
    return stdx::ct_string{"hisr"};
  } else {
    return stdx::ct_string{"lisr"};
  }
}

template <typename D, stdx::ct_string R>
auto at() -> std::uintptr_t {
  return hal::detail::reg_address<"dma", R>(D::instance);
}

constexpr std::uint32_t tcif = streams ? 0x20U : 0x2U, teif = 0x8U;

// Enabling the channel raises flag at once.
template <typename D>
void finish_with(std::uint32_t flag) {
  mock::on_store[at<D, ctl<D>()>()] = [flag](std::uint32_t &v) {
    if ((v & 1U) != 0) {
      mock::regs[at<D, isr<D>()>()] |= flag << D::shift;
    }
  };
}

// The value of the first store to address a matching ok.
auto first_store(std::uintptr_t a, auto ok) -> std::uint32_t {
  for (auto const &e : mock::log) {
    if (e.store and e.address == a and ok(e.value)) {
      return e.value;
    }
  }
  return 0xDEAD'BEEFU;
}

auto nonzero = [](std::uint32_t v) {
  return v != 0;
};

// The channel's interrupt: a flag it has enabled.
auto channel_irq() -> bool {
  return (mock::regs[at<p::tx, ctl<p::tx>()>()] & p::tx::done_irq) != 0 and
         (mock::regs[at<p::tx, isr<p::tx>()>()] >> p::tx::shift &
          (tcif | teif)) != 0;
}
} // namespace

// A template: on F3 (ADC v3, no scan) the body is never instantiated.
template <typename P>
void scan_tests() {
#if !defined(HOST_FAMILY_F0)                                    // no ADC1
  if constexpr (hal::detail::has_reg<"adc", "sr", mcu::adc1>) { // adc_v1
    using adc_t    = hal::adc<mcu::adc1, hal::adc_config{}, typename P::scan>;
    auto const adc = [](auto r) {
      return mock::address(mcu::adc1, r);
    };

    "ADC scan: the sequence in SQR1-3, 16-bit DMA from DR, back to single"_test =
      [&] {
        mock::reset();
        finish_with<typename P::scan>(tcif);
        std::array<std::uint8_t, 8> const ch{1, 2, 3, 4, 5, 6, 7, 17};
        std::array<std::uint16_t, 8>      out{};
        expect(adc_t::scan(ch, out, 2 * ms).has_value());
        expect(first_store(adc("sqr1"_r), nonzero) ==
               7U << 20U); // L: 8 conversions
        expect(mock::regs[adc("sqr3"_r)] ==
               (1U | 2U << 5U | 3U << 10U | 4U << 15U | 5U << 20U | 6U << 25U));
        expect(mock::regs[adc("sqr2"_r)] == (7U | 17U << 5U));
        expect(first_store(at<typename P::scan, periph<typename P::scan>()>(),
                           nonzero) == adc("dr"_r));
        expect(first_store(at<typename P::scan, count<typename P::scan>()>(),
                           nonzero) == 8U);
        // To memory, increment, 16 bits both sides.
        auto const want = streams ? (1U << 13U | 1U << 11U | 1U << 10U | 1U)
                                  : (1U << 10U | 1U << 8U | 1U << 7U | 1U);
        expect(first_store(at<typename P::scan, ctl<typename P::scan>()>(),
                           nonzero) == want);
        expect((mock::regs[adc("cr1"_r)] & (1U << 8U)) == 0U); // SCAN off
        expect((mock::regs[adc("cr2"_r)] & (1U << 8U)) == 0U); // DMA off
        expect(mock::regs[adc("sqr1"_r)] == 0U);
      };

    "ADC scan: sizes must match"_test = [] {
      mock::reset();
      std::array<std::uint8_t, 2> const ch{0, 1};
      std::array<std::uint16_t, 3>      out{};
      auto const                        r = adc_t::scan(ch, out, 2 * ms);
      expect(not r and r.error() == hal::Error::bus);
    };
  }
#endif
}

auto main() -> int {
  using spi_t = hal::spi_controller<p::spi, hal::spi_config{}, p::tx>;
  constexpr spi_t bus{};
  auto const      sr = mock::address(p::spi, "sr"_r);

  "SPI write: DMA to DR, TXDMAEN around it, no CPU writes"_test = [&] {
    mock::reset();
    finish_with<p::tx>(tcif);
    mock::regs[sr] = 0x2; // TXE; RXNE and BSY clear
    std::array<std::byte, 5> const tx{};
    expect(run(bus.write(tx), channel_irq, [] {
             spi_t::on_dma_irq();
           }).ok());

    auto const dr = mock::address(p::spi, "dr"_r);
    expect(first_store(at<p::tx, periph<p::tx>()>(), nonzero) == dr);
    expect(first_store(at<p::tx, count<p::tx>()>(), nonzero) == 5U);
    // To the peripheral, memory increment, 8 bits, its done interrupts,
    // enabled.
    auto const want = p::tx::done_irq | (streams ? (1U << 10U | 1U << 6U | 1U)
                                                 : (1U << 7U | 1U << 4U | 1U));
    expect(first_store(at<p::tx, ctl<p::tx>()>(), nonzero) == want);
    auto const cr2 = mock::address(p::spi, "cr2"_r);
    expect(first_store(cr2, [](std::uint32_t v) {
             return (v & 2U) != 0;
           }) != 0xDEAD'BEEFU);
    expect((mock::regs[cr2] & 2U) == 0U);                // TXDMAEN off again
    expect(mock::regs[at<p::tx, ctl<p::tx>()>()] == 0U); // channel off
    expect(first_store(dr, [](std::uint32_t) {
             return true;
           }) == 0xDEAD'BEEFU);
  };

  "SPI write past 65535 bytes: a second DMA transfer"_test = [&] {
    mock::reset();
    finish_with<p::tx>(tcif);
    mock::regs[sr] = 0x2;
    static std::array<std::byte, 65540> const tx{};
    expect(run(bus.write(tx), channel_irq, [] {
             spi_t::on_dma_irq();
           }).ok());
    auto const count_at = at<p::tx, count<p::tx>()>();
    expect(first_store(count_at, nonzero) == 65535U and
           mock::regs[count_at] == 5U);
  };

  "SPI read: no DMA"_test = [&] {
    mock::reset();
    mock::regs[sr] = 0x2;
    std::array<std::byte, 1> rx{};
    outcome                  out;
    start(bus.read(rx), out);
    mock::regs[sr] |= 1U; // RXNE, until DR is read
    mock::on_load[mock::address(p::spi, "dr"_r)] = [&](std::uint32_t &) {
      mock::regs[sr] &= ~1U;
    };
    spi_t::on_rxne_irq();
    expect(out.ok());
    expect(mock::regs[at<p::tx, ctl<p::tx>()>()] == 0U);
  };

  "a DMA transfer error is a bus error"_test = [&] {
    mock::reset();
    finish_with<p::tx>(teif);
    mock::regs[sr] = 0x2;
    std::array<std::byte, 2> const tx{};
    expect(run(bus.write(tx), channel_irq, [] {
             spi_t::on_dma_irq();
           }).error == hal::Error::bus);
    expect(mock::regs[at<p::tx, ctl<p::tx>()>()] == 0U);
  };

  scan_tests<p>();
}
