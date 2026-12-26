// ADC1 on mock registers. Hooks play the hardware: calibration bits clear
// themselves, SWSTART ends a conversion at once with a code per channel.
#include <hal/platform/adc.hpp>

#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>
#include <type_traits>

using boost::ut::expect;
using boost::ut::operator""_test;
using groov::literals::operator""_r;
namespace hal = erworks::hal;
using namespace hal::units;

// src/time.cpp on the target; here the tick never moves.
namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

namespace {
using adc_t = hal::adc<mcu::adc1>;
constexpr adc_t adc{};

auto addr(auto reg) {
  return mock::address(mcu::adc1, reg);
}

constexpr std::uint32_t rstcal = 1U << 3U, cal = 1U << 2U, eoc = 1U << 1U;
constexpr std::uint32_t swstart = adc_t::f1 ? 1U << 22U : 1U << 30U;

void hardware() {
  mock::reset();
  mock::on_store[addr("cr2"_r)] = [](std::uint32_t &cr2) {
    if constexpr (adc_t::f1) {
      cr2 &= ~(rstcal | cal); // calibration done at once
    }
    if ((cr2 & swstart) != 0) {
      cr2                      &= ~swstart;
      mock::regs[addr("sr"_r)] |= eoc;
      mock::regs[addr("dr"_r)]  = 100 * (mock::regs[addr("sqr3"_r)] + 1);
    }
  };
}

// The stream's handler: keeps what each consume() got.
struct pots {
  static inline std::uint32_t calls = 0;
  static inline std::uint16_t first = 0, last = 0;

  static void consume(std::span<hal::frame<std::uint16_t, 3> const> half) {
    ++calls;
    first = half.front().ch[0];
    last  = half.back().ch[2];
  }
};
} // namespace

// A template, so that each family names only its own DMA.
template <bool F1>
void stream_tests() {
  if constexpr (not F1) {
    // Dependent on F1, so F1 never instantiates it (F4: ADC1 is DMA2 stream 0).
    using dma_t = std::conditional_t<F1, void, hal::dma<mcu::dma2, 0, 0>>;
    using scan  = hal::adc_scan<
      mcu::adc1,
      {
        .channels = 3, .rate = 100 * Hz, .order = {0, 17, 5},
                  .frames = 2
    },
      pots, dma_t>;
    static_assert(hal::adc_stream<scan>);
    auto const dma = [](auto r) {
      return mock::address(mcu::dma2, r);
    };
    auto const tim = [](auto r) {
      return mock::address(mcu::tim3, r);
    };

    "stream: sequence, TIM3 TRGO trigger, DMA circular from DR"_test = [&] {
      hardware();
      scan::start();
      expect(mock::regs[addr("sqr1"_r)] == 2U << 20U);
      expect(mock::regs[addr("sqr3"_r)] == (0U | 17U << 5U | 5U << 10U));
      expect((mock::regs[addr("cr1"_r)] & (1U << 8U)) != 0U); // SCAN
      auto const cr2 = mock::regs[addr("cr2"_r)];
      expect(((cr2 >> 24U) & 0xFU) == 8U);    // EXTSEL TIM3 TRGO
      expect(((cr2 >> 28U) & 3U) == 1U);      // EXTEN rising
      expect((cr2 & (3U << 8U)) == 3U << 8U); // DMA, DDS
      expect(mock::regs[dma("s0par"_r)] == addr("dr"_r));
      expect(mock::regs[dma("s0ndtr"_r)] == 12U); // 2 halves x 2 scans x 3
      // Channel 0, 16-bit both sides, memory increment, circular, to memory,
      // TCIE, HTIE, enabled.
      expect(mock::regs[dma("s0cr"_r)] ==
             (1U << 13U | 1U << 11U | 1U << 10U | 1U << 8U | 1U << 4U |
              1U << 3U | 1U));
      expect(mock::regs[tim("cr2"_r)] == 0x20U); // TRGO on update
      expect(mock::regs[tim("cr1"_r)] == 1U);
    };

    "stream: each finished half goes to consume"_test = [&] {
      hardware();
      pots::calls = 0;
      scan::start();
      for (std::uint16_t i = 0; i < scan::buffer.size(); ++i) {
        scan::buffer[i].ch = {static_cast<std::uint16_t>(10 * i), 0,
                              static_cast<std::uint16_t>(10 * i + 2)};
      }
      mock::regs[dma("lisr"_r)] = 0x10U; // stream 0 HTIF
      scan::on_half();
      expect(pots::calls == 1U and pots::first == 0U and pots::last == 12U);
      mock::regs[dma("lisr"_r)] = 0x20U; // TCIF
      scan::on_half();
      expect(pots::calls == 2U and pots::first == 20U and pots::last == 32U);
      scan::stop();
      expect(mock::regs[tim("cr1"_r)] == 0U);
      expect(mock::regs[addr("cr2"_r)] == 0U); // ADON too: no half sequence
      expect(not scan::running());
    };
  } else {
    using dma_t = std::conditional_t<F1, hal::dma<mcu::dma1, 1>, void>;
    using scan  = hal::adc_scan<
      mcu::adc1,
      {
        .channels = 3, .rate = 100 * Hz, .order = {0, 17, 5},
                  .frames = 2
    },
      pots, dma_t>;
    static_assert(hal::adc_stream<scan>);
    auto const dma = [](auto r) {
      return mock::address(mcu::dma1, r);
    };

    "stream on F1: TIM3 TRGO, circular DMA1 channel 1"_test = [&] {
      hardware();
      mock::regs[addr("sr"_r)] = 0x3FU;
      expect(adc_t::init().has_value()); // on already: starts all the same
      scan::start();
      expect(scan::running());
      expect(mock::regs[addr("sr"_r)] == 0U);
      expect(mock::regs[addr("sqr1"_r)] == 2U << 20U);
      expect(mock::regs[addr("sqr3"_r)] == (0U | 17U << 5U | 5U << 10U));
      expect((mock::regs[addr("cr1"_r)] & (1U << 8U)) != 0U); // SCAN
      auto const cr2 = mock::regs[addr("cr2"_r)];
      expect(((cr2 >> 17U) & 7U) == 4U);                  // EXTSEL TIM3 TRGO
      expect((cr2 & (1U << 20U)) != 0U);                  // EXTTRIG
      expect((cr2 & (1U << 8U | 1U)) == (1U << 8U | 1U)); // DMA, ADON
      expect(mock::regs[dma("cpar1"_r)] == addr("dr"_r));
      expect(mock::regs[dma("cndtr1"_r)] == 12U);
      // 16 bits both sides, MINC, CIRC, HTIE, TCIE, EN; from the peripheral.
      expect(mock::regs[dma("ccr1"_r)] == 0x5A7U);
      expect(mock::regs[mock::address(mcu::tim3, "cr2"_r)] == 0x20U);
      expect(mock::regs[mock::address(mcu::tim3, "cr1"_r)] == 1U);
    };

    "stream on F1: halves to consume, everything off after stop"_test = [&] {
      hardware();
      pots::calls = 0;
      scan::start();
      for (std::uint16_t i = 0; i < scan::buffer.size(); ++i) {
        scan::buffer[i].ch = {static_cast<std::uint16_t>(10 * i), 0,
                              static_cast<std::uint16_t>(10 * i + 2)};
      }
      mock::regs[dma("isr"_r)] = 4U; // HTIF1
      scan::on_half();
      expect(pots::calls == 1U and pots::first == 0U and pots::last == 12U);
      mock::regs[dma("isr"_r)] = 2U; // TCIF1
      scan::on_half();
      expect(pots::calls == 2U and pots::first == 20U and pots::last == 32U);
      scan::stop();
      expect(not scan::running());
      expect(mock::regs[mock::address(mcu::tim3, "cr1"_r)] == 0U);
      expect(mock::regs[addr("cr2"_r)] == 0U);
      // Single conversions work again.
      expect(adc_t::init().has_value());
      expect(adc.read(4, 2 * ms) == std::uint16_t{500});
      expect(mock::regs[addr("sqr1"_r)] == 0U);
    };

    "stream on F1: a calibration that never ends leaves it off"_test = [&] {
      mock::reset();
      mock::on_load[addr("cr2"_r)] = [](std::uint32_t &) {
        hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
      };
      scan::start();
      expect(not scan::running());
    };
  }
}

auto main() -> int {
  stream_tests<adc_t::f1>();

  "init sets the prescaler, sample times and calibrates"_test = [] {
    hardware();
    expect(adc_t::init().has_value());
    expect(adc_t::adcclk <= (adc_t::f1 ? 14'000'000U : 36'000'000U));
    expect(mock::regs[addr("smpr2"_r)] == 0x3FFF'FFFFU);
    expect((mock::regs[addr("cr2"_r)] & 1U) == 1U); // ADON
    if constexpr (adc_t::f1) {
      auto const cfgr = mock::regs[mock::address(mcu::rcc, "cfgr"_r)];
      expect(((cfgr >> 14U) & 3U) == adc_t::adcpre);
      expect(((mock::regs[addr("cr2"_r)] >> 17U) & 7U) ==
             7U); // EXTSEL: SWSTART
      // Calibration ran: RSTCAL then CAL were written.
      bool rst = false, run = false;
      for (auto const &a : mock::log) {
        if (a.store and a.address == addr("cr2"_r)) {
          rst = rst or (a.value & rstcal) != 0;
          run = run or (rst and (a.value & cal) != 0);
        }
      }
      expect(rst and run);
    }
  };

  "convert reads the channel the sequence names"_test = [] {
    hardware();
    expect(adc_t::init().has_value());
    auto const v = adc.read(4, 2 * ms);
    expect(v.has_value() and *v == 500U);
    expect(mock::regs[addr("sqr3"_r)] == 4U);
    auto const mv = adc.read_millivolts(0, 2 * ms); // code 100 of 4096
    expect(mv.has_value() and mv->numerical_value_in(mV) == 81U);
  };
}
