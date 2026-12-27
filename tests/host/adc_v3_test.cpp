// F3, G4 and L4 ADC (ISR/CR/CFGR) on mock registers, as ADC2 (L4+: ADC). Hooks
// play the hardware: calibration ends at once, ADEN sets ADRDY, ADSTART ends a
// conversion with a code per channel.
#include <hal/platform/adc.hpp>
#include <hal/platform/dma.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <span>
#include <string_view>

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
constexpr auto             G      = mcu::HOST_INSTANCE;
constexpr std::string_view family = mcu::config::mcu_family;
constexpr std::string_view line   = mcu::config::mcu_line;
constexpr bool             f3     = family == "f3";
// From ST's headers: EXTSEL's place, and the code of the timer's TRGO.
constexpr bool             tim2   = line == "l433";
constexpr std::uint32_t    extsel = family == "g4" ? 4U << 5U
                                    : tim2         ? 11U << 6U
                                                   : 4U << 6U;
constexpr auto             timer  = [] {
  if constexpr (tim2) {
    return mcu::tim2;
  } else {
    return mcu::tim3;
  }
}();

using adc_t = hal::adc<G>;
constexpr adc_t adc{};
static_assert(std::derived_from<adc_t, hal::ip::adc_v3<G, hal::adc_config{}>>);

auto addr(auto reg) {
  return mock::address(G, reg);
}

constexpr std::uint32_t aden = 1U << 0U, adstart = 1U << 2U, adcal = 1U << 31U;
constexpr std::uint32_t addis = 1U << 1U, adstp = 1U << 4U;
// F3: init() leaves CFGR.JQM set for inject().
constexpr std::uint32_t jqm   = f3 ? 1U << 21U : 0U;
constexpr std::uint32_t adrdy = 1U << 0U, eoc = 1U << 2U;

void hardware() {
  mock::reset();
  mock::on_store[addr("cr"_r)] = [](std::uint32_t &cr) {
    cr &= ~adcal; // calibration done at once
    if ((cr & aden) != 0) {
      mock::regs[addr("isr"_r)] |= adrdy;
    }
    if ((cr & addis) != 0) {
      cr &= ~(aden | addis);
    }
    if ((cr & adstp) != 0) {
      cr &= ~(adstart | adstp);
    }
    if ((cr & adstart) != 0 and
        (mock::regs[addr("cfgr"_r)] & 3U << 10U) == 0) { // EXTEN off: at once
      cr                        &= ~adstart;
      mock::regs[addr("isr"_r)] |= eoc;
      mock::regs[addr("dr"_r)] =
        100 * ((mock::regs[addr("sqr1"_r)] >> 6U) & 0x1FU);
    }
  };
}

// The stream's handler: keeps what each consume() got.
struct pots {
  static inline std::uint32_t calls = 0;
  static inline std::uint16_t first = 0, last = 0;

  static void consume(std::span<hal::frame<std::uint16_t, 6> const> half) {
    ++calls;
    first = half.front().ch[0];
    last  = half.back().ch[5];
  }
};

using scan = hal::adc_scan<
  G,
  {
    .channels = 6, .rate = 100 * Hz, .order = {1, 2, 3, 4, 5, 18},
              .frames = 2
},
  pots,
  hal::dma<mcu::dma2, 1, family == "g4" ? 36 : 0>>;
static_assert(hal::adc_stream<scan>);

auto dma(auto reg) {
  return mock::address(mcu::dma2, reg);
}
} // namespace

auto main() -> int {
  "stream: sequence over two registers, the timer's TRGO, circular DMA"_test =
    [] {
      hardware();
      expect(adc_t::init().has_value()); // on already: starts all the same
      mock::log.clear();
      scan::start();
      expect(scan::running());
      expect(mock::regs[addr("sqr1"_r)] ==
             (5U | 1U << 6U | 2U << 12U | 3U << 18U | 4U << 24U));
      expect(mock::regs[addr("sqr2"_r)] == (5U | 18U << 6U));
      expect(mock::regs[addr("sqr3"_r)] == 0U);
      // DMAEN, DMACFG, EXTSEL, EXTEN rising.
      expect(mock::regs[addr("cfgr"_r)] == (jqm | 3U | extsel | 1U << 10U));
      expect((mock::regs[addr("cr"_r)] & 0x1FU) == (aden | adstart));
      expect(mock::regs[dma("cpar1"_r)] == addr("dr"_r));
      expect(mock::regs[dma("cndtr1"_r)] == 24U); // 2 halves x 2 scans x 6
      // 16 bits both sides, MINC, CIRC, HTIE, TCIE, EN; from the peripheral.
      expect(mock::regs[dma("ccr1"_r)] == 0x5A7U);
      expect(mock::regs[mock::address(timer, "cr2"_r)] == 0x20U);
      // The ADC was off before its calibration, and CFGR written before
      // ADSTART.
      bool off = false, calibrated_off = false, set_up = false;
      for (auto const &a : mock::log) {
        if (a.store and a.address == addr("cr"_r)) {
          off            = off or (a.value & addis) != 0;
          calibrated_off = calibrated_off or (off and (a.value & adcal) != 0);
          expect((a.value & adstart) == 0U or set_up);
        } else if (a.store and a.address == addr("cfgr"_r)) {
          set_up = (a.value & 1U) != 0;
        }
      }
      expect(calibrated_off);
    };

  "stream: halves to consume, everything off after stop"_test = [] {
    hardware();
    pots::calls = 0;
    scan::start();
    for (std::uint16_t i = 0; i < scan::buffer.size(); ++i) {
      scan::buffer[i].ch[0] = static_cast<std::uint16_t>(10 * i);
      scan::buffer[i].ch[5] = static_cast<std::uint16_t>(10 * i + 5);
    }
    mock::regs[dma("isr"_r)] = 4U; // HTIF1
    scan::on_half();
    expect(pots::calls == 1U and pots::first == 0U and pots::last == 15U);
    mock::regs[dma("isr"_r)] = 2U; // TCIF1
    scan::on_half();
    expect(pots::calls == 2U and pots::first == 20U and pots::last == 35U);
    scan::stop();
    expect(not scan::running());
    expect(mock::regs[mock::address(timer, "cr1"_r)] == 0U);
    expect((mock::regs[addr("cr"_r)] & 0x1FU) == 0U);
    expect(mock::regs[addr("cfgr"_r)] == jqm);
    // Single conversions work again.
    expect(adc_t::init().has_value());
    expect(adc.read(1, 2 * ms) == std::uint16_t{100});
  };

  "stream: a calibration that never ends leaves it off"_test = [] {
    mock::reset();
    mock::on_load[addr("cr"_r)] = [](std::uint32_t &) {
      hal::detail::ms_ticks = hal::detail::ms_ticks + 1;
    };
    scan::start();
    expect(not scan::running());
  };

  "init: clock mode, regulator on, calibrated, sample times, enabled"_test =
    [] {
      hardware();
      expect(adc_t::init().has_value());
      auto const ccr = mock::regs[mock::address(mcu::adc_common, "ccr"_r)];
      // CKMODE: HCLK / 2, or 4; ADVREGEN on, out of deep power-down.
      expect(((ccr >> 16U) & 3U) == (f3 ? 2U : 3U));
      expect(((mock::regs[addr("cr"_r)] >> 28U) & 3U) == 1U);
      expect(mock::regs[addr("smpr1"_r)] == 0x3FFF'FFF8U);
      expect(mock::regs[addr("smpr2"_r)] == 0x07FF'FFFFU);
      // ADVREGEN went through 00 before 01, and ADCAL ran before ADEN.
      bool through_zero = false, cal = false, cal_first = false;
      for (auto const &a : mock::log) {
        if (a.store and a.address == addr("cr"_r)) {
          through_zero = through_zero or ((a.value >> 28U) & 3U) == 0U;
          cal          = cal or (a.value & adcal) != 0;
          if ((a.value & aden) != 0 and not cal_first) {
            cal_first = cal;
          }
        }
      }
      expect(through_zero and cal and cal_first);
    };

  "convert: SQ1 is the channel, one conversion"_test = [] {
    hardware();
    expect(adc_t::init().has_value());
    auto const v = adc.read(1, 2 * ms); // PA4 is ADC2 channel 1
    expect(v.has_value() and *v == 100U);
    expect(mock::regs[addr("sqr1"_r)] == (1U << 6U)); // L = 0: one conversion
    auto const mv = adc.read_millivolts(5, 2 * ms);   // code 500 of 4096
    expect(mv.has_value() and mv->numerical_value_in(mV) == 403U);
  };
}
