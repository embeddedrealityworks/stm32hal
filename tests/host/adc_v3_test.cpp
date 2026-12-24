// F3 ADC (ISR/CR/CFGR) on mock registers, as ADC2. Hooks play the hardware:
// calibration ends at once, ADEN sets ADRDY, ADSTART ends a conversion with
// a code per channel.
#include <hal/platform/adc.hpp>

#include <boost/ut.hpp>

#include <cstdint>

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
using adc_t = hal::adc<mcu::adc2>;
constexpr adc_t adc{};
static_assert(
  std::derived_from<adc_t, hal::ip::adc_v3<mcu::adc2, hal::adc_config{}>>);

auto addr(auto reg) {
  return mock::address(mcu::adc2, reg);
}

constexpr std::uint32_t aden = 1U << 0U, adstart = 1U << 2U, adcal = 1U << 31U;
constexpr std::uint32_t adrdy = 1U << 0U, eoc = 1U << 2U;

void hardware() {
  mock::reset();
  mock::on_store[addr("cr"_r)] = [](std::uint32_t &cr) {
    cr &= ~adcal; // calibration done at once
    if ((cr & aden) != 0) {
      mock::regs[addr("isr"_r)] |= adrdy;
    }
    if ((cr & adstart) != 0) {
      cr                        &= ~adstart;
      mock::regs[addr("isr"_r)] |= eoc;
      mock::regs[addr("dr"_r)] =
        100 * ((mock::regs[addr("sqr1"_r)] >> 6U) & 0x1FU);
    }
  };
}
} // namespace

auto main() -> int {
  "init: clock mode, regulator on, calibrated, sample times, enabled"_test =
    [] {
      hardware();
      expect(adc_t::init().has_value());
      auto const ccr = mock::regs[mock::address(mcu::adc_common, "ccr"_r)];
      expect(((ccr >> 16U) & 3U) == 2U); // CKMODE: HCLK / 2
      expect(((mock::regs[addr("cr"_r)] >> 28U) & 3U) == 1U); // ADVREGEN on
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
