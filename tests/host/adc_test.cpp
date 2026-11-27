// ADC1 on mock registers. Hooks play the hardware: calibration bits clear
// themselves, SWSTART ends a conversion at once with a code per channel.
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
using adc_t = hal::adc<mcu::adc1>;
constexpr adc_t adc{};

auto addr(auto reg) { return mock::address(mcu::adc1, reg); }

constexpr std::uint32_t rstcal = 1U << 3U, cal = 1U << 2U, eoc = 1U << 1U;
constexpr std::uint32_t swstart = adc_t::f1 ? 1U << 22U : 1U << 30U;

void hardware() {
  mock::reset();
  mock::on_store[addr("cr2"_r)] = [](std::uint32_t &cr2) {
    if constexpr (adc_t::f1) {
      cr2 &= ~(rstcal | cal); // calibration done at once
    }
    if ((cr2 & swstart) != 0) {
      cr2 &= ~swstart;
      mock::regs[addr("sr"_r)] |= eoc;
      mock::regs[addr("dr"_r)] = 100 * (mock::regs[addr("sqr3"_r)] + 1);
    }
  };
}
} // namespace

auto main() -> int {
  "init sets the prescaler, sample times and calibrates"_test = [] {
    hardware();
    expect(adc_t::init().has_value());
    expect(adc_t::adcclk <= (adc_t::f1 ? 14'000'000U : 36'000'000U));
    expect(mock::regs[addr("smpr2"_r)] == 0x3FFF'FFFFU);
    expect((mock::regs[addr("cr2"_r)] & 1U) == 1U); // ADON
    if constexpr (adc_t::f1) {
      auto const cfgr = mock::regs[mock::address(mcu::rcc, "cfgr"_r)];
      expect(((cfgr >> 14U) & 3U) == adc_t::adcpre);
      expect(((mock::regs[addr("cr2"_r)] >> 17U) & 7U) == 7U); // EXTSEL: SWSTART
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
