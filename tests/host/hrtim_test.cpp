// HRTIM timing unit A as complementary PWM on mock registers: the divider
// and dead-time plans, the DLL calibrated where it runs high resolution
// (F334, G4), the unit's registers, the master's TACEN, duty through the
// set/reset sources, and the outputs enabled and disabled as a pair.
#include <hal/platform/timer.hpp>

#include <boost/ut.hpp>

#include <cstdint>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
using namespace hal::units;

// The plans: 170 MHz at 100 kHz runs x32; 144 MHz at 20 kHz needs CKPSC 2; H7
// starts at 5.
static_assert(hal::ip::hrtim_divider(170'000'000, 100'000, 0).ckpsc == 0);
static_assert(hal::ip::hrtim_divider(170'000'000, 100'000, 0).per == 54400);
static_assert(hal::ip::hrtim_divider(144'000'000, 20000, 0).ckpsc == 2);
static_assert(hal::ip::hrtim_divider(200'000'000, 20000, 5).per == 10000);
static_assert(hal::ip::hrtim_dead_time(170'000'000, 500, 0).prsc ==
              1); // 340 x 1.47 ns
static_assert(hal::ip::hrtim_dead_time(170'000'000, 500, 0).count == 340);
static_assert(hal::ip::hrtim_dead_time(200'000'000, 500, 3).count ==
              100); // 5 ns steps

namespace {
constexpr auto G = mcu::HOST_INSTANCE;
using pwm = hal::bridge<G, {.frequency = 20000 * Hz, .dead_time_ns = 500}>;
static_assert(hal::complementary_pwm<pwm>);

template <auto I, stdx::ct_string R>
auto addr() -> std::uintptr_t {
  return d::clk::reg_address<decltype(I), "hrtim", R>;
}

template <stdx::ct_string A, stdx::ct_string B>
auto unit() -> std::uintptr_t {
  return addr<G, pwm::template r<A, B>>();
}

void attach() {
  mock::reset();
  mock::on_load[addr<mcu::hrtim_common, "isr">()] = [](std::uint32_t &v) {
    v |= 1U << 16;
  }; // DLLRDY
  pwm::init();
}
} // namespace

auto main() -> int {
  "init: the unit continuous at the period, dead time, counter on, outputs off"_test =
    [] {
      attach();
      expect(mock::regs[unit<"tim", "cr">()] ==
             (1U << 27 | 1U << 17 | 1U << 3 | pwm::div.ckpsc));
      expect(mock::regs[unit<"per", "r">()] == pwm::div.per);
      expect(pwm::div.per * (1U << pwm::div.ckpsc) ==
             pwm::hrtim_hz * 32U / 20000U)
        << "fHRCK / 20 kHz";
      expect(mock::regs[unit<"dt", "r">()] ==
             (pwm::dead.count << 16 | pwm::dead.prsc << 10 | pwm::dead.count));
      expect(mock::regs[unit<"out", "r">()] == 1U << 8) << "DTEN";
      expect((mock::regs[addr<mcu::hrtim_master, "mcr">()] & 1U << 17) != 0)
        << "TACEN";
      expect(mock::regs[addr<mcu::hrtim_common, "oenr">()] == 0U);
      if constexpr (pwm::dll and pwm::div.ckpsc < 5) {
        expect(mock::regs[addr<mcu::hrtim_common, "dllcr">()] == 0xFU)
          << "DLL calibrated";
      }
    };

  "duty: compare 1 resets, the period sets; 0 and 1000 drop one"_test = [] {
    attach();
    pwm::duty(0, 500);
    expect(mock::regs[unit<"cmp1", "r">()] == pwm::div.per / 2);
    expect(mock::regs[unit<"set", "1r">()] == 1U << 2 and
           mock::regs[unit<"rst", "1r">()] == 1U << 3);
    pwm::duty(0, 0);
    expect(mock::regs[unit<"set", "1r">()] == 0U) << "never set";
    pwm::duty(0, 1000);
    expect(mock::regs[unit<"set", "1r">()] == 1U << 2 and
           mock::regs[unit<"rst", "1r">()] == 0U)
      << "never reset";
    pwm::duty(0, 1);
    expect(mock::regs[unit<"cmp1", "r">()] == pwm::cmp_min)
      << "clamped to the minimum";
  };

  "outputs: TA1 and TA2 together"_test = [] {
    attach();
    pwm::outputs(true);
    expect(mock::regs[addr<mcu::hrtim_common, "oenr">()] == 3U);
    pwm::outputs(false);
    if constexpr (pwm::dll) {
      expect(mock::regs[addr<mcu::hrtim_common, "odisr">()] == 3U);
    } else {
      expect(mock::regs[addr<mcu::hrtim_common, "disr">()] == 3U);
    }
  };
}
