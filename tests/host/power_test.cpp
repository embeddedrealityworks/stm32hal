// PWR v1 on mock registers; the core's SCR and NVIC in pwr_detail's map,
// the clock tree's re-apply counted instead of played.
#include <hal/platform/power.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;
namespace pd  = erworks::hal::ip::pwr_detail;

namespace {
int applied = 0;

struct clocks {
  static void apply() {
    ++applied;
  }
};

using power = hal::ip::pwr_v1<mcu::pwr, clocks>;

template <auto G, stdx::ct_string P, stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[d::clk::reg_address<decltype(G), P, R>];
}

template <auto G, stdx::ct_string P, stdx::ct_string R>
auto stores() {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == d::clk::reg_address<decltype(G), P, R>) {
      v.push_back(a.value);
    }
  }
  return v;
}

auto &pr() {
  return reg<mcu::exti, "exti", d::exti_reg<"pr">>();
}

void fresh() {
  mock::reset();
  pd::core_regs.clear();
  applied = 0;
}
} // namespace

static_assert(hal::power_control<hal::power<mcu::pwr>>);

auto main() -> int {
  "stop: low-power regulator, deep sleep, then everything put back"_test = [] {
    fresh();
    reg<mcu::pwr, "pwr", power::cr>() = 1U << 8U; // DBP, kept
    pd::core_regs[pd::scr]            = 0x1;      // SLEEPONEXIT, kept
    pd::core_regs[pd::iser]           = 0x0000'0101U;
    pr()                              = 1U << 17U;
    expect(power::stop(hal::wake_source::rtc) == hal::wake_source::rtc);
    auto const cr = stores<mcu::pwr, "pwr", power::cr>();
    expect(cr.size() == 2U);
    expect(cr[0] == (1U << 8U | power::lpds |
                     power::cwuf)); // PDDS clear: stop, not standby
    expect(cr[1] == 1U << 8U);
    expect(pd::core_regs[pd::scr] == 0x1U);
    expect(pd::core_regs[pd::icpr] ==
           0xFFFF'FEFEU); // disabled IRQs unpended, enabled ones kept
    expect(applied == 1);
  };

  "stop: what woke it"_test = [] {
    fresh();
    pr() = 1U << 13U;
    expect(power::stop(hal::wake_source::pin) == hal::wake_source::pin);
    pr() = 1U << 16U; // neither a pin nor the RTC: the PVD
    expect(power::stop(hal::wake_source::pin) == hal::wake_source::none);
  };

  "woke_from_standby reads and clears SBF"_test = [] {
    fresh();
    expect(not power::woke_from_standby());
    reg<mcu::pwr, "pwr", power::csr>() = power::sbf;
    expect(power::woke_from_standby());
    expect((reg<mcu::pwr, "pwr", power::cr>() & power::csbf) != 0U);
  };
}
