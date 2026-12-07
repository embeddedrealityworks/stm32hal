// PWR v2 (CR1.LPMS, SR1/SCR) on mock registers; the core's SCR and NVIC in
// pwr_detail's map, the clock tree's re-apply counted instead of played.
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
  static void apply() { ++applied; }
};
using power = hal::ip::pwr_v2<mcu::pwr, clocks>;
static_assert(std::is_base_of_v<hal::ip::pwr_v2<mcu::pwr>, hal::power<mcu::pwr>>);
static_assert(hal::power_control<hal::power<mcu::pwr>>);

template <auto G, stdx::ct_string P, stdx::ct_string R>
auto addr() {
  return d::clk::reg_address<decltype(G), P, R>;
}
auto stores(std::uintptr_t a) {
  std::vector<std::uint32_t> v;
  for (auto const &x : mock::log) {
    if (x.store and x.address == a) {
      v.push_back(x.value);
    }
  }
  return v;
}
// mcu::exti, named through P so the branch for the other EXTI isn't looked up.
template <typename>
constexpr auto exti_of = mcu::exti;
template <typename P>
auto pending_reg() {
  if constexpr (P::split_pending) {
    return addr<exti_of<P>, "exti", "rpr1">();
  } else {
    return addr<exti_of<P>, "exti", d::exti_reg<"pr">>();
  }
}
void fresh() {
  mock::reset();
  pd::core_regs.clear();
  applied = 0;
}
} // namespace

auto main() -> int {
  "stop: Stop 1 (Stop 0 on C0), deep sleep, then everything put back"_test = [] {
    fresh();
    auto const cr1                       = 0x200U | 3U; // VOS range 1, LPMS left at standby
    mock::regs[addr<mcu::pwr, "pwr", "cr1">()] = cr1;
    pd::core(pd::scr)                    = 0x2U; // SLEEPONEXIT, kept
    pd::core(pd::iser)                   = 0x5U;
    static_cast<void>(power::stop(hal::wake_source::pin));
    auto const during = (cr1 & ~7U) | power::stop_lpms;
    expect(stores(addr<mcu::pwr, "pwr", "cr1">()) == std::vector<std::uint32_t>{during, cr1});
    expect(stores(addr<mcu::pwr, "pwr", "scr">()) == std::vector<std::uint32_t>{power::wuf});
    expect(pd::core(pd::scr) == 0x2U and pd::core(pd::icpr) == ~0x5U);
    expect(applied == 1);
    expect(power::stop_lpms == (d::has_field<"pwr", "cr1", "lpr", mcu::pwr> ? 1U : 0U));
  };

  "stop: what woke it"_test = [] {
    fresh();
    mock::regs[pending_reg<power>()] = 1U << 3;
    expect(power::stop(hal::wake_source::pin) == hal::wake_source::pin);
    fresh();
    expect(power::stop(hal::wake_source::pin) == hal::wake_source::none);
    if constexpr (not power::split_pending) {
      fresh();
      mock::regs[pending_reg<power>()] = power::rtc_line;
      expect(power::stop(hal::wake_source::rtc) == hal::wake_source::rtc);
    }
  };

  "woke_from_standby reads SR1.SBF and clears it through SCR"_test = [] {
    fresh();
    expect(not power::woke_from_standby());
    expect(stores(addr<mcu::pwr, "pwr", "scr">()).empty());
    mock::regs[addr<mcu::pwr, "pwr", "sr1">()] = power::sbf;
    expect(power::woke_from_standby());
    expect(stores(addr<mcu::pwr, "pwr", "scr">()) == std::vector<std::uint32_t>{power::sbf});
  };
}
