// PWR v3 (PMCR or CPUCR/CSR3: H5, H7, N6) on mock registers; the core's SCR and
// NVIC in pwr_detail's map, the clock tree's re-apply counted instead of
// played.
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

using power = hal::ip::pwr_v3<mcu::pwr, clocks>;
static_assert(
  std::is_base_of_v<hal::ip::pwr_v3<mcu::pwr>, hal::power<mcu::pwr>>);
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
  using P        = power;
  auto const ctl = addr<mcu::pwr, "pwr", P::ctl>();

  "bit positions from the register data"_test = [] {
    if constexpr (P::h5) {
      expect(P::down == 1U and P::sbf == 1U << 6 and P::cssf == 1U << 7);
    } else if constexpr (d::has_field<"pwr", P::ctl, "pdds_d3", mcu::pwr>) {
      expect(P::down == 7U and P::sbf == 1U << 6 and
             P::cssf == 1U << 9); // H74x
    }
  };

  "stop: power-down bits cleared, deep sleep, then everything put back"_test =
    [ctl] {
      fresh();
      auto const c    = 0x30000U | P::down; // other bits kept, left at standby
      mock::regs[ctl] = c;
      pd::core(pd::scr)  = 0x2U;
      pd::core(pd::iser) = 0x5U;
      static_cast<void>(power::stop(hal::wake_source::pin));
      expect(stores(ctl) == std::vector<std::uint32_t>{c & ~P::down, c});
      expect(stores(addr<mcu::pwr, "pwr", P::wcl>()) ==
             std::vector<std::uint32_t>{P::wuf});
      expect(pd::core(pd::scr) == 0x2U and pd::core(pd::icpr) == ~0x5U);
      expect(applied == 1);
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

  "woke_from_standby reads SBF and clears it with CSSF"_test = [ctl] {
    fresh();
    expect(not power::woke_from_standby());
    expect(stores(ctl).empty());
    mock::regs[addr<mcu::pwr, "pwr", P::sts>()] = P::sbf;
    expect(power::woke_from_standby());
    expect(not stores(ctl).empty() and (stores(ctl).back() & P::cssf) != 0U);
  };
}
