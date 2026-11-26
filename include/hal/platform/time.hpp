#pragma once

// stm32 implementation of <hal/time.hpp>: SysTick at 1 kHz from HCLK.
// A cib component, listed next to hal::system:
//   cib::components<hal::system, hal::clock, app>
#include <hal/platform/system.hpp>
#include <hal/time.hpp>

#include <stm32/clock.hpp>
#include <stm32/common/bittypes.hpp>
#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <groov/groov.hpp>

#include <cstdint>

namespace erworks::hal {
namespace detail {
  extern std::uint32_t volatile ms_ticks; // src/time.cpp, counted by _systick
} // namespace detail

struct clock : clock_base {
  [[nodiscard]] static auto now() -> milliseconds {
    return detail::ms_ticks * mp_units::si::milli<mp_units::si::second>;
  }

  constexpr static std::uint32_t reload =
    (mcu::config::clocks::hclk_hz / 1000) - 1;
  static_assert(reload < (1U << 24U), "hal: HCLK too fast for a 1 ms SysTick");

  constexpr static auto start = flow::action<"hal_systick">([] {
    using namespace groov::literals;
    using stm32::common::bit_enable;
    groov::sync_write(mcu::systick("load.reload"_f = reload));
    groov::sync_write(mcu::systick("val.current"_f = 0U));
    groov::sync_write(mcu::systick("ctrl.clksource"_f = stm32::common::bit_value::one, // HCLK
                                   "ctrl.tickint"_f   = bit_enable::ENABLE,
                                   "ctrl.enable"_f    = bit_enable::ENABLE));
  });

  // After the clock tree: the reload is for its HCLK. Naming system's step
  // without * also makes hal::system a requirement.
  constexpr static auto config =
    cib::config(cib::extend<cib::EarlyRuntimeInit>(system::clock_tree >> *start));
};

} // namespace erworks::hal
