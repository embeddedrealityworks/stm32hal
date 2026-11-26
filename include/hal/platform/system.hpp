#pragma once

// The platform's cib component: the clock tree from the cross file, applied in
// cib::EarlyRuntimeInit so every component's RuntimeInit runs at full speed.
//   struct project { constexpr static auto config = cib::components<hal::system, app>; };
//   cib::top<project>{}.main();
// Peripheral clocks are not here: each peripheral's init calls enable_clock<G>().
#include <stm32/clock.hpp>
#include <stm32/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>

namespace erworks::hal {

struct system {
  constexpr static auto clock_tree = flow::action<"hal_clock_tree">(
    [] { mcu::config::clocks::apply(STM32_CLOCK_GROUPS); });

  constexpr static auto config =
    cib::config(cib::extend<cib::EarlyRuntimeInit>(*clock_tree));
};

} // namespace erworks::hal
