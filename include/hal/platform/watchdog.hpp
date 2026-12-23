#pragma once

/// @defgroup watchdog Watchdog
/// stm32 implementation of <hal/watchdog.hpp>, picked by the registers the
/// instance has:
///
/// @code
/// using dog = hal::iwdg<mcu::iwdg, {.timeout = 2000 * ms}>;
/// using win = hal::wwdg<mcu::wwdg, {.timeout = 30 * ms, .window = 10 * ms}>;
/// if (hal::reset_cause() == hal::ResetCause::iwdg) { ... }
/// dog::start();  // then dog::kick() within the timeout, forever
/// @endcode
#include <hal/platform/ip/iwdg_v1.hpp>
#include <hal/platform/ip/wwdg_v1.hpp>
#include <hal/platform/reset.hpp>
#include <hal/watchdog.hpp>

namespace erworks::hal {
/// @addtogroup watchdog
/// @{

namespace detail {
  template <auto G, watchdog_config C>
  auto select_iwdg() {
    if constexpr (has_reg<"iwdg", "rlr", G>) {
      return ip::iwdg_v1<G, C>{};
    } else {
      static_assert(group<G>, "hal: IWDG not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: IWDG IP not implemented yet");
    }
  }

  template <auto G, watchdog_config C>
  auto select_wwdg() {
    if constexpr (has_reg<"wwdg", "cfr", G>) {
      return ip::wwdg_v1<G, C>{};
    } else {
      static_assert(group<G>, "hal: WWDG not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: WWDG IP not implemented yet");
    }
  }
} // namespace detail

/// The independent watchdog: ip::iwdg_v1, on the LSI.
/// @tparam G the instance (`mcu::iwdg`).
/// @tparam C timeout (and window, on parts with WINR).
template <auto G, watchdog_config C = watchdog_config{}>
struct iwdg : decltype(detail::select_iwdg<G, C>()) {};

/// The window watchdog: ip::wwdg_v1, on PCLK1.
/// @tparam G the instance (`mcu::wwdg`).
/// @tparam C timeout and window.
template <auto G, watchdog_config C>
struct wwdg : decltype(detail::select_wwdg<G, C>()) {};

/// @}
} // namespace erworks::hal
