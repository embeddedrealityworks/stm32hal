#pragma once

/// @file
/// stm32 implementation of <hal/power.hpp>: ip::pwr_v1 (CR/CSR: F0 to F4).
///
/// @code
/// using power = hal::power<mcu::pwr>;
/// rtc::alarm(in_ten_seconds, 10 * ms);
/// if (power::stop(hal::wake_source::rtc) == hal::wake_source::rtc) { rtc::alarm_fired(); }
/// @endcode
///
/// Add `pwr` and `exti` to `stm32_peripherals`.
#include <hal/platform/ip/pwr_v1.hpp>
#include <hal/power.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G>
  auto select_pwr() {
    if constexpr (has_reg<"pwr", "csr", G> and has_reg<"pwr", "cr", G>) {
      return ip::pwr_v1<G>{};
    } else {
      static_assert(group<G>, "hal: PWR not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: PWR IP not implemented yet");
    }
  }
} // namespace detail

/// Low-power modes.
/// @tparam G the instance (`mcu::pwr`).
template <auto G>
struct power : decltype(detail::select_pwr<G>()) {};

} // namespace erworks::hal
