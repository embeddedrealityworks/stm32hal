#pragma once

/// @defgroup rtc RTC
/// stm32 implementation of <hal/rtc.hpp>, picked by the registers the
/// instance has: ip::rtc_v1 (F1, a seconds counter) or ip::rtc_v2 (the
/// calendar RTC).
///
/// @code
/// using rtc = hal::rtc<mcu::rtc>;                   // LSE; {.source = hal::rtc_source::lsi}
/// if (rtc::init(2000 * ms) and rtc::now().year == 2000) {
///   rtc::set({.year = 2026, .month = 12, .day = 7, .hour = 12}, 10 * ms);
/// }
/// rtc::alarm({...}, 10 * ms);                       // wakes hal::power::stop()
/// @endcode
///
/// Add `rtc` and `pwr` (and `bkp` on F1) to `stm32_peripherals`. The LSE
/// takes up to 2 s to start: give init() that long. Its time and the backup
/// registers survive a reset, and power loss with a battery on VBAT.
#include <hal/platform/ip/rtc_v1.hpp>
#include <hal/platform/ip/rtc_v2.hpp>
#include <hal/rtc.hpp>

namespace erworks::hal {
/// @addtogroup rtc
/// @{

namespace detail {
  template <auto G, rtc_config C>
  auto select_rtc() {
    if constexpr (has_reg<"rtc", "cntl", G>) {
      static_assert(group<mcu::bkp>, "hal: add bkp to stm32_peripherals (F1 backup registers)");
      return ip::rtc_v1<G, mcu::bkp, C>{};
    } else if constexpr (has_reg<"rtc", "tr", G>) {
      return ip::rtc_v2<G, C>{};
    } else {
      static_assert(group<G>, "hal: RTC not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: RTC IP not implemented yet");
    }
  }
} // namespace detail

/// The real-time clock.
/// @tparam G the instance (`mcu::rtc`).
/// @tparam C its clock source.
template <auto G, rtc_config C = rtc_config{}>
struct rtc : decltype(detail::select_rtc<G, C>()) {};

/// @}
} // namespace erworks::hal
