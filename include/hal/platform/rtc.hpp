#pragma once

/// @defgroup rtc RTC
/// stm32 implementation of <hal/rtc.hpp>, picked by the registers the
/// instance has: ip::rtc_v1 (F1, a seconds counter) or ip::rtc_v2 (the
/// calendar RTC).
///
/// @code
/// // LSE; {.source = hal::rtc_source::lsi}
/// using rtc = hal::rtc<mcu::rtc>;
/// if (rtc::init(2000 * ms) and rtc::now().year == 2000) {
///   rtc::set({.year = 2026, .month = 12, .day = 7, .hour = 12}, 10 * ms);
/// }
/// // wakes hal::power::stop()
/// rtc::alarm({...}, 10 * ms);
/// // every 5 s, also in stop and standby (not F1)
/// rtc::wakeup(5000 * ms, 10 * ms);
/// if (rtc::wakeup_fired()) {
///   ...
/// }
///
/// // or: list tick as a component, tick::irq in hal::interrupts, and extend
/// using tick = hal::rtc_wakeup_irq<rtc>;
/// cib::extend<hal::rtc_wakeup<rtc>>([] {
///   ...
/// })
/// @endcode
///
/// The LSE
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
      static_assert(group<mcu::bkp>,
                    "hal: no backup registers (BKP) on this part");
      return ip::rtc_v1<G, mcu::bkp, C>{};
    } else if constexpr (has_reg<"rtc", "tr", G>) {
      return ip::rtc_v2<G, C>{};
    } else {
      static_assert(group<G>, "hal: RTC not on this part");
      static_assert(!group<G>, "hal: RTC IP not implemented yet");
    }
  }
} // namespace detail

/// The real-time clock.
/// @tparam G the instance (`mcu::rtc`).
/// @tparam C its clock source.
template <auto G, rtc_config C = rtc_config{}>
struct rtc : decltype(detail::select_rtc<G, C>()) {};

namespace detail {
  template <typename Rtc>
  struct rtc_wakeup_source : Rtc {
    /// RTC_WKUP, or the RTC's one vector.
    static constexpr irq_num_t number = device_irq<"rtc_wkup">;
  };
} // namespace detail

/// The wakeup timer's interrupt, a cib component calling hal::rtc_wakeup<Rtc>
/// each period; `rtc::wakeup()` starts it.
/// @tparam Rtc the hal::rtc.
template <typename Rtc>
struct rtc_wakeup_irq :
  ip::event_irq<detail::rtc_wakeup_source<Rtc>, "rtc_wakeup", rtc_wakeup<Rtc>> {
};

/// @}
} // namespace erworks::hal
