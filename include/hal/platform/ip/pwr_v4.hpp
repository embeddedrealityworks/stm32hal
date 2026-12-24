#pragma once

/// @defgroup pwr_v4 pwr_v4
/// @ingroup ip
/// PWRC (WB05, WB06, WB07, WB09, WL3x): sleep and standby (SHUTDOWN, CR1.LPMS
/// 1: off but the wake-up logic, waking through a reset). Wake-up source 0
/// (CR3.EWU0, the RM's first wake-up I/O) for pins, the internal line
/// (EIWL) for the RTC; SR1 keeps the flags, cleared by writing 1. WL3x
/// wakes from SHUTDOWN only on its shutdown wake-up pin (SDWN_WUEN, flag in
/// SDWN_WUF), so rtc does nothing there.
///
/// shortcut: stop() sleeps (WFI) instead of entering DEEPSTOP, which powers
/// the CPU down and needs its context saved and restored (ST's low-power
/// manager does that). Add it when a WB0x/WL3x app needs the current. The
/// SR1 flags surviving SHUTDOWN is from the RM, not yet checked on a part.
#include <hal/platform/ip/pwr_v1.hpp> // pwr_detail, system_clocks

namespace erworks::hal::ip {
/// @addtogroup pwr_v4
/// @{

/// PWR v4: a hal::power_control.
/// @tparam G the instance (`mcu::pwrc`).
/// @tparam Clocks unused: nothing to re-apply after sleep.
template <auto G, typename Clocks = system_clocks>
struct pwr_v4 {
  static constexpr bool wl3      = detail::has_reg<"pwrc", "sdwn_wuen", G>;
  static constexpr auto flag_reg = [] {
    if constexpr (wl3) {
      return stdx::ct_string{"sdwn_wuf"};
    } else {
      return stdx::ct_string{"sr1"};
    }
  }();
  static constexpr std::uint32_t
    shutdown = 1U << 0,
    ewu0 = 1U << 0, eiwl = 1U << 15,
    wake_flags =
      wl3 ? 1U : 0xFFFFU; ///< SR1: WUF0-11, WBLEF, IWUF; SDWN_WUF.WUF.

  /// WFI: the core stops until an interrupt; peripherals run on.
  static void sleep() {
    pwr_v1<G, Clocks>::sleep();
  }

  /// As sleep(); see the shortcut above.
  /// @return none: what woke it is the interrupt that ran.
  static auto stop(wake_source w) -> wake_source {
    static_cast<void>(w);
    sleep();
    return wake_source::none;
  }

  /// SHUTDOWN: wakes through a reset (woke_from_standby() then says so).
  [[noreturn]] static void standby(wake_source w) {
    using namespace pwr_detail;
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    if constexpr (wl3) {
      if ((w & wake_source::pin) != wake_source::none) {
        detail::set_reg<"pwrc", "sdwn_wuen">(G, 1U);
      }
    } else {
      auto cr3 = detail::get_reg<"pwrc", "cr3">(G);
      if ((w & wake_source::pin) != wake_source::none) {
        cr3 |= ewu0;
      }
      if ((w & wake_source::rtc) != wake_source::none) {
        cr3 |= eiwl;
      }
      detail::set_reg<"pwrc", "cr3">(G, cr3);
    }
    detail::set_reg<"pwrc", flag_reg>(
      G, wake_flags); // a stale flag would wake it at once
    detail::set_reg<"pwrc", "cr1">(G, detail::get_reg<"pwrc", "cr1">(G) |
                                        shutdown);
    core(scr) = core(scr) | sleepdeep;
    while (true) {
#if defined(__arm__)
      asm volatile("dsb\n wfi" ::: "memory");
#else
      std::abort();
#endif
    }
  }

  /// This start is a wake from SHUTDOWN; the flags are cleared.
  static auto woke_from_standby() -> bool {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
    auto const f = detail::get_reg<"pwrc", flag_reg>(G) & wake_flags;
    if (f == 0U) {
      return false;
    }
    detail::set_reg<"pwrc", flag_reg>(G, f);
    return true;
  }
};

/// @}
} // namespace erworks::hal::ip
