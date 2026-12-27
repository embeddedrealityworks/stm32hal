#pragma once

/// @defgroup pwr_v2 pwr_v2
/// @ingroup ip
/// PWR with CR1.LPMS and SR1/SCR (C0, G0, G4, L4, L5, U0, WB, WL): sleep,
/// stop and standby as ip::pwr_v1 does them. Stop is Stop 1 (Stop 0 on C0,
/// which has no low-power regulator); standby is LPMS 3, woken by WKUP1
/// (PA0) or, with the internal wake-up line on, the RTC.
///
/// shortcut: on C0, G0 and U0 the RTC wakes stop through an internal EXTI
/// line with no pending bit, so stop() reports it as none, not rtc; read
/// the RTC's flags when it matters.
#include <hal/platform/ip/pwr_v1.hpp> // pwr_detail, system_clocks

namespace erworks::hal::ip {
/// @addtogroup pwr_v2
/// @{

/// PWR v2: a hal::power_control.
/// @tparam G the instance (`mcu::pwr`).
/// @tparam Clocks what stop() re-applies on waking.
template <auto G, typename Clocks = system_clocks>
struct pwr_v2 {
  /// U5, U3, WBA: SR (SBF, cleared by CSSF), the wake-up pins in WUCR1 and
  /// their flags cleared through WUSCR, standby at LPMS 4.
  static constexpr bool wucr = detail::has_reg<"pwr", "wucr1", G>;
  template <stdx::ct_string A, stdx::ct_string B>
  static constexpr auto pick = [] {
    if constexpr (wucr) {
      return B;
    } else {
      return A;
    }
  }();
  static constexpr auto sr = pick<"sr1", "sr">; ///< SBF.
  static constexpr auto scr =
    pick<"scr", "wuscr">; ///< Clears the wake-up flags.
  static constexpr auto wup =
    pick<"cr3", "wucr1">; ///< Enables the wake-up pins.
  /// CR1.LPMS values.
  static constexpr std::uint32_t lpms_mask = 7U,
                                 stop_lpms =
                                   wucr or
                                       detail::has_field<"pwr", "cr1", "lpr", G>
                                     ? 1U
                                     : 0U,
                                 standby_lpms = wucr ? 4U : 3U;
  /// CR3/WUCR1: EWUP1/WUPEN1, EIWUL (internal wake-up lines: the RTC). SR1 or
  /// SR: SBF. SCR/WUSCR: CWUFx. shortcut: U3's pins 9-10 flags aren't cleared
  /// (0xFF); widen when a U3 board uses them.
  static constexpr std::uint32_t ewup1 = 1U << 0, eiwul = 1U << 15,
                                 sbf = wucr ? 1U << 2 : 1U << 8,
                                 wuf = wucr ? 0xFFU : 0x1FU;
  static constexpr std::uint32_t csbf =
    wucr ? 1U << 0 : sbf; ///< CSSF in SR, or CSBF in SCR.
  /// EXTI lines: 0-15 pins; the RTC alarm and wakeup timer, which have a
  /// pending bit on G4, L4, WB and WL.
  static constexpr std::uint32_t pin_lines = 0xFFFFU,
                                 rtc_line  = detail::rtc_alarm_line |
                                             detail::rtc_wakeup_line;
  static constexpr bool          split_pending =
    detail::has_reg<"exti", "rpr1", mcu::exti>; // C0, G0, U0

  /// WFI: the core stops until an interrupt; peripherals run on.
  static void sleep() {
    pwr_v1<G, Clocks>::sleep();
  }

  /// Stop mode, as pwr_v1::stop.
  /// @return rtc (the alarm or wakeup timer's EXTI line), pin, or none; lines
  /// stay pending.
  static auto stop(wake_source w) -> wake_source {
    static_cast<void>(w);
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    } // WB: PWR always clocked
    auto const cr1 = detail::get_reg<"pwr", "cr1">(G);
    detail::set_reg<"pwr", scr>(G, wuf);
    detail::set_reg<"pwr", "cr1">(G, (cr1 & ~lpms_mask) | stop_lpms);
    auto const pr = pwr_detail::deep_sleep<Clocks>([cr1] {
      detail::set_reg<"pwr", "cr1">(G, cr1);
      return pending();
    });
    return (not split_pending and (pr & rtc_line) != 0U) ? wake_source::rtc
           : (pr & pin_lines) != 0U                      ? wake_source::pin
                                                         : wake_source::none;
  }

  /// Standby: everything off but the backup domain; wakes through a reset
  /// (woke_from_standby() then says so). pin enables WKUP1 (PA0), rtc the
  /// internal wake-up line.
  [[noreturn]] static void standby(wake_source w) {
    using namespace pwr_detail;
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    } // WB: PWR always clocked
    auto cr3 = detail::get_reg<"pwr", wup>(G);
    if ((w & wake_source::pin) != wake_source::none) {
      cr3 |= ewup1;
    }
    // shortcut: U5/U3/WBA have no EIWUL; the RTC wakes standby through its own
    // enables, so rtc needs nothing here (unchecked on hardware).
    if constexpr (detail::has_field<"pwr", "cr3", "eiwul", G>) {
      if ((w & wake_source::rtc) != wake_source::none) {
        cr3 |= eiwul;
      }
    }
    detail::set_reg<"pwr", wup>(G, cr3);
    detail::set_reg<"pwr", scr>(G, wuf); // a stale flag would wake it at once
    detail::set_reg<"pwr", "cr1">(
      G, (detail::get_reg<"pwr", "cr1">(G) & ~lpms_mask) | standby_lpms);
    core(scr) = core(scr) | sleepdeep;
    while (true) {
#if defined(__arm__)
      asm volatile("dsb\n wfi" ::: "memory");
#else
      std::abort(); // host tests: no core to stop
#endif
    }
  }

  /// This start is a wake from standby; the flag is cleared.
  static auto woke_from_standby() -> bool {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    } // WB: PWR always clocked
    if ((detail::get_reg<"pwr", sr>(G) & sbf) == 0U) {
      return false;
    }
    if constexpr (wucr) {
      detail::set_reg<"pwr", sr>(G, csbf); // CSSF
    } else {
      detail::set_reg<"pwr", scr>(G, csbf);
    }
    return true;
  }

private:
  static auto pending() -> std::uint32_t {
    if constexpr (split_pending) {
      return detail::get_reg<"exti", "rpr1">(mcu::exti) |
             detail::get_reg<"exti", "fpr1">(mcu::exti);
    } else {
      return detail::get_reg<"exti", detail::exti_reg<"pr">>(mcu::exti);
    }
  }
};

/// @}
} // namespace erworks::hal::ip
