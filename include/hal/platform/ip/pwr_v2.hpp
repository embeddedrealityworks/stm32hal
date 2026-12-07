#pragma once

/// @file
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

/// PWR v2: a hal::power_control.
/// @tparam G the instance (`mcu::pwr`).
/// @tparam Clocks what stop() re-applies on waking.
template <auto G, typename Clocks = system_clocks>
struct pwr_v2 {
  /// CR1.LPMS values.
  static constexpr std::uint32_t lpms_mask = 7U, stop_lpms = detail::has_field<"pwr", "cr1", "lpr", G> ? 1U : 0U,
                                 standby_lpms = 3U;
  /// CR3: EWUP1, EIWUL (internal wake-up lines: the RTC). SR1/SCR: SBF/CSBF, WUFx/CWUFx.
  static constexpr std::uint32_t ewup1 = 1U << 0, eiwul = 1U << 15, sbf = 1U << 8, wuf = 0x1FU;
  /// EXTI lines: 0-15 pins, 18 the RTC alarm where it has a pending bit (L4, G4, L5, WB, WL).
  static constexpr std::uint32_t pin_lines = 0xFFFFU, rtc_line = 1U << 18;
  static constexpr bool          split_pending = detail::has_reg<"exti", "rpr1", mcu::exti>; // C0, G0, U0

  /// WFI: the core stops until an interrupt; peripherals run on.
  static void sleep() { pwr_v1<G, Clocks>::sleep(); }

  /// Stop mode, as pwr_v1::stop.
  /// @return rtc (the alarm's EXTI line), pin, or none; lines stay pending.
  static auto stop(wake_source w) -> wake_source {
    static_cast<void>(w);
    if constexpr (detail::has_enable<G>) { enable_clock<G>(); } // WB: PWR always clocked
    auto const cr1 = detail::get_reg<"pwr", "cr1">(G);
    detail::set_reg<"pwr", "scr">(G, wuf);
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
    if constexpr (detail::has_enable<G>) { enable_clock<G>(); } // WB: PWR always clocked
    auto cr3 = detail::get_reg<"pwr", "cr3">(G);
    if ((w & wake_source::pin) != wake_source::none) {
      cr3 |= ewup1;
    }
    if constexpr (detail::has_field<"pwr", "cr3", "eiwul", G>) {
      if ((w & wake_source::rtc) != wake_source::none) {
        cr3 |= eiwul;
      }
    }
    detail::set_reg<"pwr", "cr3">(G, cr3);
    detail::set_reg<"pwr", "scr">(G, wuf); // a stale flag would wake it at once
    detail::set_reg<"pwr", "cr1">(G, (detail::get_reg<"pwr", "cr1">(G) & ~lpms_mask) | standby_lpms);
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
    if constexpr (detail::has_enable<G>) { enable_clock<G>(); } // WB: PWR always clocked
    if ((detail::get_reg<"pwr", "sr1">(G) & sbf) == 0U) {
      return false;
    }
    detail::set_reg<"pwr", "scr">(G, sbf); // CSBF
    return true;
  }

private:
  static auto pending() -> std::uint32_t {
    if constexpr (split_pending) {
      return detail::get_reg<"exti", "rpr1">(mcu::exti) | detail::get_reg<"exti", "fpr1">(mcu::exti);
    } else {
      return detail::get_reg<"exti", detail::exti_reg<"pr">>(mcu::exti);
    }
  }
};

} // namespace erworks::hal::ip
