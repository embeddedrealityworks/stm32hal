#pragma once

/// @defgroup pwr_v3 pwr_v3
/// @ingroup ip
/// PWR with the low-power mode in a per-core register (H5: PMCR/PMSR; H7:
/// CPUCR; H7R/S: CSR3; N6: CPUCR): sleep, stop and standby as ip::pwr_v1
/// does them. Stop clears the power-down bits (LPMS, PDDS*), standby sets
/// them; standby wakes by WKUP1 or the RTC's own enables. Bit positions come
/// from the register data, as they differ between the layouts.
///
/// shortcut: the H7 dual-core parts stop only this core's domain (D1); the
/// system stops when the other core does too.
#include <hal/platform/ip/pwr_v1.hpp> // pwr_detail, system_clocks

namespace erworks::hal::ip {
/// @addtogroup pwr_v3
/// @{

/// PWR v3: a hal::power_control.
/// @tparam G the instance (`mcu::pwr`).
/// @tparam Clocks what stop() re-applies on waking.
template <auto G, typename Clocks = system_clocks>
struct pwr_v3 {
  static constexpr bool h5 = detail::has_reg<"pwr", "pmcr", G>;
  template <stdx::ct_string A, stdx::ct_string B>
  static constexpr auto pick = [] {
    if constexpr (h5) {
      return A;
    } else {
      return B;
    }
  }();
  static constexpr auto ctl = [] { ///< The power-down bits and CSSF.
    if constexpr (h5) {
      return stdx::ct_string{"pmcr"};
    } else if constexpr (detail::has_reg<"pwr", "cpucr", G>) {
      return stdx::ct_string{"cpucr"};
    } else {
      return stdx::ct_string{"csr3"}; // H7R/S
    }
  }();
  static constexpr auto sts = pick<"pmsr", ctl>; ///< SBF.
  static constexpr auto wup =
    pick<"wucr", "wkupepr">; ///< WUPEN1/WKUPEN1: bit 0.
  static constexpr auto wcl =
    pick<"wuscr", "wkupcr">; ///< Clears the wake-up flags.

  template <stdx::ct_string R, stdx::ct_string F>
  static constexpr std::uint32_t mask = [] {
    if constexpr (detail::has_field<"pwr", R, F, G>) {
      return detail::field_mask<"pwr", R, F, G>;
    } else {
      return 0U;
    }
  }();
  /// Set for standby, clear for stop.
  static constexpr std::uint32_t down =
    mask<ctl, "lpms"> | mask<ctl, "pdds"> | mask<ctl, "pdds_d1"> |
    mask<ctl, "pdds_d2"> | mask<ctl, "pdds_d3"> | mask<ctl, "pdds_srd">;
  static constexpr std::uint32_t sbf  = mask<sts, "sbf">,
                                 cssf = mask<ctl, "cssf">, ewup1 = 1U << 0,
                                 wuf = h5 ? 0xFFU : 0x3FU;
  static_assert(down != 0U and sbf != 0U and cssf != 0U,
                "hal: unexpected PWR layout");
  /// EXTI lines: 0-15 pins, 17 the RTC alarm where it has a pending bit (H7).
  static constexpr std::uint32_t pin_lines = 0xFFFFU,
                                 rtc_line  = detail::rtc_alarm_line |
                                             detail::rtc_wakeup_line;
  static constexpr bool          split_pending =
    detail::has_reg<"exti", "rpr1", mcu::exti>; // H5, N6

  /// WFI: the core stops until an interrupt; peripherals run on.
  static void sleep() {
    pwr_v1<G, Clocks>::sleep();
  }

  /// Stop mode, as pwr_v1::stop.
  /// @return rtc (the alarm's EXTI line), pin, or none; lines stay pending.
  static auto stop(wake_source w) -> wake_source {
    static_cast<void>(w);
    auto const c = detail::get_reg<"pwr", ctl>(G);
    detail::set_reg<"pwr", wcl>(G, wuf);
    detail::set_reg<"pwr", ctl>(G, c & ~down);
    auto const pr = pwr_detail::deep_sleep<Clocks>([c] {
      detail::set_reg<"pwr", ctl>(G, c);
      return pending();
    });
    return (not split_pending and (pr & rtc_line) != 0U) ? wake_source::rtc
           : (pr & pin_lines) != 0U                      ? wake_source::pin
                                                         : wake_source::none;
  }

  /// Standby: everything off but the backup domain; wakes through a reset
  /// (woke_from_standby() then says so). pin enables WKUP1; the RTC wakes it
  /// through its own interrupt enables, so rtc needs nothing here.
  [[noreturn]] static void standby(wake_source w) {
    using namespace pwr_detail;
    if ((w & wake_source::pin) != wake_source::none) {
      detail::set_reg<"pwr", wup>(G, detail::get_reg<"pwr", wup>(G) | ewup1);
    }
    detail::set_reg<"pwr", wcl>(G, wuf); // a stale flag would wake it at once
    detail::set_reg<"pwr", ctl>(G, detail::get_reg<"pwr", ctl>(G) | down);
    core(scr) = core(scr) | sleepdeep;
    while (true) {
#if defined(__arm__)
      asm volatile("dsb\n wfi" ::: "memory");
#else
      std::abort(); // host tests: no core to stop
#endif
    }
  }

  /// This start is a wake from standby; the flag is cleared (CSSF).
  static auto woke_from_standby() -> bool {
    if ((detail::get_reg<"pwr", sts>(G) & sbf) == 0U) {
      return false;
    }
    detail::set_reg<"pwr", ctl>(G, detail::get_reg<"pwr", ctl>(G) | cssf);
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
