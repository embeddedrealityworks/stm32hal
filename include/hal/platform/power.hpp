#pragma once

/// @defgroup power Power
/// stm32 implementation of <hal/power.hpp>: ip::pwr_v1 (CR/CSR: F0 to F4;
/// CR1/CSR1/CSR2: F7), ip::pwr_v2 (CR1.LPMS, SR1/SCR: C0, G0, G4, L4, L5, U0,
/// WB, WL), ip::pwr_v3 (PMCR or CPUCR/CSR3: H5, H7, N6), ip::pwr_v4 (PWRC:
/// WB0x, WL3x, `mcu::pwrc`); and the backup SRAM, ip::bkpsram_v1.
///
/// @code
/// using power = hal::power<mcu::pwr>;
/// rtc::alarm(in_ten_seconds, 10 * ms);
/// if (power::stop(hal::wake_source::rtc) == hal::wake_source::rtc) {
///   rtc::alarm_fired();
/// }
///
/// using ram = hal::backup_sram<mcu::pwr>;
/// ram::enable();
/// ram::data()[0] = std::byte{1}; // still there after standby
///
/// // a warning before the supply is gone: list brownout as a component,
/// // brownout::irq in hal::interrupts, and extend
/// using brownout = hal::pvd<mcu::pwr, {.level = 6}>;
/// brownout::enable();
/// cib::extend<hal::supply_low>([] {
///   ...
/// })
/// @endcode
#include <hal/platform/ip/bkpsram_v1.hpp>
#include <hal/platform/ip/pvd_v1.hpp>
#include <hal/platform/ip/pwr_v1.hpp>
#include <hal/platform/ip/pwr_v2.hpp>
#include <hal/platform/ip/pwr_v3.hpp>
#include <hal/platform/ip/pwr_v4.hpp>
#include <hal/power.hpp>

namespace erworks::hal {
/// @addtogroup power
/// @{

namespace detail {
  template <auto G>
  auto select_pwr() {
    if constexpr (has_reg<"pwr", "pmcr", G> or has_reg<"pwr", "cpucr", G> or
                  has_reg<"pwr", "csr3", G>) {
      return ip::pwr_v3<G>{}; // first: H7R/S also has CSR2 and CR2
    } else if constexpr ((has_reg<"pwr", "csr", G> and
                          has_reg<"pwr", "cr", G>) or
                         (has_reg<"pwr", "csr2", G> and
                          has_reg<"pwr", "cr2", G> and
                          not has_reg<"pwr", "d3cr", G>)) { // F7
      return ip::pwr_v1<G>{};
    } else if constexpr (((has_reg<"pwr", "sr1", G> and
                           has_reg<"pwr", "scr", G>) or
                          (has_reg<"pwr", "sr", G> and
                           has_reg<"pwr", "wucr1", G>)) and
                         has_field<"pwr", "cr1", "lpms",
                                   G>) { // and U5, U3, WBA
      return ip::pwr_v2<G>{};
    } else if constexpr (has_reg<"pwrc", "cr1", G> and
                         has_field<"pwrc", "cr1", "lpms", G> and
                         (has_reg<"pwrc", "cr3", G> or
                          has_reg<"pwrc", "sdwn_wuen", G>)) { // WB0x, WL3x
      return ip::pwr_v4<G>{};
    } else {
      static_assert(group<G>, "hal: PWR not on this part");
      static_assert(!group<G>, "hal: PWR IP not implemented yet");
    }
  }
} // namespace detail

/// Low-power modes.
/// @tparam G the instance (`mcu::pwr`).
template <auto G>
struct power : decltype(detail::select_pwr<G>()) {};

/// RAM kept in standby and on VBAT (F2, F405 to F479, F7, H5, H7, U5).
/// @tparam G its regulator's instance (`mcu::pwr`).
template <auto G>
struct backup_sram : ip::bkpsram_v1<G> {};

/// The supply voltage detector (ip::pvd_v1), a hal::supply_monitor: polled
/// with low() or wait(), or a cib component calling hal::supply_low.
/// @tparam G the instance (`mcu::pwr`).
/// @tparam C its level.
template <auto G, pvd_config C = pvd_config{}>
struct pvd : ip::event_irq<ip::pvd_v1<G, C>, "pvd", supply_low> {};

/// @}
} // namespace erworks::hal
