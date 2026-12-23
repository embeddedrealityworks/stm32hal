#pragma once

/// @defgroup tamp_v1 tamp_v1
/// @ingroup ip
/// TAMP's backup registers (G0, G4, H5, H7R/S, L5, N6, U0, U3, U5, WBA, WL)
/// as hal::backup_registers: BKPxR, kept on VBAT and through standby. init()
/// clocks TAMP (RTCAPBEN) and lifts the backup domain's write protection
/// (PWR DBP: CR1 or CR bit 8, DBPCR or DBPR bit 0), so `pwr` must be in
/// stm32_peripherals.
///
/// shortcut: no tamper detection, monotonic counter or secure/privileged
/// split; reading needs no init() but the clock. Add them with the first app.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/power.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <utility>

namespace erworks::hal::ip {
/// @addtogroup tamp_v1
/// @{

/// TAMP backup registers.
/// @tparam G the instance (`mcu::tamp`).
template <auto G>
struct tamp_v1 {
  static_assert(detail::has_reg<"tamp", "bkp0r", G>, "hal: not a TAMP with backup registers");
  static_assert(detail::group<mcu::pwr>, "hal: TAMP backup registers need 'pwr' in stm32_peripherals (DBP)");

  template <unsigned I>
  static constexpr auto bkp = stdx::ct_string{"bkp"} + detail::num<I> + stdx::ct_string{"r"};

  /// How many: BKP0R up to the last the part has (8 to 32).
  static constexpr unsigned count = [] {
    return [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      return (0U + ... + (detail::has_reg<"tamp", bkp<I>, G> ? 1U : 0U));
    }(std::make_integer_sequence<unsigned, 32>{});
  }();

  /// PWR's register holding DBP.
  static constexpr auto dbp_reg = [] {
    if constexpr (detail::has_field<"pwr", "dbpcr", "dbp", mcu::pwr>) {
      return stdx::ct_string{"dbpcr"}; // H5, N6
    } else if constexpr (detail::has_field<"pwr", "dbpr", "dbp", mcu::pwr>) {
      return stdx::ct_string{"dbpr"}; // U5
    } else if constexpr (detail::has_field<"pwr", "cr1", "dbp", mcu::pwr>) {
      return stdx::ct_string{"cr1"};
    } else {
      return stdx::ct_string{"cr"};
    }
  }();

  /// TAMP's clock, PWR's, and write access to the backup domain.
  static void init() {
    if constexpr (detail::has_enable<mcu::pwr>) {
      enable_clock<mcu::pwr>();
    }
    detail::set<"pwr", dbp_reg>(mcu::pwr, detail::value<"dbp">{1});
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
  }

  /// Backup register i (0 past count).
  static auto read(unsigned i) -> std::uint32_t {
    std::uint32_t v = 0;
    each(i, [&]<unsigned I> { v = detail::get_reg<"tamp", bkp<I>>(G); });
    return v;
  }

  /// Writes backup register i (nothing past count).
  static void write(unsigned i, std::uint32_t v) {
    each(i, [&]<unsigned I> { detail::set_reg<"tamp", bkp<I>>(G, v); });
  }

private:
  template <typename F>
  static void each(unsigned i, F &&f) {
    [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      static_cast<void>(((i == I ? (f.template operator()<I>(), true) : false) or ...));
    }(std::make_integer_sequence<unsigned, count>{});
  }
};

/// @}
} // namespace erworks::hal::ip
