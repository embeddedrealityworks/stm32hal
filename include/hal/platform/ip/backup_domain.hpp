#pragma once

/// @defgroup backup_domain backup_domain
/// @ingroup ip
/// The backup domain's write protection: PWR DBP, in CR, CR1, DBPCR (H5, N6)
/// or DBPR (U5).
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

namespace erworks::hal::ip {
/// @addtogroup backup_domain
/// @{

/// PWR's register holding DBP.
inline constexpr auto dbp_reg = [] {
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

/// PWR's clock, and write access to the backup domain.
inline void open_backup_domain() {
  if constexpr (detail::has_enable<mcu::pwr>) {
    enable_clock<mcu::pwr>();
  }
  detail::set<"pwr", dbp_reg>(mcu::pwr, detail::value<"dbp">{1});
}

/// @}
} // namespace erworks::hal::ip
