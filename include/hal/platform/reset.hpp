#pragma once

/// @defgroup reset Reset
/// What reset the chip, from the RCC CSR flags (bits 26 to 31 on F0 to F4,
/// L4, G4), read and cleared: call it once at start, before a watchdog can
/// fire again.
#include <hal/platform/detail/regs.hpp>
#include <hal/watchdog.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup reset
/// @{

/// What reset the chip last; reads and clears the RCC reset flags. Call it
/// once at start. A watchdog flag wins over PINRSTF, which every internal
/// reset also sets.
/// @return the cause; power_on for a brown-out or anything unflagged.
inline auto reset_cause() -> ResetCause {
  auto const csr = detail::get_reg<"rcc", "csr">(mcu::rcc);
  detail::set<"rcc", "csr">(mcu::rcc, detail::value<"rmvf">{1});

  // NRST is driven on every internal reset, so PINRSTF comes last.
  constexpr struct {
    unsigned   bit;
    ResetCause cause;
  } order[] = {
    {31, ResetCause::low_power},
    {30,      ResetCause::wwdg},
    {29,      ResetCause::iwdg},
    {28,  ResetCause::software},
    {27,  ResetCause::power_on},
    {26,       ResetCause::pin},
  };

  for (auto const &o : order) {
    if ((csr >> o.bit) & 1U) {
      return o.cause;
    }
  }
  return ResetCause::power_on; // BOR and the rest
}

/// @}
} // namespace erworks::hal
