#pragma once

/// @defgroup reset Reset
/// What reset the chip, from the flags in RCC CSR (CSR2 on C0, RSR on H5, H7
/// and N6), read and cleared: call it once at start, before a watchdog can
/// fire again.
#include <hal/platform/detail/regs.hpp>
#include <hal/watchdog.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup reset
/// @{

namespace detail {
  /// The bit of field F in RCC register R, 0 if R has none.
  template <stdx::ct_string R, stdx::ct_string F>
  constexpr std::uint32_t reset_flag = [] {
    if constexpr (has_field<"rcc", R, F, mcu::rcc>) {
      return field_mask<"rcc", R, F, mcu::rcc>;
    } else {
      return std::uint32_t{0};
    }
  }();

  /// The reset flags in RCC register R. The SVDs name a flag differently from
  /// part to part; one the part lacks is 0.
  template <stdx::ct_string R>
  struct reset_flags {
    /// The bits of those fields that R has.
    template <stdx::ct_string... Fs>
    static constexpr std::uint32_t any = (reset_flag<R, Fs> | ...);

    static constexpr auto low_power = any<"lpwrrstf", "lpwrstf">;
    static constexpr auto wwdg      = any<"wwdgrstf", "wwdg1rstf">;
    static constexpr auto iwdg =
      any<"iwdgrstf", "wdgrstf", "iwdg1rstf", "iwwdgrstf">;
    static constexpr auto software = any<"sftrstf">;
    static constexpr auto power_on = any<"porrstf", "pwrrstf", "borrstf">;
    static constexpr auto pin      = any<"pinrstf", "padrstf">;

    /// Reads the flags, then clears them (RMVF).
    static auto take() -> std::uint32_t {
      static_assert(iwdg != 0 and software != 0 and power_on != 0 and pin != 0,
                    "hal: unknown name of an RCC reset flag");
      auto const flags = get_reg<"rcc", R>(mcu::rcc);
      set<"rcc", R>(mcu::rcc, value<"rmvf">{1});
      return flags;
    }
  };

  constexpr auto select_reset_flags() {
    if constexpr (has_field<"rcc", "csr", "rmvf", mcu::rcc>) {
      return reset_flags<"csr">{};
    } else if constexpr (has_field<"rcc", "csr2", "rmvf", mcu::rcc>) { // C0
      return reset_flags<"csr2">{};
    } else { // H5, H7, N6
      return reset_flags<"rsr">{};
    }
  }
} // namespace detail

/// What reset the chip last; reads and clears the RCC reset flags. Call it
/// once at start. A watchdog flag wins over PINRSTF, which every internal
/// reset also sets.
/// @return the cause; power_on for a brown-out or anything unflagged.
inline auto reset_cause() -> ResetCause {
  using flags = decltype(detail::select_reset_flags());

  // NRST is driven on every internal reset, so PINRSTF comes last.
  constexpr struct {
    std::uint32_t mask;
    ResetCause    cause;
  } order[] = {
    {flags::low_power, ResetCause::low_power},
    {     flags::wwdg,      ResetCause::wwdg},
    {     flags::iwdg,      ResetCause::iwdg},
    { flags::software,  ResetCause::software},
    { flags::power_on,  ResetCause::power_on},
    {      flags::pin,       ResetCause::pin},
  };

  auto const set = flags::take();
  for (auto const &o : order) {
    if ((set & o.mask) != 0) {
      return o.cause;
    }
  }
  return ResetCause::power_on;
}

/// @}
} // namespace erworks::hal
