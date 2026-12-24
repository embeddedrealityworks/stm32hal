#pragma once

/// @defgroup crs_v1 crs_v1
/// @ingroup ip
/// CRS (C0, F0, G4, H5, H7, L0, L4, L5, U0, U3, U5, WB) trimming HSI48 on
/// the USB start of frame: CFGR at SYNCSRC 10 (USB SOF), RELOAD 47999 and
/// FELIM 34 (the reset values, 48 MHz from a 1 kHz SOF), then AUTOTRIMEN and
/// CEN. HSI48 itself is the clock tree's; USB must be running for SOFs.
///
/// shortcut: USB SOF only (no LSE or GPIO sync, no SYNCDIV), no interrupts;
/// synced() reads SYNCOKF and clears it. Add a source with the first board
/// without USB that needs a trimmed HSI48.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup crs_v1
/// @{

/// CRS.
/// @tparam G the instance (`mcu::crs`).
template <auto G>
struct crs_v1 {
  static_assert(detail::has_field<"crs", "cr", "autotrimen", G>,
                "hal: not a CRS instance");

  /// CFGR: SYNCPOL 0, SYNCSRC 10 (USB SOF), SYNCDIV 0, FELIM 0x22, RELOAD
  /// 0xBB7F.
  static constexpr std::uint32_t cfgr = 2U << 28 | 0x22U << 16 | 0xBB7FU;

  /// Clock, sync on USB SOF, automatic trimming on.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"crs", "cr">(
      G, detail::get_reg<"crs", "cr">(G) &
           ~(1U << 5 | 1U << 6)); // CEN off to configure
    detail::set_reg<"crs", "cfgr">(G, cfgr);
    detail::set_reg<"crs", "cr">(G, detail::get_reg<"crs", "cr">(G) | 1U << 6 |
                                      1U << 5); // AUTOTRIMEN, CEN
  }

  /// Whether a sync came within the tolerance since the last call (SYNCOKF,
  /// cleared).
  static auto synced() -> bool {
    bool const ok = (detail::get_reg<"crs", "isr">(G) & 1U) != 0;
    if (ok) {
      detail::set_reg<"crs", "icr">(G, 1U); // SYNCOKC
    }
    return ok;
  }
};

/// @}
} // namespace erworks::hal::ip
