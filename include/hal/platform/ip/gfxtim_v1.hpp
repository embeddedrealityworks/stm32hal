#pragma once

/// @defgroup gfxtim_v1 gfxtim_v1
/// @ingroup ip
/// GFXTIM, after ST's HAL (HAL_GFXTIM_Init, _ClockGenerator_Config,
/// _AbsoluteTimer_Reset, _Start, _GetCounter): the absolute frame and line
/// counters clocked by a display's sync edges, to pace drawing to the panel.
///
/// - init(config): CR SYNCS (which hsync/vsync pair: the reference manual's
///   interconnect table), CGCR line clock (LCS) and frame clock (FCS) from the
///   chosen edges, counters reset (FAFCR, FALCR) and started (AFCEN, ALCEN).
/// - frames(), lines(): AFCR (20 bits), ALCR (12 bits).
/// - wait_frame(t): until the frame counter moves, or Error::timeout.
///
/// shortcut: absolute counters only, polled: no clock generator counters
/// (LCC/FCC), compares, relative timers, event generators, watchdog or
/// interrupts; TE from the pad (TES 0) only. Add them when a panel needs
/// line-exact tearing control.
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup gfxtim_v1
/// @{

/// A sync edge that clocks a GFXTIM counter (CGCR LCS/FCS encoding).
enum class gfxtim_edge : std::uint8_t {
  hsync_rising = 2,
  hsync_falling,
  vsync_rising,
  vsync_falling,
  te_rising,
  te_falling,
};

/// GFXTIM settings.
struct gfxtim_config {
  std::uint8_t sync  = 0; ///< SYNCS: hsync/vsync pair 0-3.
  gfxtim_edge  line  = gfxtim_edge::hsync_rising; ///< Clocks the line counter.
  gfxtim_edge  frame = gfxtim_edge::vsync_rising; ///< Clocks the frame counter.
};

/// GFXTIM.
/// @tparam G the instance (`mcu::gfxtim`).
template <auto G>
struct gfxtim_v1 {
  /// Starts both absolute counters from 0.
  /// @return Error::denied: sync past 3.
  static auto init(gfxtim_config const &c) -> result<> {
    if (c.sync > 3) {
      return std::unexpected(Error::denied);
    }
    enable_clock<G>();
    set<"tdr">(1U << 0 | 1U << 4); // AFCDIS, ALCDIS
    set<"cr">(std::uint32_t{c.sync} << 8);
    set<"cgcr">(static_cast<std::uint32_t>(c.line) |
                static_cast<std::uint32_t>(c.frame) << 16);
    set<"tcr">(1U << 1 | 1U << 5); // FAFCR, FALCR
    set<"tcr">(1U << 0 | 1U << 4); // AFCEN, ALCEN
    return {};
  }

  /// Frames counted since init (wraps at 2^20).
  static auto frames() -> std::uint32_t {
    return detail::get_reg<"gfxtim", "afcr">(G) & 0xFFFFFU;
  }

  /// Lines counted since init (wraps at 4096).
  static auto lines() -> std::uint32_t {
    return detail::get_reg<"gfxtim", "alcr">(G) & 0xFFFU;
  }

  /// Waits for the next frame edge.
  /// @return Error::timeout: no frame within t (no sync running).
  static auto wait_frame(milliseconds t) -> result<> {
    auto const f     = frames();
    auto const start = clock{}.now();
    while (frames() == f) {
      if (clock{}.now() - start > t) {
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }

private:
  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<"gfxtim", R>(G, v);
  }
};

/// @}
} // namespace erworks::hal::ip
