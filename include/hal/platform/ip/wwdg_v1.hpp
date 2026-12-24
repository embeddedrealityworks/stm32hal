#pragma once

/// @defgroup wwdg_v1 wwdg_v1
/// @ingroup ip
/// Window watchdog (CR/CFR/SR): a 7-bit counter on PCLK1 / 4096 / 2^WDGTB
/// that resets the chip when it drops from 0x40 to 0x3F, or when it is
/// reloaded while still above the window W. Started, it cannot be stopped.
/// At most 64 counts: about 58 ms at 36 MHz PCLK1, 42 ms at 50 MHz.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/watchdog.hpp>

#include <bit>
#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup wwdg_v1
/// @{

/// WWDG: a hal::watchdog with a window, on PCLK1 / 4096 / 2^WDGTB.
/// @tparam G the instance.
/// @tparam C timeout (at most 64 counts) and window.
template <auto G, watchdog_config C>
struct wwdg_v1 {
  /// The APB1 clock.
  static constexpr std::uint64_t pclk = bus_hz<G>;
  /// A duration in whole milliseconds.
  static constexpr auto          ms   = [](milliseconds t) {
    return std::uint64_t{
      t.numerical_value_in(mp_units::si::milli<mp_units::si::second>)};
  };
  /// WDGTB: the smallest prescaler with the timeout in 64 counts.
  /// shortcut: WDGTB up to 3 (/8), the F1/F3/F4 range; newer parts go to /128.
  static constexpr std::uint32_t tb = [] {
    std::uint32_t t = 0;
    while (t < 3 and ms(C.timeout) * pclk / (1000U * (4096U << t)) > 64U) {
      ++t;
    }
    return t;
  }();
  static constexpr std::uint64_t per_count =
    1000U * (4096U << tb); ///< One count, in ms * PCLK1 units.
  /// The timeout in counts, rounded down.
  static constexpr std::uint64_t counts = ms(C.timeout) * pclk / per_count;
  static_assert(counts <= 64,
                "hal: WWDG timeout too long (64 counts of PCLK1/32768)");
  static_assert(counts >= 1, "hal: WWDG timeout shorter than one count");
  /// T: the counter's start, 0x3F + counts.
  static constexpr std::uint32_t t = 0x3FU + static_cast<std::uint32_t>(counts);
  /// The window in counts, rounded down so a kick at C.window is never early.
  static constexpr std::uint64_t win = ms(C.window) * pclk / per_count;
  static_assert(win < counts, "hal: WWDG window past the timeout");
  /// W: kicks are allowed once the counter is at or below it.
  static constexpr std::uint32_t w = t - static_cast<std::uint32_t>(win);

  /// WDGTB's lowest bit; two one-bit fields on F4, F7, L0 and L1.
  static constexpr int tb_pos = [] {
    if constexpr (detail::has_field<"wwdg", "cfr", "wdgtb0", G>) {
      return std::countr_zero(detail::field_mask<"wwdg", "cfr", "wdgtb0", G>);
    } else {
      return std::countr_zero(detail::field_mask<"wwdg", "cfr", "wdgtb", G>);
    }
  }();

  /// Clock on, CFR (window, prescaler), then WDGA with the counter at T. Cannot
  /// be undone short of a reset.
  static void start() {
    enable_clock<G>();
    // The whole register: L1 and WL have EWI write-only, and writing 0 leaves
    // it as it is (only a reset clears it).
    detail::set_reg<"wwdg", "cfr">(G, w | tb << tb_pos);
    kick();
  }

  /// Reloads the counter to T (WDGA stays set).
  static void kick() {
    detail::set_reg<"wwdg", "cr">(G, 0x80U | t);
  }
};

/// @}
} // namespace erworks::hal::ip
