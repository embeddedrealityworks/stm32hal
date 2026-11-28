#pragma once

// Window watchdog (CR/CFR/SR): a 7-bit counter on PCLK1 / 4096 / 2^WDGTB
// that resets the chip when it drops from 0x40 to 0x3F, or when it is
// reloaded while still above the window W. Started, it cannot be stopped.
// At most 64 counts: about 58 ms at 36 MHz PCLK1, 42 ms at 50 MHz.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/watchdog.hpp>

#include <cstdint>

namespace erworks::hal::ip {

template <auto G, watchdog_config C>
struct wwdg_v1 {
  static constexpr std::uint64_t pclk = bus_hz<G>;
  static constexpr auto          ms   = [](milliseconds t) {
    return std::uint64_t{
      t.numerical_value_in(mp_units::si::milli<mp_units::si::second>)};
  };
  // shortcut: WDGTB up to 3 (/8), the F1/F3/F4 range; newer parts go to /128.
  static constexpr std::uint32_t tb = [] {
    std::uint32_t t = 0;
    while (t < 3 and ms(C.timeout) * pclk / (1000U * (4096U << t)) > 64U) {
      ++t;
    }
    return t;
  }();
  static constexpr std::uint64_t per_count = 1000U * (4096U << tb); // ms * pclk
  static constexpr std::uint64_t counts    = ms(C.timeout) * pclk / per_count;
  static_assert(counts <= 64, "hal: WWDG timeout too long (64 counts of PCLK1/32768)");
  static_assert(counts >= 1, "hal: WWDG timeout shorter than one count");
  static constexpr std::uint32_t t = 0x3FU + static_cast<std::uint32_t>(counts);
  // Rounded down, so a kick at C.window is never early.
  static constexpr std::uint64_t win = ms(C.window) * pclk / per_count;
  static_assert(win < counts, "hal: WWDG window past the timeout");
  static constexpr std::uint32_t w = t - static_cast<std::uint32_t>(win);

  static void start() {
    enable_clock<G>();
    if constexpr (detail::has_field<"wwdg", "cfr", "wdgtb0", G>) { // F4
      detail::set<"wwdg", "cfr">(G, detail::value<"w">{w},
                                 detail::value<"wdgtb0">{tb & 1U},
                                 detail::value<"wdgtb1">{tb >> 1U});
    } else {
      detail::set<"wwdg", "cfr">(G, detail::value<"w">{w},
                                 detail::value<"wdgtb">{tb});
    }
    kick();
  }

  // WDGA (set once, stays set) and the counter back to the top.
  static void kick() { detail::set_reg<"wwdg", "cr">(G, 0x80U | t); }
};

} // namespace erworks::hal::ip
