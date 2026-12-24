#pragma once

/// @defgroup iwdg_v1 iwdg_v1
/// @ingroup ip
/// Independent watchdog (KR/PR/RLR/SR, and WINR on F0/F3/L4...): clocked by
/// the LSI, so it keeps running when the main clock fails. Started, it cannot
/// be stopped; only a reset does.
#include <hal/platform/detail/regs.hpp>
#include <hal/watchdog.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>

namespace erworks::hal::ip {
/// @addtogroup iwdg_v1
/// @{

/// The nominal LSI: 40 kHz on F0/F1/F3, 32 kHz on the others.
/// shortcut: the nominal LSI (40 kHz F0/F1/F3, 32 kHz others; F1's is
/// 30-60 kHz), so timeouts are approximate; measure the LSI with a timer
/// when a tighter timeout matters.
inline constexpr std::uint32_t lsi_hz = [] {
  constexpr std::string_view f = mcu::config::mcu_family;
  return f == "f0" or f == "f1" or f == "f3" ? 40000U : 32000U;
}();

/// IWDG: a hal::watchdog on the LSI; prescaler and reload at compile time.
/// @tparam G the instance.
/// @tparam C timeout (window: parts with WINR only).
/// @tparam Lsi the LSI frequency the timeout is computed for.
template <auto G, watchdog_config C, std::uint32_t Lsi = lsi_hz>
struct iwdg_v1 {
  /// The timeout in LSI cycles.
  static constexpr std::uint32_t ticks =
    static_cast<std::uint32_t>(std::uint64_t{C.timeout.numerical_value_in(
                                 mp_units::si::milli<mp_units::si::second>)} *
                               Lsi / 1000U);
  /// PR: prescaler 4 << pr, the smallest with the reload in 12 bits.
  static constexpr std::uint32_t pr = [] {
    std::uint32_t p = 0;
    while (p < 6 and ticks > (4096U << (p + 2))) {
      ++p;
    }
    return p;
  }();
  static_assert(
    ticks <= (4096U << 8),
    "hal: IWDG timeout too long (max 26 s at 40 kHz, 32 s at 32 kHz)");
  static constexpr std::uint32_t div = 4U << pr; ///< The prescaler.
  static constexpr std::uint32_t rl =
    ticks / div > 0 ? ticks / div - 1 : 0; ///< RLR: the reload.

  /// The window in counter steps.
  static constexpr std::uint32_t win_ticks =
    static_cast<std::uint32_t>(std::uint64_t{C.window.numerical_value_in(
                                 mp_units::si::milli<mp_units::si::second>)} *
                               Lsi / 1000U / div);
  /// The part has WINR.
  static constexpr bool windowed = detail::has_reg<"iwdg", "winr", G>;
  static_assert(windowed or win_ticks == 0, "hal: this IWDG has no window");
  static_assert(win_ticks <= rl, "hal: IWDG window past the timeout");

  /// SR: PVU, RVU and WVU, the values crossing to the LSI domain. Newer parts
  /// have ONF there too, which stays set.
  static constexpr std::uint32_t updating = 0b111;

  /// Starts the watchdog (and the LSI), programs PR, RLR and WINR, reloads.
  /// Cannot be undone short of a reset.
  static void start() {
    detail::set_reg<"iwdg", "kr">(G, 0xCCCCU); // start (LSI on)
    detail::set_reg<"iwdg", "kr">(G, 0x5555U); // unlock PR, RLR, WINR
    detail::set_reg<"iwdg", "pr">(G, pr);
    detail::set_reg<"iwdg", "rlr">(G, rl);
    // Kicks are allowed once the counter is at or below WINR.
    if constexpr (windowed) {
      detail::set_reg<"iwdg", "winr">(G, rl - win_ticks);
    }
    // A few LSI cycles.
    static_cast<void>(detail::poll([] -> result<bool> {
      return (detail::get_reg<"iwdg", "sr">(G) & updating) == 0;
    }));
    kick();
  }

  /// Reloads the counter (KR 0xAAAA).
  static void kick() {
    detail::set_reg<"iwdg", "kr">(G, 0xAAAAU);
  }
};

/// @}
} // namespace erworks::hal::ip
