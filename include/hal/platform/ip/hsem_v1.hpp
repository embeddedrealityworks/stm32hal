#pragma once

/// @defgroup hsem_v1 hsem_v1
/// @ingroup ip
/// HSEM (H7, WB, WL) as a hal::hardware_semaphore, one-step locks: reading
/// RLRx takes semaphore x if it was free and returns LOCK with the taker's
/// core ID; it is ours when that is our ID and process 0. unlock() writes
/// Rx with our ID and LOCK clear.
///
/// The core ID is the bus master's: H7 CM7 3 (CM4 1), WB and WL CPU1 4
/// (CPU2 8), the CPU1 one by default; build CPU2 code with Core set.
///
/// shortcut: one-step locks only (process ID 0), no interrupts or
/// clear-all (CR/KEYR); WBA's HSEM (security, privilege) is refused.
#include <hal/multicore.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>
#include <string_view>
#include <utility>

namespace erworks::hal::ip {
/// @addtogroup hsem_v1
/// @{

/// CPU1's HSEM core ID by family.
inline constexpr std::uint32_t hsem_cpu1 =
  std::string_view{mcu::config::mcu_family} == "h7" ? 3U : 4U;

/// HSEM.
/// @tparam G the instance (`mcu::hsem`).
/// @tparam Core this core's ID.
template <auto G, std::uint32_t Core = hsem_cpu1>
struct hsem_v1 {
  static_assert(detail::has_reg<"hsem", "rlr0", G>, "hal: not an HSEM");
  static_assert(not detail::has_field<"hsem", "r0", "lockid", G>,
                "hal: WBA's HSEM (LOCKID, security) is not supported");

  template <unsigned I>
  static constexpr auto r = stdx::ct_string{"r"} + detail::num<I>;
  template <unsigned I>
  static constexpr auto rlr = stdx::ct_string{"rlr"} + detail::num<I>;

  /// How many: 32 (H7, WB) or 16 (WL).
  static constexpr unsigned count = [] {
    return [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      return (0U + ... + (detail::has_reg<"hsem", r<I>, G> ? 1U : 0U));
    }(std::make_integer_sequence<unsigned, 32>{});
  }();

  static constexpr std::uint32_t lock = 1U << 31, mine = lock | Core << 8;

  /// Clock on.
  static void init() {
    if constexpr (detail::has_enable<G>) {
      enable_clock<G>();
    }
  }

  /// Semaphore i taken now, or false (taken by another, or i past count).
  static auto try_lock(unsigned i) -> bool {
    bool ok = false;
    each(i, [&]<unsigned I> {
      ok = detail::get_reg<"hsem", rlr<I>>(G) == mine;
    });
    return ok;
  }

  /// Semaphore i released (nothing if not ours).
  static void unlock(unsigned i) {
    each(i, [&]<unsigned I> {
      detail::set_reg<"hsem", r<I>>(G, Core << 8);
    });
  }

private:
  template <typename F>
  static void each(unsigned i, F &&f) {
    [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      static_cast<void>(
        ((i == I ? (f.template operator()<I>(), true) : false) or ...));
    }(std::make_integer_sequence<unsigned, count>{});
  }
};

/// @}
} // namespace erworks::hal::ip
