#pragma once

/// @defgroup ipcc_v1 ipcc_v1
/// @ingroup ip
/// IPCC (WB, WL) as a hal::mailbox, CPU1's side, simplex channels 1 to 6:
/// send() sets CHxS when C1TOC2SR shows the last one taken; pending() reads
/// C2TOC1SR; done() clears it with CHxC.
///
/// shortcut: CPU1 only, no interrupts (TXFIE, RXOIE) or half-duplex use.
/// Add them with the first app on CPU2 or with interrupts.
#include <hal/multicore.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <stm32/mcu.hpp>

#include <cstdint>

namespace erworks::hal::ip {
/// @addtogroup ipcc_v1
/// @{

/// IPCC, CPU1.
/// @tparam G the instance (`mcu::ipcc`).
template <auto G>
struct ipcc_v1 {
  static_assert(detail::has_reg<"ipcc", "c1scr", G>, "hal: not an IPCC");

  static constexpr unsigned channels = 6;
  /// CPU1 to CPU2 status: spelt C1TOC2SR, C1TO2SR (WB) or IC1TOC2SR (WL) by
  /// part.
  static constexpr auto     to_c2    = [] {
    if constexpr (detail::has_reg<"ipcc", "c1toc2sr", G>) {
      return stdx::ct_string{"c1toc2sr"};
    } else if constexpr (detail::has_reg<"ipcc", "c1to2sr", G>) {
      return stdx::ct_string{"c1to2sr"};
    } else {
      return stdx::ct_string{"ic1toc2sr"};
    }
  }();

  /// Clock on.
  static void init() {
    enable_clock<G>();
  }

  /// Channel ch (1 to 6) flagged to CPU2.
  /// @return false when CPU2 hasn't taken the last one, or ch out of range.
  static auto send(unsigned ch) -> bool {
    if (ch < 1 or ch > channels or
        (detail::get_reg<"ipcc", to_c2>(G) & bit(ch)) != 0) {
      return false;
    }
    detail::set_reg<"ipcc", "c1scr">(G, bit(ch) << 16); // CHxS
    return true;
  }

  /// Whether CPU2 flagged channel ch.
  static auto pending(unsigned ch) -> bool {
    return ch >= 1 and ch <= channels and
           (detail::get_reg<"ipcc", "c2toc1sr">(G) & bit(ch)) != 0;
  }

  /// Channel ch taken: CPU2 may send again.
  static void done(unsigned ch) {
    if (ch >= 1 and ch <= channels) {
      detail::set_reg<"ipcc", "c1scr">(G, bit(ch)); // CHxC
    }
  }

private:
  static constexpr auto bit(unsigned ch) -> std::uint32_t {
    return 1U << (ch - 1);
  }
};

/// @}
} // namespace erworks::hal::ip
