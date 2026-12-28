#pragma once

/// @defgroup mdma_v1 mdma_v1
/// @ingroup ip
/// MDMA channels (H7, N6): as dma_v1, one polled block between a peripheral
/// register and memory, one item per request on the trigger TSEL (the
/// reference manual's MDMA trigger table). Channels count from 0. Memory in
/// the TCMs (0x0000_0000, 0x2000_0000) goes over the AHBS bus, the rest AXI.
#include <hal/platform/ip/dma_v1.hpp> // DmaDir, no_dma

#include <atomic>
#include <cstdint>
#include <optional>

namespace erworks::hal::ip {
/// @addtogroup mdma_v1
/// @{

/// MDMA channel: a polled block transfer.
/// @tparam G the controller (`mcu::mdma`).
/// @tparam N the channel, 0 to 15.
/// @tparam Trigger TSEL.
template <auto G, unsigned N, unsigned Trigger>
struct mdma_v1 {
  static constexpr auto instance = G;
  template <stdx::ct_string R>
  static constexpr auto reg = detail::indexed<"c", N> + R;
  static_assert(detail::has_reg<"mdma", reg<"cr">, G>,
                "hal: no such MDMA channel");
  static_assert(Trigger <= 63, "hal: TSEL 0 to 63");
  static constexpr auto cr = reg<"cr">, isr = reg<"isr">, ifcr = reg<"ifcr">,
                        tcr = reg<"tcr">, bndtr = reg<"bndtr">,
                        sar = reg<"sar">, dar = reg<"dar">, tbr = reg<"tbr">;
  /// ISR/IFCR: TEIF 0, CTCIF 1 (channel transfer complete), all five 0x1F.
  static constexpr std::uint32_t en = 1U, teif = 1U << 0, ctcif = 1U << 1,
                                 flags = 0x1FU;
  static constexpr std::uint32_t
    sbus = 1U << 16,
    dbus = 1U << 17; ///< TBR: AHBS/TCM for source, destination.

  static void init() {
    enable_clock<G>();
  }

  /// Starts moving n items between the peripheral register at periph (fixed)
  /// and mem (incrementing).
  /// @tparam Size bytes per item: 1, 2 or 4.
  template <unsigned Size>
  static void
    start(DmaDir dir, std::uint32_t periph, void const *mem, std::uint16_t n) {
    static_assert(Size == 1 or Size == 2 or Size == 4);
    constexpr std::uint32_t w = Size / 2;
    auto const              m =
      static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem));
    auto const              to_p = dir == DmaDir::to_peripheral;
    auto const              tcm  = m < 0x0001'0000U or (m >> 24) == 0x20U;
    constexpr std::uint32_t inc  = 2U; // SINC/DINC: increment by SINCOS/DINCOS
    detail::set_reg<"mdma", cr>(G, 0);
    detail::set_reg<"mdma", ifcr>(G, flags);
    // TRGM 0: one buffer (TLEN + 1 bytes: one item) per trigger.
    detail::set_reg<"mdma", tcr>(G, (to_p ? inc : inc << 2) | w << 4 | w << 6 |
                                      w << 8 | w << 10 | (Size - 1) << 18);
    detail::set_reg<"mdma", bndtr>(G, std::uint32_t{n} * Size);
    detail::set_reg<"mdma", sar>(G, to_p ? m : periph);
    detail::set_reg<"mdma", dar>(G, to_p ? periph : m);
    detail::set_reg<"mdma", tbr>(G,
                                 Trigger | (tcm ? (to_p ? sbus : dbus) : 0U));
    std::atomic_signal_fence(std::memory_order_seq_cst);
    detail::set_reg<"mdma", cr>(G, en);
  }

  /// How the block ended, and the channel is off; nullopt while it runs.
  /// @return nothing, or Error::bus (TEIF).
  static auto finished() -> std::optional<result<>> {
    auto const s = detail::get_reg<"mdma", isr>(G);
    if ((s & teif) != 0) {
      return stop(Error::bus);
    }
    if ((s & ctcif) != 0) {
      stop();
      return result<>{};
    }
    return std::nullopt;
  }

  /// Until the block has moved; then the channel is off.
  /// @return nothing, Error::bus (TEIF), Error::timeout (the channel is
  /// stopped).
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while (true) {
      if (auto const r = finished()) {
        return *r;
      }
      if (expired()) {
        return stop(Error::timeout);
      }
    }
  }

  static void stop() {
    detail::set_reg<"mdma", cr>(G, 0);
    detail::set_reg<"mdma", ifcr>(G, flags);
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

private:
  static auto stop(Error e) -> result<> {
    stop();
    return std::unexpected(e);
  }
};

/// @}
} // namespace erworks::hal::ip
