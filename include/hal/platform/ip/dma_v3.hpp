#pragma once

/// @file
/// GPDMA, LPDMA and HPDMA channels (CxCR/CxTR1/CxTR2/CxBR1: H5, H7R/S, N6,
/// U3, U5, WBA): as dma_v1, one polled block between a peripheral register
/// and memory, the peripheral's request picked by REQSEL (the reference
/// manual's GPDMA request table). Channels count from 0.
///
/// shortcut: one linear block, no linked list, so no circular mode
/// (start_circular); add it with a two-item list when a stream needs it.
#include <hal/platform/ip/dma_v1.hpp> // DmaDir, no_dma

#include <atomic>
#include <cstdint>

namespace erworks::hal::ip {

/// DMA v3 channel: a polled block transfer.
/// @tparam G the controller (`mcu::gpdma1`, `mcu::lpdma1`, `mcu::hpdma1`).
/// @tparam N the channel, from 0.
/// @tparam Request REQSEL.
template <auto G, unsigned N, unsigned Request>
struct dma_v3 {
  static constexpr auto instance = G;
  template <stdx::ct_string R>
  static constexpr auto reg = detail::indexed<"c", N> + R;
  static_assert(detail::has_reg<"gpdma", reg<"cr">, G>, "hal: no such DMA channel");
  static constexpr auto cr = reg<"cr">, sr = reg<"sr">, fcr = reg<"fcr">, tr1 = reg<"tr1">, tr2 = reg<"tr2">,
                        br1 = reg<"br1">, sar = reg<"sar">, dar = reg<"dar">;
  /// CR: EN, RESET. TR1: SINC, DINC (by position, RM). TR2: DREQ (the
  /// destination is the peripheral; LPDMA has none). SR/FCR: TCF, DTEF, ULEF, USEF.
  static constexpr std::uint32_t en = 1U << 0, reset = 1U << 1, sinc = 1U << 3, dinc = 1U << 19,
                                 dreq = detail::has_field<"gpdma", tr2, "dreq", G> ? 1U << 10 : 0U,
                                 tcf = 1U << 8, errors = 7U << 10, flags = 0x7F00U;
  static_assert(Request <= detail::field_mask<"gpdma", tr2, "reqsel", G>, "hal: REQSEL out of range");

  /// Turns the controller's clock on.
  static void init() { enable_clock<G>(); }

  /// Starts moving n items between the peripheral register at periph (fixed)
  /// and mem (incrementing).
  /// @tparam Size bytes per item: 1, 2 or 4.
  template <unsigned Size>
  static void start(DmaDir dir, std::uint32_t periph, void const *mem, std::uint16_t n) {
    static_assert(Size == 1 or Size == 2 or Size == 4);
    constexpr std::uint32_t w = Size / 2; // log2: 0, 1, 2
    auto const m    = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem));
    auto const to_p = dir == DmaDir::to_peripheral;
    detail::set_reg<"gpdma", cr>(G, reset); // a channel stopped mid-block is idle after
    detail::set_reg<"gpdma", fcr>(G, flags);
    detail::set_reg<"gpdma", tr1>(G, w | w << 16 | (to_p ? sinc : dinc));
    detail::set_reg<"gpdma", tr2>(G, Request | (to_p ? dreq : 0U));
    detail::set_reg<"gpdma", br1>(G, std::uint32_t{n} * Size); // bytes
    detail::set_reg<"gpdma", sar>(G, to_p ? m : periph);
    detail::set_reg<"gpdma", dar>(G, to_p ? periph : m);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    detail::set_reg<"gpdma", cr>(G, en);
  }

  /// Until the block has moved; then the channel is off.
  /// @return nothing, Error::bus (transfer, link or user setting error),
  /// Error::timeout (the channel is stopped).
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while (true) {
      auto const s = detail::get_reg<"gpdma", sr>(G);
      if ((s & errors) != 0) {
        return stop(Error::bus);
      }
      if ((s & tcf) != 0) {
        stop();
        return {};
      }
      if (expired()) {
        return stop(Error::timeout);
      }
    }
  }

  /// Resets the channel and clears its flags.
  static void stop() {
    detail::set_reg<"gpdma", cr>(G, reset);
    detail::set_reg<"gpdma", fcr>(G, flags);
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

private:
  static auto stop(Error e) -> result<> {
    stop();
    return std::unexpected(e);
  }
};

} // namespace erworks::hal::ip
