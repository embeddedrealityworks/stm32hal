#pragma once

/// @defgroup dma_v3 dma_v3
/// @ingroup ip
/// GPDMA, LPDMA and HPDMA channels (CxCR/CxTR1/CxTR2/CxBR1: H5, H7R/S, N6,
/// U3, U5, WBA): as dma_v1, one polled block between a peripheral register
/// and memory, the peripheral's request picked by REQSEL (the reference
/// manual's GPDMA request table). Channels count from 0.
///
/// start_circular repeats the block through one linked-list item that
/// reloads it and links to itself.
///
/// shortcut: the item lives in the driver's static RAM, so LPDMA (which reads
/// only its own SRAM) has no circular mode; place it there when LPDMA needs it.
#include <hal/platform/ip/dma_v1.hpp> // DmaDir, no_dma

#include <array>
#include <atomic>
#include <cstdint>
#include <optional>

namespace erworks::hal::ip {
/// @addtogroup dma_v3
/// @{

/// DMA v3 channel: a polled block transfer.
/// @tparam G the controller (`mcu::gpdma1`, `mcu::lpdma1`, `mcu::hpdma1`).
/// @tparam N the channel, from 0.
/// @tparam Request REQSEL.
template <auto G, unsigned N, unsigned Request>
struct dma_v3 {
  static constexpr auto instance = G;
  template <stdx::ct_string R>
  static constexpr auto reg = detail::indexed<"c", N> + R;
  static_assert(detail::has_reg<"gpdma", reg<"cr">, G>,
                "hal: no such DMA channel");
  static constexpr auto cr = reg<"cr">, sr = reg<"sr">, fcr = reg<"fcr">,
                        tr1 = reg<"tr1">, tr2 = reg<"tr2">, br1 = reg<"br1">,
                        sar = reg<"sar">, dar = reg<"dar">, lbar = reg<"lbar">,
                        llr         = reg<"llr">;
  /// CR: EN, RESET. TR1: SINC, DINC (by position, RM). TR2: DREQ (the
  /// destination is the peripheral; LPDMA has none). SR/FCR: TCF, DTEF, ULEF,
  /// USEF.
  static constexpr std::uint32_t en = 1U << 0, reset = 1U << 1, sinc = 1U << 3,
                                 dinc = 1U << 19,
                                 dreq =
                                   detail::has_field<"gpdma", tr2, "dreq", G>
                                     ? 1U << 10
                                     : 0U,
                                 tcf = 1U << 8, htf = 1U << 9,
                                 errors = 7U << 10, flags = 0x7F00U;
  static_assert(Request <= detail::field_mask<"gpdma", tr2, "reqsel", G>,
                "hal: REQSEL out of range");

  /// Turns the controller's clock on.
  static void init() {
    enable_clock<G>();
  }

  /// Starts moving n items between the peripheral register at periph (fixed)
  /// and mem (incrementing).
  /// @tparam Size bytes per item: 1, 2 or 4.
  /// @param extra more CR bits (done_irq).
  template <unsigned Size>
  static void start(DmaDir        dir,
                    std::uint32_t periph,
                    void const   *mem,
                    std::uint16_t n,
                    std::uint32_t extra = 0) {
    program<Size>(dir, periph, mem, n);
    detail::set_reg<"gpdma", cr>(G, extra | en);
  }

  /// start()'s extra bits for an interrupt when finished() has a result: TCIE,
  /// DTEIE, ULEIE, USEIE.
  static constexpr std::uint32_t done_irq = tcf | errors;

  /// How the block ended, and the channel is off; nullopt while it runs.
  /// @return nothing, or Error::bus (transfer, link or user setting error).
  static auto finished() -> std::optional<result<>> {
    auto const s = detail::get_reg<"gpdma", sr>(G);
    if ((s & errors) != 0) {
      return stop(Error::bus);
    }
    if ((s & tcf) != 0) {
      stop();
      return result<>{};
    }
    return std::nullopt;
  }

  /// Starts moving n items round and round between periph and mem until
  /// stop(), raising the channel's interrupt at the half (HTF) and the end
  /// (TCF) of mem; take_half() says which.
  /// @tparam Size bytes per item: 1, 2 or 4.
  /// @param n items in the whole buffer, even, 2 to 65534.
  template <unsigned Size>
  static void start_circular(DmaDir        dir,
                             std::uint32_t periph,
                             void const   *mem,
                             std::uint16_t n) {
    program<Size>(dir, periph, mem, n);
    auto const m =
      static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem));
    auto const self =
      static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(item.data()));
    // LLR: UB1, USA, UDA, ULL; the item holds BR1, SAR, DAR and LLR in that
    // order.
    auto const link =
      1U << 29 | 1U << 28 | 1U << 27 | 1U << 16 | (self & 0xFFFCU);
    auto const to_p = dir == DmaDir::to_peripheral;
    item = {std::uint32_t{n} * Size, to_p ? m : periph, to_p ? periph : m,
            link};
    detail::set_reg<"gpdma", lbar>(G, self & 0xFFFF'0000U);
    detail::set_reg<"gpdma", llr>(G, link);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    detail::set_reg<"gpdma", cr>(G, 1U << 9 | 1U << 8 | en); // HTIE, TCIE
  }

  /// The half of a circular buffer the channel has just finished, from its
  /// interrupt: 0 (HTF), 1 (TCF) or -1 (neither); clears the flag. An
  /// error stops the channel and gives -1.
  static auto take_half() -> int {
    auto const s = detail::get_reg<"gpdma", sr>(G);
    if ((s & errors) != 0) {
      stop();
      return -1;
    }
    // Both set: the irq ran late; the second half (TCF) is the newer one.
    if ((s & tcf) != 0) {
      detail::set_reg<"gpdma", fcr>(G, tcf | htf);
      return 1;
    }
    if ((s & htf) != 0) {
      detail::set_reg<"gpdma", fcr>(G, htf);
      return 0;
    }
    return -1;
  }

  /// Whether the channel is on.
  static auto running() -> bool {
    return (detail::get_reg<"gpdma", cr>(G) & en) != 0;
  }

  /// The channel's interrupt name, as the part's vector table spells it
  /// ("gpdma1_ch0", U3 "gpdma1_channel0").
  static constexpr auto irq_name =
    detail::exact_irq<stdx::ct_string{decltype(G)::name} +
                        stdx::ct_string{"_ch"} + detail::num<N>,
                      stdx::ct_string{decltype(G)::name} +
                        stdx::ct_string{"_channel"} + detail::num<N>>();

  /// Until the block has moved; then the channel is off.
  /// @return nothing, Error::bus (transfer, link or user setting error),
  /// Error::timeout (the channel is stopped).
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

  /// Resets the channel and clears its flags.
  static void stop() {
    detail::set_reg<"gpdma", cr>(G, reset);
    detail::set_reg<"gpdma", fcr>(G, flags);
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

private:
  /// The linked-list item start_circular reloads the block from.
  alignas(4) static inline std::array<std::uint32_t, 4> item{};

  /// Reset, flags cleared, one block set up (not linked); the channel stays
  /// off.
  template <unsigned Size>
  static void program(DmaDir        dir,
                      std::uint32_t periph,
                      void const   *mem,
                      std::uint16_t n) {
    static_assert(Size == 1 or Size == 2 or Size == 4);
    constexpr std::uint32_t w = Size / 2; // log2: 0, 1, 2
    auto const              m =
      static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem));
    auto const to_p = dir == DmaDir::to_peripheral;
    detail::set_reg<"gpdma", cr>(
      G, reset); // a channel stopped mid-block is idle after
    detail::set_reg<"gpdma", fcr>(G, flags);
    detail::set_reg<"gpdma", tr1>(G, w | w << 16 | (to_p ? sinc : dinc));
    detail::set_reg<"gpdma", tr2>(G, Request | (to_p ? dreq : 0U));
    detail::set_reg<"gpdma", br1>(G, std::uint32_t{n} * Size); // bytes
    detail::set_reg<"gpdma", sar>(G, to_p ? m : periph);
    detail::set_reg<"gpdma", dar>(G, to_p ? periph : m);
    detail::set_reg<"gpdma", llr>(
      G, 0); // the reset leaves it; a single block ends
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

  static auto stop(Error e) -> result<> {
    stop();
    return std::unexpected(e);
  }
};

/// @}
} // namespace erworks::hal::ip
