#pragma once

/// @file
/// DMA with numbered channels (CCRx: F0, F1, F3, L1; with CSELR or DMAMUX
/// requests on C0, G0, G4, L0, L4, L5, U0, WB, WL; H7's BDMA): one transfer at a time
/// between a peripheral register and memory, polled to the end. The request
/// mapping is fixed by the part: the reference manual's DMA request table
/// says which channel serves which peripheral (F1: ADC1 is DMA1 channel 1,
/// SPI2 TX channel 5).
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/dma_route.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <atomic>
#include <cstdint>

namespace erworks::hal {

/// Transfer direction, seen from memory.
enum class DmaDir : std::uint8_t { to_memory, to_peripheral };

/// A driver's DMA parameter when it has none.
struct no_dma {};

namespace ip {

/// DMA v1 channel (F0, F1, F3, L1): one polled transfer at a time between a
/// peripheral register and memory.
/// @tparam G the controller (`mcu::dma1`, `mcu::dma2`).
/// @tparam N the channel, 1 to 8 (BDMA: 0 to 7).
/// @tparam Request the DMAMUX request or CSELR value; 0 where fixed.
template <auto G, unsigned N, unsigned Request = 0>
struct dma_v1 {
  /// H7's BDMA numbers its channels from 0 (CCR0), the others from 1.
  static constexpr unsigned first = detail::has_reg<"dma", "ccr0", G> ? 0U : 1U;
  static_assert(N >= first and N <= first + 7 and detail::has_reg<"dma", detail::indexed<"ccr", N>, G>,
                "hal: no such DMA channel");
  /// The controller instance.
  static constexpr auto     instance = G;
  static constexpr auto     ccr   = detail::indexed<"ccr", N>;   ///< Channel configuration register name.
  static constexpr auto     cndtr = detail::indexed<"cndtr", N>; ///< Item count register name.
  static constexpr auto     cpar  = detail::indexed<"cpar", N>;  ///< Peripheral address register name.
  static constexpr auto     cmar  = [] {                         ///< Memory address register name.
    if constexpr (detail::has_reg<"dma", detail::indexed<"cmar", N>, G>) {
      return detail::indexed<"cmar", N>;
    } else {
      return detail::indexed<"cm0ar", N>; // BDMA (double-buffered)
    }
  }();
  static constexpr unsigned shift = 4 * (N - first);                 ///< Flags GIF, TCIF, HTIF, TEIF in ISR/IFCR.

  /// Turns the controller's clock on and routes Request (DMAMUX, CSELR).
  static void init() {
    enable_clock<G>();
    dma_route<G, N - first, Request>();
  }

  /// Starts moving n items between the peripheral register at periph (fixed)
  /// and mem (incrementing).
  /// @tparam Size bytes per item: 1, 2 or 4.
  /// @param dir the direction.
  /// @param periph the peripheral register's bus address (detail::reg_address).
  /// @param mem the buffer; it must outlive the transfer.
  /// @param n items, 1 to 65535.
  template <unsigned Size>
  static void start(DmaDir dir, std::uint32_t periph, void const *mem,
                    std::uint16_t n) {
    static_assert(Size == 1 or Size == 2 or Size == 4);
    constexpr std::uint32_t size = Size / 2; // 0, 1, 2
    detail::set_reg<"dma", ccr>(G, 0); // the others are writable only when off
    detail::set_reg<"dma", "ifcr">(G, 0xFU << shift);
    detail::set_reg<"dma", cpar>(G, periph);
    detail::set_reg<"dma", cmar>(
      G, static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem)));
    detail::set_reg<"dma", cndtr>(G, n);
    // The buffer is in memory before the channel reads it.
    std::atomic_signal_fence(std::memory_order_seq_cst);
    auto const to_p = dir == DmaDir::to_peripheral ? 1U : 0U;
    detail::set_reg<"dma", ccr>(G, size << 10U | size << 8U | 1U << 7U |
                                     to_p << 4U | 1U);
  }

  /// Until the last item has moved; then the channel is off.
  /// @param timeout for the rest of the transfer.
  /// @return nothing, Error::bus on a transfer error (TEIF), Error::timeout
  /// (the channel is stopped).
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while (true) {
      auto const isr = detail::get_reg<"dma", "isr">(G) >> shift;
      if ((isr & 8U) != 0) { // TEIF: a bus error, the channel stopped
        return stop(Error::bus);
      }
      if ((isr & 2U) != 0) { // TCIF
        stop();
        return {};
      }
      if (expired()) {
        return stop(Error::timeout);
      }
    }
  }

  /// Turns the channel off and clears its flags.
  static void stop() {
    detail::set_reg<"dma", ccr>(G, 0);
    detail::set_reg<"dma", "ifcr">(G, 0xFU << shift);
    // What the channel wrote is read after this.
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

private:
  static auto stop(Error e) -> result<> {
    stop();
    return std::unexpected(e);
  }
};

} // namespace ip
} // namespace erworks::hal
