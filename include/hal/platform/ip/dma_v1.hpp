#pragma once

// DMA with numbered channels (CCRx, F0, F1, F3, L1): one transfer at a time
// between a peripheral register and memory, polled to the end. The request
// mapping is fixed by the part: the reference manual's DMA request table
// says which channel serves which peripheral (F1: ADC1 is DMA1 channel 1,
// SPI2 TX channel 5).
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <atomic>
#include <cstdint>

namespace erworks::hal {

enum class DmaDir : std::uint8_t { to_memory, to_peripheral };

// A driver's DMA parameter when it has none.
struct no_dma {};

namespace ip {

template <auto G, unsigned N>
struct dma_v1 {
  static_assert(N >= 1 and N <= 7, "hal: DMA channel 1 to 7");
  static constexpr auto     instance = G;
  static constexpr auto     ccr   = detail::indexed<"ccr", N>;
  static constexpr auto     cndtr = detail::indexed<"cndtr", N>;
  static constexpr auto     cpar  = detail::indexed<"cpar", N>;
  static constexpr auto     cmar  = detail::indexed<"cmar", N>;
  static constexpr unsigned shift = 4 * (N - 1); // GIF, TCIF, HTIF, TEIF

  static void init() { enable_clock<G>(); }

  // n items of Size bytes (1, 2 or 4) between the peripheral register at
  // periph (fixed) and mem (incrementing).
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

  // Until the last item has moved; then the channel is off.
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
