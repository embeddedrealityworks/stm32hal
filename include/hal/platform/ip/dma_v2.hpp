#pragma once

// DMA with streams (SxCR, F2, F4, F7): as dma_v1, the stream taking one of
// eight request lines (CHSEL) and running in direct mode (no FIFO). The
// reference manual's request table gives stream and channel (F4: SPI2 TX is
// DMA1 stream 4 channel 0, ADC1 DMA2 stream 0 channel 0).
#include <hal/platform/ip/dma_v1.hpp>

#include <array>
#include <atomic>
#include <cstdint>

namespace erworks::hal::ip {

template <auto G, unsigned N, unsigned Ch>
struct dma_v2 {
  static_assert(N <= 7 and Ch <= 7, "hal: DMA stream and channel 0 to 7");
  static constexpr auto instance = G;
  static constexpr bool high     = N >= 4; // HISR/HIFCR
  static constexpr auto cr   = stdx::ct_string{"s"} + detail::num<N> + stdx::ct_string{"cr"};
  static constexpr auto ndtr = stdx::ct_string{"s"} + detail::num<N> + stdx::ct_string{"ndtr"};
  static constexpr auto par  = stdx::ct_string{"s"} + detail::num<N> + stdx::ct_string{"par"};
  static constexpr auto m0ar = stdx::ct_string{"s"} + detail::num<N> + stdx::ct_string{"m0ar"};
  // Streams 0-3 in LISR/LIFCR, 4-7 in HISR/HIFCR, six flags each:
  // FEIF, -, DMEIF, TEIF, HTIF, TCIF.
  static constexpr unsigned shift = std::array{0U, 6U, 16U, 22U}[N % 4];

  static void init() { enable_clock<G>(); }

  template <unsigned Size>
  static void start(DmaDir dir, std::uint32_t periph, void const *mem,
                    std::uint16_t n) {
    static_assert(Size == 1 or Size == 2 or Size == 4);
    constexpr std::uint32_t size = Size / 2;
    detail::set_reg<"dma", cr>(G, 0);
    // EN reads 1 until the stream has finished its current beat.
    static_cast<void>(detail::poll(
      [] -> result<bool> { return detail::get<"dma", cr, "en">(G) == 0; }));
    clear();
    detail::set_reg<"dma", par>(G, periph);
    detail::set_reg<"dma", m0ar>(
      G, static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem)));
    detail::set_reg<"dma", ndtr>(G, n);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    auto const to_p = dir == DmaDir::to_peripheral ? 1U : 0U;
    detail::set_reg<"dma", cr>(G, Ch << 25U | size << 13U | size << 11U |
                                    1U << 10U | to_p << 6U | 1U);
  }

  // As dma_v1::wait. FEIF and DMEIF are not errors in direct mode: the
  // stream goes on.
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while (true) {
      auto const isr = isr_bits();
      if ((isr & 8U) != 0) { // TEIF
        return stop(Error::bus);
      }
      if ((isr & 0x20U) != 0) { // TCIF
        stop();
        return {};
      }
      if (expired()) {
        return stop(Error::timeout);
      }
    }
  }

  static void stop() {
    detail::set_reg<"dma", cr>(G, 0);
    clear();
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

private:
  static void clear() {
    if constexpr (not high) {
      detail::set_reg<"dma", "lifcr">(G, 0x3DU << shift);
    } else {
      detail::set_reg<"dma", "hifcr">(G, 0x3DU << shift);
    }
  }

  static auto isr_bits() -> std::uint32_t {
    if constexpr (not high) {
      return detail::get_reg<"dma", "lisr">(G) >> shift;
    } else {
      return detail::get_reg<"dma", "hisr">(G) >> shift;
    }
  }

  static auto stop(Error e) -> result<> {
    stop();
    return std::unexpected(e);
  }
};

} // namespace erworks::hal::ip
