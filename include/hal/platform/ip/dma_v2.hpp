#pragma once

/// @defgroup dma_v2 dma_v2
/// @ingroup ip
/// DMA with streams (SxCR, F2, F4, F7, H7 through DMAMUX): as dma_v1, the
/// stream taking one of eight request lines (CHSEL) and running in direct mode
/// (no FIFO). The reference manual's request table gives stream and channel
/// (F4: SPI2 TX is DMA1 stream 4 channel 0, ADC1 DMA2 stream 0 channel 0).
#include <hal/platform/ip/dma_route.hpp>
#include <hal/platform/ip/dma_v1.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <optional>

namespace erworks::hal::ip {
/// @addtogroup dma_v2
/// @{

/// DMA v2 stream (F2, F4, F7) in direct mode: as dma_v1, the stream taking
/// one of eight request lines.
/// @tparam G the controller (`mcu::dma1`, `mcu::dma2`).
/// @tparam N the stream, 0 to 7.
/// @tparam Ch the channel select (CHSEL), 0 to 7.
template <auto G, unsigned N, unsigned Ch>
struct dma_v2 {
  /// H7: no CHSEL; Ch is the DMAMUX request, routed by init().
  static constexpr bool chsel =
    detail::has_field<"dma",
                      detail::indexed<"s", N> + stdx::ct_string{"cr"},
                      "chsel",
                      G>;
  static_assert(N <= 7 and (Ch <= 7 or not chsel),
                "hal: DMA stream and channel 0 to 7");
  /// The controller instance.
  static constexpr auto instance = G;
  static constexpr bool high =
    N >= 4; ///< Flags in HISR/HIFCR (streams 4-7), else LISR/LIFCR.
  static constexpr auto cr =
    stdx::ct_string{"s"} + detail::num<N> +
    stdx::ct_string{"cr"}; ///< Stream configuration register name.
  static constexpr auto ndtr =
    stdx::ct_string{"s"} + detail::num<N> +
    stdx::ct_string{"ndtr"}; ///< Item count register name.
  static constexpr auto par =
    stdx::ct_string{"s"} + detail::num<N> +
    stdx::ct_string{"par"}; ///< Peripheral address register name.
  static constexpr auto m0ar =
    stdx::ct_string{"s"} + detail::num<N> +
    stdx::ct_string{"m0ar"}; ///< Memory address register name.
  /// Streams 0-3 in LISR/LIFCR, 4-7 in HISR/HIFCR, six flags each:
  /// FEIF, -, DMEIF, TEIF, HTIF, TCIF.
  static constexpr unsigned shift = std::array{0U, 6U, 16U, 22U}[N % 4];

  /// Turns the controller's clock on; routes the request (H7: DMAMUX).
  static void init() {
    enable_clock<G>();
    if constexpr (not chsel) {
      dma_route<G, N, Ch>();
    }
  }

  /// Starts moving n items between the peripheral register at periph (fixed)
  /// and mem (incrementing); waits for the stream to be off first.
  /// @tparam Size bytes per item: 1, 2 or 4.
  /// @param dir the direction.
  /// @param periph the peripheral register's bus address (detail::reg_address).
  /// @param mem the buffer; it must outlive the transfer.
  /// @param n items, 1 to 65535.
  /// @param extra more CR bits (start_circular's).
  template <unsigned Size>
  static void start(DmaDir        dir,
                    std::uint32_t periph,
                    void const   *mem,
                    std::uint16_t n,
                    std::uint32_t extra = 0) {
    static_assert(Size == 1 or Size == 2 or Size == 4);
    constexpr std::uint32_t size = Size / 2;
    detail::set_reg<"dma", cr>(G, 0);
    // EN reads 1 until the stream has finished its current beat.
    static_cast<void>(detail::poll([] -> result<bool> {
      return detail::get<"dma", cr, "en">(G) == 0;
    }));
    clear();
    detail::set_reg<"dma", par>(G, periph);
    detail::set_reg<"dma", m0ar>(
      G, static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem)));
    detail::set_reg<"dma", ndtr>(G, n);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    auto const to_p = dir == DmaDir::to_peripheral ? 1U : 0U;
    detail::set_reg<"dma", cr>(G, (chsel ? Ch : 0U) << 25U | size << 13U |
                                    size << 11U | 1U << 10U | to_p << 6U |
                                    extra | 1U);
  }

  /// Turns the stream's FIFO on, whole: for a peripheral that asks for bursts
  /// (SDIO), with start()'s extra burst_bits.
  static void use_fifo() {
    detail::set_reg<"dma", cr>(G, 0); // FCR is writable only while off
    static_cast<void>(detail::poll([] -> result<bool> {
      return detail::get<"dma", cr, "en">(G) == 0;
    }));
    detail::set_reg<"dma", stdx::ct_string{"s"} + detail::num<N> +
                             stdx::ct_string{"fcr"}>(G, 7U); // DMDIS, FTH full
  }

  /// PBURST 4 beats, PL very high, PFCTRL: the peripheral says when it ends,
  /// and n doesn't count. Memory goes in single words: any aligned one will do.
  static constexpr std::uint32_t burst_bits = 1U << 21U | 3U << 16U | 1U << 5U;

  /// Starts moving n items round and round between periph and mem until
  /// stop(), raising the stream's interrupt at the half (HTIF) and the end
  /// (TCIF) of mem; take_half() says which.
  /// @tparam Size bytes per item: 1, 2 or 4.
  /// @param dir the direction.
  /// @param periph the peripheral register's bus address.
  /// @param mem the buffer, two halves; it must outlive the transfer.
  /// @param n items in the whole buffer, even, 2 to 65534.
  template <unsigned Size>
  static void start_circular(DmaDir        dir,
                             std::uint32_t periph,
                             void const   *mem,
                             std::uint16_t n) {
    // CIRC (writable only while EN is 0, so in the one write), TCIE, HTIE.
    start<Size>(dir, periph, mem, n, 1U << 8U | 1U << 4U | 1U << 3U);
  }

  /// The half of a circular buffer the stream has just finished, from its
  /// interrupt: 0 (HTIF), 1 (TCIF) or -1 (neither); clears the flag. A
  /// transfer error (TEIF) stops the stream and gives -1.
  /// @return the finished half, or -1.
  static auto take_half() -> int {
    auto const isr = isr_bits();
    if ((isr & 8U) != 0) {
      stop();
      return -1;
    }
    // Both set: the irq ran late; the second half (TCIF) is the newer one.
    if ((isr & 0x20U) != 0) {
      clear_flags(0x20U | 0x10U);
      return 1;
    }
    if ((isr & 0x10U) != 0) {
      clear_flags(0x10U);
      return 0;
    }
    return -1;
  }

  /// Whether the stream is moving.
  static auto running() -> bool {
    return detail::get<"dma", cr, "en">(G) != 0;
  }

  /// The stream's interrupt name, as the part's vector table spells it
  /// ("dma1_stream4"; H7 "dma_str0" for DMA1, "dma2_str0").
  static constexpr auto irq_name =
    detail::exact_irq<stdx::ct_string{decltype(G)::name} +
                        stdx::ct_string{"_stream"} + detail::num<N>,
                      stdx::ct_string{decltype(G)::name} +
                        stdx::ct_string{"_str"} + detail::num<N>,
                      stdx::ct_string{"dma_str"} + detail::num<N>>();

  /// start()'s extra bits for an interrupt when finished() has a result: TCIE,
  /// TEIE.
  static constexpr std::uint32_t done_irq = 1U << 4U | 1U << 2U;

  /// How the transfer ended, and the stream is off; nullopt while it runs.
  /// FEIF and DMEIF are not errors in direct mode: the stream goes on.
  /// @return nothing, or Error::bus on a transfer error (TEIF).
  static auto finished() -> std::optional<result<>> {
    auto const isr = isr_bits();
    if ((isr & 8U) != 0) { // TEIF
      return stop(Error::bus);
    }
    if ((isr & 0x20U) != 0) { // TCIF
      stop();
      return result<>{};
    }
    return std::nullopt;
  }

  /// Until the last item has moved; then the stream is off.
  /// @param timeout for the rest of the transfer.
  /// @return nothing, Error::bus on a transfer error (TEIF), Error::timeout
  /// (the stream is stopped).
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

  /// Turns the stream off and clears its flags.
  static void stop() {
    detail::set_reg<"dma", cr>(G, 0);
    clear();
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

private:
  static void clear() {
    clear_flags(0x3DU);
  }

  static void clear_flags(std::uint32_t f) {
    if constexpr (not high) {
      detail::set_reg<"dma", "lifcr">(G, f << shift);
    } else {
      detail::set_reg<"dma", "hifcr">(G, f << shift);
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

/// @}
} // namespace erworks::hal::ip
