#pragma once

/// @defgroup dma_v1 dma_v1
/// @ingroup ip
/// DMA with numbered channels (CCRx: F0, F1, F3, L1; with CSELR or DMAMUX
/// requests on C0, G0, G4, L0, L4, L5, U0, WB, WL; H7's BDMA): one transfer at
/// a time between a peripheral register and memory, polled to the end. The
/// request mapping is fixed by the part: the reference manual's DMA request
/// table says which channel serves which peripheral (F1: ADC1 is DMA1 channel
/// 1, SPI2 TX channel 5).
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/dma_route.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <irq_numbers.hpp> // generated from the part's irq_vector.cpp

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <optional>
#include <string_view>

namespace erworks::hal {
/// @addtogroup dma_v1
/// @{

namespace detail {
  /// The part's vector table has Name exactly.
  template <stdx::ct_string Name>
  constexpr bool has_exact_irq =
    std::ranges::any_of(device_irqs, [](irq_entry const &e) {
      return e.name == std::string_view{Name};
    });

  /// The first of First, More... that the vector table has exactly, else First
  /// (find_irq's fallbacks would take a neighbouring channel's vector).
  template <stdx::ct_string First, stdx::ct_string... More>
  constexpr auto exact_irq() {
    if constexpr (has_exact_irq<First> or not(has_exact_irq<More> or ...)) {
      return First;
    } else {
      return exact_irq<More...>();
    }
  }

  /// Whether vector irq serves channel n of controller dma. It can list
  /// several, or give the first and last: "dma1_channel4_5_6_7_dmamux_dma2_
  /// channel1_2", "dma1_channel4_7".
  constexpr auto serves_channel(std::string_view irq,
                                std::string_view dma,
                                unsigned         n) -> bool {
    bool     ours = false;
    unsigned last = 0;
    bool     any  = false; // a channel of ours before this one
    while (not irq.empty()) {
      auto tok = irq.substr(0, irq.find('_'));
      irq.remove_prefix(std::min(irq.size(), tok.size() + 1));
      if (tok.find("dma") != std::string_view::npos) {
        ours = tok == dma;
        any  = false;
        continue;
      }
      if (tok.starts_with("ch")) {
        tok.remove_prefix(
          std::min(tok.size(), tok.find_first_of("0123456789")));
      }
      if (not ours or tok.size() != 1 or tok[0] < '0' or tok[0] > '9') {
        continue;
      }
      auto const k = static_cast<unsigned>(tok[0] - '0');
      if (k == n or (any and std::min(last, k) < n and n < std::max(last, k))) {
        return true;
      }
      last = k;
      any  = true;
    }
    return false;
  }
} // namespace detail

/// Transfer direction, seen from memory.
enum class DmaDir : std::uint8_t { to_memory, to_peripheral };

/// A driver's DMA parameter when it has none.
struct no_dma {};

namespace ip {
  /// @addtogroup dma_v1
  /// @{

  /// DMA v1 channel (F0, F1, F3, L1): one polled transfer at a time between a
  /// peripheral register and memory.
  /// @tparam G the controller (`mcu::dma1`, `mcu::dma2`).
  /// @tparam N the channel, 1 to 8 (BDMA: 0 to 7).
  /// @tparam Request the DMAMUX request or CSELR value; 0 where fixed.
  template <auto G, unsigned N, unsigned Request = 0>
  struct dma_v1 {
    /// H7's BDMA numbers its channels from 0 (CCR0), the others from 1.
    static constexpr unsigned first =
      detail::has_reg<"dma", "ccr0", G> ? 0U : 1U;
    static_assert(N >= first and N <= first + 7 and
                    detail::has_reg<"dma", detail::indexed<"ccr", N>, G>,
                  "hal: no such DMA channel");
    /// The controller instance.
    static constexpr auto instance = G;
    static constexpr auto ccr =
      detail::indexed<"ccr", N>; ///< Channel configuration register name.
    static constexpr auto cndtr =
      detail::indexed<"cndtr", N>; ///< Item count register name.
    static constexpr auto cpar =
      detail::indexed<"cpar", N>;     ///< Peripheral address register name.
    static constexpr auto cmar = [] { ///< Memory address register name.
      if constexpr (detail::has_reg<"dma", detail::indexed<"cmar", N>, G>) {
        return detail::indexed<"cmar", N>;
      } else {
        return detail::indexed<"cm0ar", N>; // BDMA (double-buffered)
      }
    }();
    static constexpr unsigned shift =
      4 * (N - first); ///< Flags GIF, TCIF, HTIF, TEIF in ISR/IFCR.

    /// Turns the controller's clock on and routes Request (DMAMUX, CSELR).
    static void init() {
      enable_clock<G>();
      dma_route<G, N - first, Request>();
    }

    /// Starts moving n items between the peripheral register at periph (fixed)
    /// and mem (incrementing).
    /// @tparam Size bytes per item: 1, 2 or 4.
    /// @param dir the direction.
    /// @param periph the peripheral register's bus address
    /// (detail::reg_address).
    /// @param mem the buffer; it must outlive the transfer.
    /// @param n items, 1 to 65535.
    /// @param extra more CCR bits (done_irq).
    template <unsigned Size>
    static void start(DmaDir        dir,
                      std::uint32_t periph,
                      void const   *mem,
                      std::uint16_t n,
                      std::uint32_t extra = 0) {
      program(periph, mem, n);
      detail::set_reg<"dma", ccr>(G, start_bits<Size>(dir) | extra);
    }

    /// start()'s extra bits for an interrupt when finished() has a result:
    /// TCIE, TEIE.
    static constexpr std::uint32_t done_irq = 1U << 1U | 1U << 3U;

    /// Starts moving n items round and round between periph and mem until
    /// stop(), raising the channel's interrupt at the half (HTIF) and the end
    /// (TCIF) of mem; take_half() says which.
    /// @tparam Size bytes per item: 1, 2 or 4.
    /// @param n items in the whole buffer, even, 2 to 65534.
    template <unsigned Size>
    static void start_circular(DmaDir        dir,
                               std::uint32_t periph,
                               void const   *mem,
                               std::uint16_t n) {
      program(periph, mem, n);
      detail::set_reg<"dma", ccr>(G, start_bits<Size>(dir) | 1U << 5U |
                                       1U << 2U | 1U << 1U); // CIRC, HTIE, TCIE
    }

    /// The half of a circular buffer the channel has just finished, from its
    /// interrupt: 0 (HTIF), 1 (TCIF) or -1 (neither); clears the flag. A
    /// transfer error (TEIF) stops the channel and gives -1.
    static auto take_half() -> int {
      auto const isr = detail::get_reg<"dma", "isr">(G) >> shift;
      if ((isr & 8U) != 0) {
        stop();
        return -1;
      }
      // Both set: the irq ran late; the second half (TCIF) is the newer one.
      if ((isr & 2U) != 0) {
        detail::set_reg<"dma", "ifcr">(G, 6U << shift);
        return 1;
      }
      if ((isr & 4U) != 0) {
        detail::set_reg<"dma", "ifcr">(G, 4U << shift);
        return 0;
      }
      return -1;
    }

    /// Whether the channel is on.
    static auto running() -> bool {
      return (detail::get_reg<"dma", ccr>(G) & 1U) != 0;
    }

    /// The channel's interrupt name, as the part's vector table spells it
    /// ("dma1_ch1", "dma1_channel2_3", "bdma_channel0").
    static constexpr auto irq_name = [] {
      constexpr auto e = std::ranges::find_if(
        detail::device_irqs, [](detail::irq_entry const &irq) {
          return detail::serves_channel(irq.name,
                                        std::string_view{decltype(G)::name}, N);
        });
      if constexpr (e != std::ranges::end(detail::device_irqs)) {
        return stdx::ct_string<e->name.size() + 1>{e->name.data(),
                                                   e->name.size()};
      } else { // one for the whole controller (H7A3's BDMA1, WB0)
        static_assert(has_device_irq<stdx::ct_string{decltype(G)::name}>,
                      "hal: no interrupt for this DMA channel in the part's "
                      "vector table");
        return stdx::ct_string{decltype(G)::name};
      }
    }();

    /// How the transfer ended, and the channel is off; nullopt while it runs.
    /// @return nothing, or Error::bus on a transfer error (TEIF).
    static auto finished() -> std::optional<result<>> {
      auto const isr = detail::get_reg<"dma", "isr">(G) >> shift;
      if ((isr & 8U) != 0) { // TEIF: a bus error, the channel stopped
        return stop(Error::bus);
      }
      if ((isr & 2U) != 0) { // TCIF
        stop();
        return result<>{};
      }
      return std::nullopt;
    }

    /// Until the last item has moved; then the channel is off.
    /// @param timeout for the rest of the transfer.
    /// @return nothing, Error::bus on a transfer error (TEIF), Error::timeout
    /// (the channel is stopped).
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

    /// Turns the channel off and clears its flags.
    static void stop() {
      detail::set_reg<"dma", ccr>(G, 0);
      detail::set_reg<"dma", "ifcr">(G, 0xFU << shift);
      // What the channel wrote is read after this.
      std::atomic_signal_fence(std::memory_order_seq_cst);
    }

  private:
    /// Off, flags cleared, addresses and count set.
    static void
      program(std::uint32_t periph, void const *mem, std::uint16_t n) {
      detail::set_reg<"dma", ccr>(G,
                                  0); // the others are writable only when off
      detail::set_reg<"dma", "ifcr">(G, 0xFU << shift);
      detail::set_reg<"dma", cpar>(G, periph);
      detail::set_reg<"dma", cmar>(
        G, static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(mem)));
      detail::set_reg<"dma", cndtr>(G, n);
      // The buffer is in memory before the channel reads it.
      std::atomic_signal_fence(std::memory_order_seq_cst);
    }

    /// CCR for start(): sizes, MINC, DIR, EN.
    template <unsigned Size>
    static constexpr auto start_bits(DmaDir dir) -> std::uint32_t {
      static_assert(Size == 1 or Size == 2 or Size == 4);
      constexpr std::uint32_t size = Size / 2; // 0, 1, 2
      return size << 10U | size << 8U | 1U << 7U |
             (dir == DmaDir::to_peripheral ? 1U << 4U : 0U) | 1U;
    }

    static auto stop(Error e) -> result<> {
      stop();
      return std::unexpected(e);
    }
  };

  /// @}
} // namespace ip

/// @}
} // namespace erworks::hal
