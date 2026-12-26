#pragma once

/// @defgroup spi_v1 spi_v1
/// @ingroup ip
/// SPI with CR1.DFF and no FIFO (F1, F2, F4, L1), or CR2.DS and a 4-byte
/// FIFO (F0, F3, F7, L4, G4): 8-bit frames, a byte per RXNE interrupt. The
/// FIFO kind takes byte accesses to DR (a wider one moves two frames) and RXNE
/// at one byte (FRXTH). With a TxDma, a write without a read goes by DMA: the
/// bytes leave back to back, and the received ones are dropped. A cib
/// component: list it and its irq (with a TxDma its dma_irq too) in
/// hal::interrupts. start_stream() sends 16-bit frames from the TXE interrupt.
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/spi.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/utility.hpp>

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace erworks::hal {
/// @ingroup spi_v1
/// What an SPI target (the MCU clocked by another controller) does:
/// `exchange(in)`, for each byte received, in the bus ISR, returns the byte to
/// send next.
/// @tparam H the handler type.
template <typename H>
concept spi_target_handler = requires(std::uint8_t in) {
  { H::exchange(in) } -> std::same_as<std::uint8_t>;
};
} // namespace erworks::hal

namespace erworks::hal::ip {
/// @addtogroup spi_v1
/// @{

/// A register's name: SSPCR1, SSPCR2, SSPSR, SSPDR on WL3x, else as given.
template <auto G, stdx::ct_string R>
constexpr auto ssp = [] {
  if constexpr (detail::has_reg<"spi", stdx::ct_string{"ssp"} + R, G>) {
    return stdx::ct_string{"ssp"} + R;
  } else {
    return R;
  }
}();

/// @cond INTERNAL
// The ISR step, out of the class: instantiated once the bus type is complete.
template <typename Bus>
void on_rxne_irq_of() {
  Bus::on_rxne_irq();
}

template <typename Bus>
void on_dma_irq_of() {
  Bus::on_dma_irq();
}

// The channel's interrupt; none without a channel.
template <typename Dma, typename Flow, std::size_t Priority>
struct dma_irq_of {
  using type = interrupt::irq<Dma::irq_name,
                              device_irq<Dma::irq_name>,
                              Priority,
                              interrupt::no_field_t,
                              interrupt::policies<>,
                              Flow>;
};

template <typename Flow, std::size_t Priority>
struct dma_irq_of<no_dma, Flow, Priority> {
  using type = void;
};

/// @endcond

/// SPI v1 (with or without the FIFO): a hal::spi_driver, 8-bit frames;
/// writes without a read go by DMA when TxDma is a channel.
/// @tparam G the instance.
/// @tparam C speed, mode, bit order.
/// @tparam TxDma the TX DMA channel, or no_dma.
template <auto G, spi_config C, typename TxDma = no_dma>
struct spi_v1 : spi {
  static constexpr bool dma =
    not std::is_same_v<TxDma, no_dma>;            ///< Writes go by DMA.
  static constexpr std::uint32_t clk = bus_hz<G>; ///< The APB clock.
  static constexpr bool          fifo =
    detail::has_field<"spi", ssp<G, "cr2">, "ds", G>; ///< The FIFO kind
                                                      ///< (CR2.DS).
  /// BR: SCK is clk / 2^(br + 1).
  static constexpr std::uint32_t br = [] {
    std::uint32_t b = 0;
    while (b < 7 and (clk >> (b + 1)) > hz<C.max_speed>) {
      ++b;
    }
    return b;
  }();
  static_assert((clk >> (br + 1)) <= hz<C.max_speed>,
                "hal: SPI max_speed below APB clock / 256");

  /// Clock on, controller mode, BR, CPOL/CPHA, bit order, software chip select,
  /// enable.
  static void init() {
    enable_clock<G>();
    auto const m = std::uint32_t{stdx::to_underlying(C.mode)};
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"spe">{0});
    detail::set<"spi", ssp<G, "cr1">>(
      G, detail::value<"mstr">{1}, detail::value<"br">{br},
      detail::value<"cpol">{m >> 1U}, detail::value<"cpha">{m & 1U},
      detail::value<"ssm">{1}, detail::value<"ssi">{1},
      detail::value<"lsbfirst">{C.bit_order == BitOrder::lsb_first ? 1U : 0U});
    if constexpr (fifo) {
      detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"ds">{7},
                                        detail::value<"frxth">{1});
    } else {
      detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"dff">{0});
    }
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"spe">{1});
    if constexpr (dma) {
      TxDma::init();
    }
  }

  /// A continuous bitstream on MOSI: from start_stream(next) on, 16-bit
  /// frames from next() back to back, refilled from the TXE interrupt, the
  /// received data dropped, until stop_stream(). transfer() is not for use
  /// meanwhile. List the bus as a cib component and its irq in
  /// hal::interrupts.
  /// shortcut: the kind without a FIFO only; the FIFO kind needs CR2.DS 16
  /// bits and halfword DR stores.
  /// @param next gives each frame; runs in the interrupt.
  static void start_stream(std::uint16_t (*next)()) {
    static_assert(not fifo,
                  "hal: SPI stream on the FIFO kind not implemented yet");
    stream_next = next;
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"spe">{0});
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"dff">{1});
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"spe">{1});
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"txeie">{1});
  }

  /// Back to 8-bit frames for transfer(); the frame going out is cut short.
  static void stop_stream() {
    stream_next = nullptr;
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"txeie">{0});
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"spe">{0});
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"dff">{0});
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"spe">{1});
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "spi1".
  static constexpr auto trigger =
    name + stdx::ct_string{"_done"}; ///< The async trigger a transfer waits on.

  /// The hal::spi_driver hook.
  /// @param tx bytes sent; a short tx is padded with defaults::spi_filler.
  /// @param rx bytes received; empty with a TxDma: tx goes by DMA.
  [[nodiscard]] static auto transfer_impl(std::span<std::byte const> tx,
                                          std::span<std::byte>       rx)
    -> async::sender auto {
    return detail::finish_on<trigger>(
      [=] {
        begin(tx, rx);
      },
      [] {
        abort();
      });
  }

  /// Starts a transfer: the first byte now, the rest from the RXNE interrupt,
  /// or all of it by DMA.
  static void begin(std::span<std::byte const> tx, std::span<std::byte> rx) {
    pending_tx = tx;
    pending_rx = rx;
    left       = std::max(tx.size(), rx.size());
    if (left == 0) {
      detail::finish<trigger>({});
      return;
    }
    if constexpr (dma) {
      if (rx.empty()) {
        start_dma();
        return;
      }
    }
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"rxneie">{1});
    put(next_out());
  }

  /// RXNE: keep the byte, send the next, or end. Nothing without RXNE and its
  /// enable: a stopped transfer's interrupt, or another SPI's on this vector.
  static void on_rxne_irq() {
    if (detail::get<"spi", ssp<G, "cr2">, "rxneie">(G) == 0 or
        detail::get<"spi", ssp<G, "sr">, "rxne">(G) == 0) {
      return;
    }
    auto const in = get();
    if (not pending_rx.empty()) {
      pending_rx.front() = in;
      pending_rx         = pending_rx.subspan(1);
    }
    if (--left != 0) {
      put(next_out());
      return;
    }
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"rxneie">{0});
    drain();
    detail::finish<trigger>({});
  }

  /// The DMA channel's interrupt: the next 65535 bytes, or the end.
  static void on_dma_irq()
  requires dma
  {
    auto const r = TxDma::finished();
    if (not r) {
      return;
    }
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"txdmaen">{0});
    if (*r and not pending_tx.empty()) {
      start_dma();
      return;
    }
    drain();
    detail::finish<trigger>(*r);
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// The SPI interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name>,
                             irq_priority,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// The DMA channel's flow.
  struct dma_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_dma"},
                  flow::log_policies::none> {};

  /// The TxDma channel's interrupt, for hal::interrupts; void with no_dma.
  using dma_irq = typename dma_irq_of<TxDma, dma_flow, irq_priority>::type;

private:
  // Declared before on_irq: its initializer is not a complete-class context.
  static inline std::uint16_t              (*stream_next)() = nullptr;
  static inline std::span<std::byte const> pending_tx{};
  static inline std::span<std::byte>       pending_rx{};
  static inline std::size_t                left{}; ///< Bytes still to receive.

  static auto next_out() -> std::byte {
    if (pending_tx.empty()) {
      return defaults::spi_filler;
    }
    auto const b = pending_tx.front();
    pending_tx   = pending_tx.subspan(1);
    return b;
  }

  static void put(std::byte b) {
    if constexpr (fifo) {
      detail::set_reg8<"spi", ssp<G, "dr">>(G,
                                            std::to_integer<std::uint8_t>(b));
    } else {
      detail::set_reg<"spi", ssp<G, "dr">>(G,
                                           std::to_integer<std::uint32_t>(b));
    }
  }

  static auto get() -> std::byte {
    if constexpr (fifo) {
      return static_cast<std::byte>(detail::get_reg8<"spi", ssp<G, "dr">>(G));
    } else {
      return static_cast<std::byte>(detail::get_reg<"spi", ssp<G, "dr">>(G));
    }
  }

  static void start_dma() {
    auto const n =
      std::min<std::size_t>(pending_tx.size(), 0xFFFF); // NDTR is 16 bits
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"txdmaen">{1});
    TxDma::template start<1>(
      DmaDir::to_peripheral, detail::reg_address<"spi", ssp<G, "dr">>(G),
      pending_tx.data(), static_cast<std::uint16_t>(n), TxDma::done_irq);
    pending_tx = pending_tx.subspan(n);
  }

  /// Until the last bit has left, so chip select can go up: no interrupt says
  /// so, and it is at most the bytes in the FIFO. Then drops what came in (a
  /// DMA write reads nothing) and clears OVR: a DR read, then an SR read.
  static void drain() {
    static_cast<void>(detail::poll([] -> result<bool> {
      return detail::get<"spi", ssp<G, "sr">, "txe">(G) != 0 and
             detail::get<"spi", ssp<G, "sr">, "bsy">(G) == 0;
    }));
    static_cast<void>(detail::poll([] -> result<bool> {
      if (detail::get<"spi", ssp<G, "sr">, "rxne">(G) == 0) {
        return true;
      }
      static_cast<void>(get());
      return false;
    }));
    static_cast<void>(detail::get_reg<"spi", ssp<G, "sr">>(G));
  }

  /// Leaves the caller's buffers alone from here on.
  static void abort() {
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"rxneie">{0},
                                      detail::value<"txdmaen">{0});
    if constexpr (dma) {
      TxDma::stop();
    }
    drain();
  }

public:
  /// irq_flow's step: the stream's next frame, or the transfer's next byte.
  static constexpr auto on_irq =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_txe"}>([] {
      if (stream_next != nullptr) {
        detail::set_reg<"spi", ssp<G, "dr">>(G, stream_next());
      } else {
        on_rxne_irq_of<spi_v1>();
      }
    });

  /// dma_flow's step.
  static constexpr auto on_dma =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_dma_step"}>(
      [] {
        if constexpr (dma) {
          on_dma_irq_of<spi_v1>();
        }
      });

  /// Its cib configuration: the flows and their steps.
  constexpr static auto config = [] {
    if constexpr (dma) {
      return cib::config(cib::exports<irq_flow, dma_flow>,
                         cib::extend<irq_flow>(*on_irq),
                         cib::extend<dma_flow>(*on_dma));
    } else {
      return cib::config(cib::exports<irq_flow>,
                         cib::extend<irq_flow>(*on_irq));
    }
  }();
};

/// SPI v1 as a target: SCK and chip select from another controller (NSS
/// in hardware, its pin an alternate function), 8-bit frames, and
/// Handler::exchange() for each byte from the RXNE interrupt; the byte it
/// returns goes out in the next frame (0xFF before the first). A cib
/// component: list it and its irq in hal::interrupts.
/// shortcut: one byte of latency and no frame boundaries (NSS edges); watch
/// the NSS pin with a hal::pin_irq when a protocol needs them.
/// @tparam G the instance.
/// @tparam Handler a hal::spi_target_handler.
/// @tparam Mode clock polarity and phase.
template <auto G, spi_target_handler Handler, SpiMode Mode = SpiMode::mode0>
struct spi_target_v1 {
  static constexpr bool fifo =
    detail::has_field<"spi", ssp<G, "cr2">, "ds", G>; ///< The FIFO kind
                                                      ///< (CR2.DS).
  /// CR1: CPOL, CPHA, SPE; MSTR and SSM clear.
  static constexpr std::uint32_t cr1 =
    std::uint32_t{stdx::to_underlying(Mode)} | 1U << 6;
  /// CR2: RXNEIE; on the FIFO kind DS 8 bits and FRXTH.
  static constexpr std::uint32_t cr2 =
    1U << 6 | (fifo ? 7U << 8 | 1U << 12 : 0U);

  /// Clock, target mode, the first byte out (0xFF), enable.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"spi", ssp<G, "cr1">>(G, 0U);
    detail::set_reg<"spi", ssp<G, "cr2">>(G, cr2);
    put(0xFF);
    detail::set_reg<"spi", ssp<G, "cr1">>(G, cr1);
  }

  /// RXNE: the byte in, the handler's answer out. Nothing without RXNE:
  /// another SPI's interrupt on this vector.
  static void on_rxne_irq() {
    if (detail::get<"spi", ssp<G, "sr">, "rxne">(G) == 0) {
      return;
    }
    std::uint8_t in = 0;
    if constexpr (fifo) {
      in = detail::get_reg8<"spi", ssp<G, "dr">>(G);
    } else {
      in = static_cast<std::uint8_t>(detail::get_reg<"spi", ssp<G, "dr">>(G));
    }
    put(Handler::exchange(in));
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "spi1".

  /// The interrupt's flow.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  static constexpr std::size_t irq_priority =
    4; ///< Above the default 8: a byte time to answer.
  /// The SPI interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name>,
                             irq_priority,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;
  /// irq_flow's step.
  static constexpr auto on_irq =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_target"}>(
      [] {
        on_rxne_irq_of<spi_target_v1>();
      });
  /// Its cib configuration.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

private:
  static void put(std::uint8_t b) {
    if constexpr (fifo) {
      detail::set_reg8<"spi", ssp<G, "dr">>(G, b);
    } else {
      detail::set_reg<"spi", ssp<G, "dr">>(G, b);
    }
  }
};

/// @}
} // namespace erworks::hal::ip
