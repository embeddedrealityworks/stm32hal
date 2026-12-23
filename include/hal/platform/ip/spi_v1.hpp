#pragma once

/// @defgroup spi_v1 spi_v1
/// @ingroup ip
/// SPI with CR1.DFF and no FIFO (F1, F2, F4, L1), or CR2.DS and a 4-byte
/// FIFO (F0, F3, F7, L4, G4): polled controller, 8-bit frames, timeouts on
/// hal::clock. The FIFO kind takes byte accesses to DR (a wider one moves two
/// frames) and RXNE at one byte (FRXTH). With a TxDma, a write without a read
/// goes by DMA: the bytes leave back to back, and the received ones are
/// dropped. start_stream() sends 16-bit frames from the TXE interrupt;
/// async_transfer() moves a byte per RXNE interrupt.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/spi.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/utility.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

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
/// @endcond

/// SPI v1 (with or without the FIFO): polled hal::spi_bus, 8-bit frames;
/// writes without a read go by DMA when TxDma is a channel.
/// @tparam G the instance.
/// @tparam C speed, mode, bit order.
/// @tparam TxDma the TX DMA channel, or no_dma.
template <auto G, spi_config C, typename TxDma = no_dma>
struct spi_v1 : spi_base {
  static constexpr bool dma = not std::is_same_v<TxDma, no_dma>;                  ///< Writes go by DMA.
  static constexpr std::uint32_t clk  = bus_hz<G>;                                ///< The APB clock.
  static constexpr bool          fifo = detail::has_field<"spi", ssp<G, "cr2">, "ds", G>; ///< The FIFO kind (CR2.DS).
  /// BR: SCK is clk / 2^(br + 1).
  static constexpr std::uint32_t br  = [] {
    std::uint32_t b = 0;
    while (b < 7 and (clk >> (b + 1)) > hz<C.max_speed>) {
      ++b;
    }
    return b;
  }();
  static_assert((clk >> (br + 1)) <= hz<C.max_speed>,
                "hal: SPI max_speed below APB clock / 256");

  /// Clock on, controller mode, BR, CPOL/CPHA, bit order, software chip select, enable.
  static void init() {
    enable_clock<G>();
    auto const m = std::uint32_t{stdx::to_underlying(C.mode)};
    detail::set<"spi", ssp<G, "cr1">>(G, detail::value<"spe">{0});
    detail::set<"spi", ssp<G, "cr1">>(
      G, detail::value<"mstr">{1}, detail::value<"br">{br},
      detail::value<"cpol">{m >> 1U}, detail::value<"cpha">{m & 1U},
      detail::value<"ssm">{1}, detail::value<"ssi">{1},
      detail::value<"lsbfirst">{C.lsb_first ? 1U : 0U});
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

  /// hal::spi_bus: full duplex over the longer of tx and rx; a short tx is
  /// padded with 0xFF. Done when the last bit has left, so chip select can go up.
  /// @param tx bytes sent.
  /// @param rx bytes received (may be empty: then tx goes by DMA when there is one).
  /// @param timeout for the whole transfer.
  /// @return nothing, or Error::timeout (or the DMA's Error::bus).
  static auto transfer(std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t> rx, milliseconds timeout)
    -> result<> {
    auto const expired = clock{}.deadline(timeout);
    auto const wait    = [&](auto ready) -> result<> {
      while (not ready()) {
        if (expired()) {
          return std::unexpected(Error::timeout);
        }
      }
      return {};
    };
    if constexpr (dma) {
      if (rx.empty() and not tx.empty()) {
        return dma_write(tx, timeout, wait);
      }
    }
    auto const n = std::max(tx.size(), rx.size());
    for (std::size_t i = 0; i < n; ++i) {
      if (auto r = wait([] { return detail::get<"spi", ssp<G, "sr">, "txe">(G) != 0; });
          not r) {
        return r;
      }
      std::uint8_t const out = i < tx.size() ? tx[i] : 0xFFU;
      if constexpr (fifo) {
        detail::set_reg8<"spi", ssp<G, "dr">>(G, out);
      } else {
        detail::set_reg<"spi", ssp<G, "dr">>(G, out);
      }
      if (auto r = wait([] { return detail::get<"spi", ssp<G, "sr">, "rxne">(G) != 0; });
          not r) {
        return r;
      }
      auto const b = fifo ? detail::get_reg8<"spi", ssp<G, "dr">>(G)
                          : static_cast<std::uint8_t>(detail::get_reg<"spi", ssp<G, "dr">>(G));
      if (i < rx.size()) {
        rx[i] = b;
      }
    }
    // Done when the last bit has left, so chip select can go up.
    return wait([] { return detail::get<"spi", ssp<G, "sr">, "bsy">(G) == 0; });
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
    static_assert(not fifo, "hal: SPI stream on the FIFO kind not implemented yet");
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

  static constexpr auto name = decltype(G)::name; ///< The instance name, e.g. "spi1".
  /// The async trigger async_transfer waits on.
  static constexpr auto xfer_trigger = name + stdx::ct_string{"_xfer"};

  /// Starts an interrupt-driven transfer (for spi_base::async_transfer): the
  /// first byte now, the rest from the RXNE interrupt.
  /// @param tx bytes sent; a short tx is padded with 0xFF.
  /// @param rx bytes received.
  static void begin_transfer(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx) {
    xfer_tx = tx;
    xfer_rx = rx;
    xfer_n  = std::max(tx.size(), rx.size());
    xfer_i  = 0;
    if (xfer_n == 0) {
      spi_v1{}.complete_transfer({});
      return;
    }
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"rxneie">{1});
    put(next_out());
  }

  /// RXNE: keep the byte, send the next, or end.
  static void on_rxne_irq() {
    auto const in = get();
    if (xfer_i < xfer_rx.size()) {
      xfer_rx[xfer_i] = in;
    }
    if (++xfer_i < xfer_n) {
      put(next_out());
      return;
    }
    detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"rxneie">{0});
    spi_v1{}.complete_transfer({});
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on every run.
  struct irq_flow : flow::service<stdx::ct_string{"hal_"} + name,
                                  flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// The SPI interrupt, for hal::interrupts.
  using irq = interrupt::irq<name, device_irq<name>, irq_priority,
                             interrupt::no_field_t, interrupt::policies<>, irq_flow>;

private:
  // Declared before on_irq: its initializer is not a complete-class context.
  static inline std::uint16_t (*stream_next)() = nullptr;
  static inline std::span<std::uint8_t const> xfer_tx{};
  static inline std::span<std::uint8_t>       xfer_rx{};
  static inline std::size_t                   xfer_n{}, xfer_i{};

  static auto next_out() -> std::uint8_t { return xfer_i < xfer_tx.size() ? xfer_tx[xfer_i] : 0xFFU; }
  static void put(std::uint8_t b) {
    if constexpr (fifo) {
      detail::set_reg8<"spi", ssp<G, "dr">>(G, b);
    } else {
      detail::set_reg<"spi", ssp<G, "dr">>(G, b);
    }
  }
  static auto get() -> std::uint8_t {
    if constexpr (fifo) {
      return detail::get_reg8<"spi", ssp<G, "dr">>(G);
    } else {
      return static_cast<std::uint8_t>(detail::get_reg<"spi", ssp<G, "dr">>(G));
    }
  }

public:
  /// irq_flow's step: the stream's next frame, or the transfer's next byte.
  static constexpr auto on_irq = flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_txe"}>([] {
    if (stream_next != nullptr) {
      detail::set_reg<"spi", ssp<G, "dr">>(G, stream_next());
    } else {
      on_rxne_irq_of<spi_v1>();
    }
  });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

private:

  // shortcut: polled to the end (the CPU waits as before, the bus does not);
  // complete from the DMA interrupt when a caller has other work to do.
  static auto dma_write(std::span<std::uint8_t const> tx, milliseconds timeout,
                        auto const &wait) -> result<> {
    auto r = result<>{};
    // NDTR is 16 bits.
    for (std::size_t at = 0; r and at < tx.size(); at += 0xFFFF) {
      auto const n = std::min<std::size_t>(tx.size() - at, 0xFFFF);
      detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"txdmaen">{1});
      TxDma::template start<1>(DmaDir::to_peripheral,
                               detail::reg_address<"spi", ssp<G, "dr">>(G),
                               tx.data() + at, static_cast<std::uint16_t>(n));
      r = TxDma::wait(timeout);
      detail::set<"spi", ssp<G, "cr2">>(G, detail::value<"txdmaen">{0});
    }
    if (r) {
      r = wait([] {
        return detail::get<"spi", ssp<G, "sr">, "txe">(G) != 0 and
               detail::get<"spi", ssp<G, "sr">, "bsy">(G) == 0;
      });
    }
    // Drop what came in (the FIFO kind holds up to 4 bytes) and clear OVR:
    // a DR read, then an SR read.
    while (detail::get<"spi", ssp<G, "sr">, "rxne">(G) != 0) {
      static_cast<void>(fifo ? detail::get_reg8<"spi", ssp<G, "dr">>(G)
                             : detail::get_reg<"spi", ssp<G, "dr">>(G));
    }
    static_cast<void>(detail::get_reg<"spi", ssp<G, "sr">>(G));
    return r;
  }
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
  static constexpr bool fifo = detail::has_field<"spi", ssp<G, "cr2">, "ds", G>; ///< The FIFO kind (CR2.DS).
  /// CR1: CPOL, CPHA, SPE; MSTR and SSM clear.
  static constexpr std::uint32_t cr1 = std::uint32_t{stdx::to_underlying(Mode)} | 1U << 6;
  /// CR2: RXNEIE; on the FIFO kind DS 8 bits and FRXTH.
  static constexpr std::uint32_t cr2 = 1U << 6 | (fifo ? 7U << 8 | 1U << 12 : 0U);

  /// Clock, target mode, the first byte out (0xFF), enable.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"spi", ssp<G, "cr1">>(G, 0U);
    detail::set_reg<"spi", ssp<G, "cr2">>(G, cr2);
    put(0xFF);
    detail::set_reg<"spi", ssp<G, "cr1">>(G, cr1);
  }

  /// RXNE: the byte in, the handler's answer out.
  static void on_rxne_irq() {
    std::uint8_t in = 0;
    if constexpr (fifo) {
      in = detail::get_reg8<"spi", ssp<G, "dr">>(G);
    } else {
      in = static_cast<std::uint8_t>(detail::get_reg<"spi", ssp<G, "dr">>(G));
    }
    put(Handler::exchange(in));
  }

  static constexpr auto name = decltype(G)::name; ///< The instance name, e.g. "spi1".
  /// The interrupt's flow.
  struct irq_flow : flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};
  static constexpr std::size_t irq_priority = 4; ///< Above the default 8: a byte time to answer.
  /// The SPI interrupt, for hal::interrupts.
  using irq = interrupt::irq<name, device_irq<name>, irq_priority, interrupt::no_field_t,
                             interrupt::policies<>, irq_flow>;
  /// irq_flow's step.
  static constexpr auto on_irq = flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_target"}>(
    [] { on_rxne_irq_of<spi_target_v1>(); });
  /// Its cib configuration.
  constexpr static auto config = cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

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
