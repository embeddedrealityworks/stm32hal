#pragma once

/// @defgroup spi_v2 spi_v2
/// @ingroup ip
/// SPI with CFG1/CFG2 (H5, H7, U3, U5, N6, WBA): 8-bit frames, a byte per RXP
/// interrupt; with a TxDma, a write without a read goes by DMA. Each transfer
/// sets TSIZE, so the hardware ends it (EOT) after the last byte has left. Raw
/// bits: the SVDs name the same fields differently (FTHLV/FTHVL; U5 has no
/// DSIZE field). A cib component: list it and its irq (with a TxDma its dma_irq
/// too) in hal::interrupts.
///
/// The DMA reads memory, not the data cache: with the cache on (H7, N6), clean
/// the bytes out of it before a write by DMA. H7's DMA1 and DMA2 do not reach
/// the DTCM RAM.
/// shortcut: no start_stream(); add it as on spi_v1 when a driver needs it.
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/dma_v1.hpp> // DmaDir, no_dma
#include <hal/platform/ip/spi_v1.hpp> // spi_target_handler, the ISR steps
#include <hal/platform/rcc.hpp>
#include <hal/spi.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/utility.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <type_traits>

namespace erworks::hal::ip {
/// @addtogroup spi_v2
/// @{

/// @cond INTERNAL
// The ISR step, out of the class: instantiated once the bus type is complete.
template <typename Bus>
void on_spi_v2_irq_of() {
  Bus::on_irq();
}

/// @endcond

/// SPI v2 (CFG1/CFG2): a hal::spi_driver, 8-bit frames.
/// @tparam G the instance.
/// @tparam C speed, mode, bit order.
/// @tparam TxDma the TX DMA channel, or no_dma.
template <auto G, spi_config C, typename TxDma = no_dma>
struct spi_v2 : spi {
  static constexpr bool dma =
    not std::is_same_v<TxDma, no_dma>; ///< Writes go by DMA.
  /// The kernel clock.
  /// shortcut: taken as the APB clock; H7's SPI1-3 default to PLL1Q, so set
  /// RCC's SPI kernel clock to PCLK there, or read the mux when a clock
  /// tree for H7 lands.
  static constexpr std::uint32_t clk = bus_hz<G>;
  /// MBR (CFG1 30:28): SCK is clk / 2^(mbr + 1).
  static constexpr std::uint32_t mbr = [] {
    std::uint32_t b = 0;
    while (b < 7 and (clk >> (b + 1)) > hz<C.max_speed>) {
      ++b;
    }
    return b;
  }();
  static_assert((clk >> (mbr + 1)) <= hz<C.max_speed>,
                "hal: SPI max_speed below clock / 256");

  static constexpr std::uint32_t spe = 1U << 0, cstart = 1U << 9,
                                 ssi = 1U << 12; ///< CR1
  static constexpr std::uint32_t rxp = 1U << 0, txp = 1U << 1,
                                 eot  = 1U << 3; ///< SR, and IER's enables
  static constexpr std::uint32_t eotc = 1U << 3, txtfc = 1U << 4; ///< IFCR
  static constexpr std::uint32_t txdmaen       = 1U << 15;        ///< CFG1
  static constexpr std::uint32_t transmit_only = 1U << 17; ///< CFG2, COMM
  /// CFG1: MBR, DSIZE 7 (8 bits), FTHLV 0 (one frame per packet).
  static constexpr std::uint32_t cfg1          = mbr << 28 | 7U;
  /// CFG2: AFCNTR (pins kept driven while off), SSM, CPOL/CPHA, LSBFRST,
  /// MASTER.
  static constexpr std::uint32_t cfg2          = [] {
    auto const m = std::uint32_t{stdx::to_underlying(C.mode)};
    return 1U << 31 | 1U << 26 | (m >> 1U) << 25 | (m & 1U) << 24 |
           (C.bit_order == BitOrder::lsb_first ? 1U : 0U) << 23 | 1U << 22;
  }();

  /// The most TSIZE takes: 16 bits, but fewer than 1023 bytes on the limited
  /// instances (H5's SPI4 to 6, SPI3 on U3, U5 and WBA, SPI4 and 5 on H7R/S and
  /// N6). SPI1 and SPI2 are full ones everywhere.
  static constexpr std::size_t max_chunk = [] {
    constexpr std::string_view n{decltype(G)::name};
    return n == "spi1" or n == "spi2" ? 0xFFFFU : 0x3FEU;
  }();

  /// Clock on, SPE off, CFG1, CFG2, SSI (the internal chip select high).
  static void init() {
    enable_clock<G>();
    if constexpr (dma) {
      TxDma::init();
    }
    detail::set_reg<"spi", "cr1">(G, ssi);
    detail::set_reg<"spi", "cfg1">(G, cfg1);
    detail::set_reg<"spi", "cfg2">(G, cfg2);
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
        off();
      });
  }

  /// Starts a transfer that on_irq() runs to the end.
  static void begin(std::span<std::byte const> tx, std::span<std::byte> rx) {
    pending_tx = tx;
    pending_rx = rx;
    left       = std::max(tx.size(), rx.size());
    by_dma     = dma and rx.empty();
    if (left == 0) {
      detail::finish<trigger>({});
    } else {
      start_chunk();
    }
  }

  /// RXP: keep the byte, send the next; EOT: the next TSIZE, or the end.
  /// Nothing that its enable is off for: a write by DMA uses EOT only.
  static void on_irq() {
    auto const sr =
      detail::get_reg<"spi", "sr">(G) & detail::get_reg<"spi", "ier">(G);
    if ((sr & rxp) != 0) {
      auto const in =
        static_cast<std::byte>(detail::get_reg8<"spi", "rxdr">(G));
      if (not pending_rx.empty()) {
        pending_rx.front() = in;
        pending_rx         = pending_rx.subspan(1);
      }
      --left;
      if (--chunk != 0) {
        put_next();
      }
    }
    if ((sr & eot) != 0) {
      off();
      if (left != 0) {
        start_chunk();
      } else {
        detail::finish<trigger>({});
      }
    }
  }

  /// The DMA channel's interrupt: an error ends the write; else EOT does, once
  /// the last byte has left.
  static void on_dma_irq()
  requires dma
  {
    if (auto const r = TxDma::finished(); r and not *r) {
      off();
      detail::finish<trigger>(*r);
    }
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

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      on_spi_v2_irq_of<spi_v2>();
    });

  /// The DMA channel's flow.
  struct dma_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_dma"},
                  flow::log_policies::none> {};

  /// The TxDma channel's interrupt, for hal::interrupts; void with no_dma.
  using dma_irq = typename dma_irq_of<TxDma, dma_flow, irq_priority>::type;

  /// dma_flow's step.
  static constexpr auto dma_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_dma_step"}>(
      [] {
        if constexpr (dma) {
          on_dma_irq_of<spi_v2>();
        }
      });

  /// Its cib configuration: the flows and their steps.
  constexpr static auto config = [] {
    if constexpr (dma) {
      return cib::config(cib::exports<irq_flow, dma_flow>,
                         cib::extend<irq_flow>(*irq_step),
                         cib::extend<dma_flow>(*dma_step));
    } else {
      return cib::config(cib::exports<irq_flow>,
                         cib::extend<irq_flow>(*irq_step));
    }
  }();

private:
  static inline std::span<std::byte const> pending_tx{};
  static inline std::span<std::byte>       pending_rx{};
  static inline std::size_t                left{}; ///< Bytes still to receive,
  static inline std::size_t chunk{}; ///< and of the current TSIZE.
  static inline bool        by_dma{};

  static void put_next() {
    auto b = defaults::spi_filler;
    if (not pending_tx.empty()) {
      b          = pending_tx.front();
      pending_tx = pending_tx.subspan(1);
    }
    detail::set_reg8<"spi", "txdr">(G, std::to_integer<std::uint8_t>(b));
  }

  static void start_chunk() {
    chunk = std::min(left, max_chunk);
    detail::set_reg<"spi", "cr2">(
      G, static_cast<std::uint32_t>(chunk)); // only while SPE is off
    if constexpr (dma) {
      if (by_dma) {
        start_dma();
        return;
      }
    }
    detail::set_reg<"spi", "cr1">(G, ssi | spe);
    detail::set_reg<"spi", "ier">(G, rxp | eot);
    detail::set_reg<"spi", "cr1">(G, ssi | spe | cstart);
    put_next();
  }

  /// The chunk by DMA, nothing received; EOT comes after its last byte.
  static void start_dma() {
    detail::set_reg<"spi", "cfg2">(G, cfg2 | transmit_only);
    TxDma::template start<1>(
      DmaDir::to_peripheral, detail::reg_address<"spi", "txdr">(G),
      pending_tx.data(), static_cast<std::uint16_t>(chunk), TxDma::done_irq);
    pending_tx  = pending_tx.subspan(chunk);
    left       -= chunk;
    detail::set_reg<"spi", "cfg1">(G, cfg1 | txdmaen);
    detail::set_reg<"spi", "cr1">(G, ssi | spe);
    detail::set_reg<"spi", "ier">(G, eot);
    detail::set_reg<"spi", "cr1">(G, ssi | spe | cstart);
  }

  /// Interrupts and SPE off: abandons what is left, ready for the next TSIZE.
  static void off() {
    detail::set_reg<"spi", "ier">(G, 0);
    if constexpr (dma) {
      TxDma::stop();
    }
    detail::set_reg<"spi", "ifcr">(G, eotc | txtfc);
    detail::set_reg<"spi", "cr1">(G, ssi);
    if constexpr (dma) { // locked while SPE is on
      detail::set_reg<"spi", "cfg1">(G, cfg1);
      detail::set_reg<"spi", "cfg2">(G, cfg2);
    }
  }
};

/// SPI v2 as a target: SCK and chip select from another controller (NSS in
/// hardware, its pin an alternate function), 8-bit frames, and
/// Handler::exchange() for each byte from the RXP interrupt; the byte it
/// returns goes out in the next frame (0xFF before the first). A cib component:
/// list it and its irq in hal::interrupts.
/// shortcut: no frame boundaries (NSS edges), as on spi_v1. An answer that is
/// too late for its frame sends 0xFF there and goes out one frame later, and so
/// do all after it, until init().
/// @tparam G the instance.
/// @tparam Handler a hal::spi_target_handler.
/// @tparam Mode clock polarity and phase.
template <auto G, spi_target_handler Handler, SpiMode Mode = SpiMode::mode0>
struct spi_target_v2 {
  static constexpr std::uint32_t spe = 1U << 0; ///< CR1
  static constexpr std::uint32_t rxp = 1U << 0; ///< SR, and IER's enable
  static constexpr std::uint32_t udr = 1U << 5, ovr = 1U << 6; ///< SR, IFCR
  /// CFG1: DSIZE 7 (8 bits), FTHLV 0; UDRCFG 0: UDRDR when there is no answer.
  static constexpr std::uint32_t cfg1 = 7U;
  /// CFG2: CPOL, CPHA; MASTER and SSM clear.
  static constexpr std::uint32_t cfg2 = std::uint32_t{stdx::to_underlying(Mode)}
                                        << 24;

  /// Clock, target mode without an end (TSIZE 0), enable, the first byte out.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"spi", "cr1">(G, 0U); // empties the FIFOs
    detail::set_reg<"spi", "cr2">(G, 0U);
    detail::set_reg<"spi", "cfg1">(G, cfg1);
    detail::set_reg<"spi", "cfg2">(G, cfg2);
    detail::set_reg<"spi", "udrdr">(G, 0xFFU);
    detail::set_reg<"spi", "ifcr">(G, udr | ovr);
    detail::set_reg<"spi", "ier">(G, rxp);
    detail::set_reg<"spi", "cr1">(G, spe);
    detail::set_reg8<"spi", "txdr">(G, 0xFF); // taken only while SPE is on
  }

  /// RXP: each byte in, the handler's answer out. Clears an underrun, which
  /// holds up the answers, and an overrun, whose bytes are lost.
  static void on_irq() {
    std::uint32_t sr = 0;
    while (((sr = detail::get_reg<"spi", "sr">(G)) & rxp) != 0) {
      if ((sr & (udr | ovr)) != 0) {
        detail::set_reg<"spi", "ifcr">(G, sr & (udr | ovr));
      }
      detail::set_reg8<"spi", "txdr">(
        G, Handler::exchange(detail::get_reg8<"spi", "rxdr">(G)));
    }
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
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_target"}>(
      [] {
        on_spi_v2_irq_of<spi_target_v2>();
      });
  /// Its cib configuration.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));
};

/// @}
} // namespace erworks::hal::ip
