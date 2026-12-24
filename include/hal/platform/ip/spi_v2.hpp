#pragma once

/// @defgroup spi_v2 spi_v2
/// @ingroup ip
/// SPI with CFG1/CFG2 (H5, H7, U3, U5, N6): 8-bit frames, a byte per RXP
/// interrupt. Each transfer sets TSIZE, so the hardware ends it (EOT) after
/// the last byte has left. Raw bits: the SVDs name the same fields differently
/// (FTHLV/FTHVL; U5 has no DSIZE field). A cib component: list it and its irq
/// in hal::interrupts.
/// shortcut: no DMA or stream; add them as on spi_v1 when an H5/U5 board needs
/// them.
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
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
template <auto G, spi_config C>
struct spi_v2 : spi {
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
  /// CFG1: MBR, DSIZE 7 (8 bits), FTHLV 0 (one frame per packet).
  static constexpr std::uint32_t cfg1 = mbr << 28 | 7U;
  /// CFG2: AFCNTR (pins kept driven while off), SSM, CPOL/CPHA, LSBFRST,
  /// MASTER.
  static constexpr std::uint32_t cfg2 = [] {
    auto const m = std::uint32_t{stdx::to_underlying(C.mode)};
    return 1U << 31 | 1U << 26 | (m >> 1U) << 25 | (m & 1U) << 24 |
           (C.bit_order == BitOrder::lsb_first ? 1U : 0U) << 23 | 1U << 22;
  }();

  /// Clock on, SPE off, CFG1, CFG2, SSI (the internal chip select high).
  static void init() {
    enable_clock<G>();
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
  /// @param rx bytes received (may be empty).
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
    if (left == 0) {
      detail::finish<trigger>({});
    } else {
      start_chunk();
    }
  }

  /// RXP: keep the byte, send the next; EOT: the next TSIZE, or the end.
  static void on_irq() {
    auto const sr = detail::get_reg<"spi", "sr">(G);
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

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));

private:
  static inline std::span<std::byte const> pending_tx{};
  static inline std::span<std::byte>       pending_rx{};
  static inline std::size_t                left{}; ///< Bytes still to receive,
  static inline std::size_t chunk{}; ///< and of the current TSIZE.

  static void put_next() {
    auto b = defaults::spi_filler;
    if (not pending_tx.empty()) {
      b          = pending_tx.front();
      pending_tx = pending_tx.subspan(1);
    }
    detail::set_reg8<"spi", "txdr">(G, std::to_integer<std::uint8_t>(b));
  }

  static void start_chunk() {
    chunk = std::min<std::size_t>(left, 0xFFFFU); // TSIZE is 16 bits
    detail::set_reg<"spi", "cr2">(
      G, static_cast<std::uint32_t>(chunk)); // only while SPE is off
    detail::set_reg<"spi", "cr1">(G, ssi | spe);
    detail::set_reg<"spi", "ier">(G, rxp | eot);
    detail::set_reg<"spi", "cr1">(G, ssi | spe | cstart);
    put_next();
  }

  /// Interrupts and SPE off: abandons what is left, ready for the next TSIZE.
  static void off() {
    detail::set_reg<"spi", "ier">(G, 0);
    detail::set_reg<"spi", "ifcr">(G, eotc | txtfc);
    detail::set_reg<"spi", "cr1">(G, ssi);
  }
};

/// @}
} // namespace erworks::hal::ip
