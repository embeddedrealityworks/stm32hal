#pragma once

/// @defgroup spi_v2 spi_v2
/// @ingroup ip
/// SPI with CFG1/CFG2 (H5, H7, U3, U5, N6): polled controller, 8-bit
/// frames, timeouts on hal::clock. Each transfer sets TSIZE, so the
/// hardware ends it (EOT) after the last byte has left. Raw bits: the SVDs
/// name the same fields differently (FTHLV/FTHVL; U5 has no DSIZE field).
/// shortcut: polled transfer() only: no DMA, stream or async_transfer; add
/// them as on spi_v1 when an H5/U5 board needs them.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/spi.hpp>

#include <stdx/utility.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup spi_v2
/// @{

/// SPI v2 (CFG1/CFG2): polled hal::spi_bus, 8-bit frames.
/// @tparam G the instance.
/// @tparam C speed, mode, bit order.
template <auto G, spi_config C>
struct spi_v2 : spi_base {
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
  static_assert((clk >> (mbr + 1)) <= hz<C.max_speed>, "hal: SPI max_speed below clock / 256");

  static constexpr std::uint32_t spe = 1U << 0, cstart = 1U << 9, ssi = 1U << 12; ///< CR1
  static constexpr std::uint32_t rxp = 1U << 0, txp = 1U << 1, eot = 1U << 3;     ///< SR
  static constexpr std::uint32_t eotc = 1U << 3, txtfc = 1U << 4;                 ///< IFCR
  /// CFG1: MBR, DSIZE 7 (8 bits), FTHLV 0 (one frame per packet).
  static constexpr std::uint32_t cfg1 = mbr << 28 | 7U;
  /// CFG2: AFCNTR (pins kept driven while off), SSM, CPOL/CPHA, LSBFRST, MASTER.
  static constexpr std::uint32_t cfg2 = [] {
    auto const m = std::uint32_t{stdx::to_underlying(C.mode)};
    return 1U << 31 | 1U << 26 | (m >> 1U) << 25 | (m & 1U) << 24 | (C.lsb_first ? 1U : 0U) << 23 |
           1U << 22;
  }();

  /// Clock on, SPE off, CFG1, CFG2, SSI (the internal chip select high).
  static void init() {
    enable_clock<G>();
    detail::set_reg<"spi", "cr1">(G, ssi);
    detail::set_reg<"spi", "cfg1">(G, cfg1);
    detail::set_reg<"spi", "cfg2">(G, cfg2);
  }

  /// hal::spi_bus: full duplex over the longer of tx and rx; a short tx is
  /// padded with 0xFF. Done when the last bit has left (EOT).
  /// @param tx bytes sent.
  /// @param rx bytes received (may be empty).
  /// @param timeout for the whole transfer.
  /// @return nothing, or Error::timeout.
  static auto transfer(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx,
                       milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    auto const wait    = [&](std::uint32_t bit) -> result<> {
      while ((detail::get_reg<"spi", "sr">(G) & bit) == 0) {
        if (expired()) {
          detail::set_reg<"spi", "cr1">(G, ssi); // SPE off: abandons the transfer
          return std::unexpected(Error::timeout);
        }
      }
      return {};
    };
    auto const n = std::max(tx.size(), rx.size());
    for (std::size_t at = 0; at < n;) {
      auto const chunk = std::min<std::size_t>(n - at, 0xFFFFU); // TSIZE is 16 bits
      detail::set_reg<"spi", "cr2">(G, static_cast<std::uint32_t>(chunk)); // only while SPE is off
      detail::set_reg<"spi", "cr1">(G, ssi | spe);
      detail::set_reg<"spi", "cr1">(G, ssi | spe | cstart);
      for (std::size_t end = at + chunk; at < end; ++at) {
        if (auto r = wait(txp); not r) {
          return r;
        }
        detail::set_reg8<"spi", "txdr">(G, at < tx.size() ? tx[at] : 0xFFU);
        if (auto r = wait(rxp); not r) {
          return r;
        }
        auto const b = detail::get_reg8<"spi", "rxdr">(G);
        if (at < rx.size()) {
          rx[at] = b;
        }
      }
      if (auto r = wait(eot); not r) {
        return r;
      }
      detail::set_reg<"spi", "ifcr">(G, eotc | txtfc);
      detail::set_reg<"spi", "cr1">(G, ssi); // SPE off, for the next TSIZE
    }
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
