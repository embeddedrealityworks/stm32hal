#pragma once

// SPI with CR1.DFF and no FIFO (F1, F2, F4, L1), or CR2.DS and a 4-byte
// FIFO (F0, F3, F7, L4, G4): polled controller, 8-bit frames, timeouts on
// hal::clock. The FIFO kind takes byte accesses to DR (a wider one moves two
// frames) and RXNE at one byte (FRXTH).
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

template <auto G, spi_config C>
struct spi_v1 : spi_base {
  static constexpr std::uint32_t clk  = bus_hz<G>;
  static constexpr bool          fifo = detail::has_field<"spi", "cr2", "ds", G>;
  // BR: SCK is clk / 2^(br + 1).
  static constexpr std::uint32_t br  = [] {
    std::uint32_t b = 0;
    while (b < 7 and (clk >> (b + 1)) > hz<C.max_speed>) {
      ++b;
    }
    return b;
  }();
  static_assert((clk >> (br + 1)) <= hz<C.max_speed>,
                "hal: SPI max_speed below APB clock / 256");

  static void init() {
    enable_clock<G>();
    auto const m = std::uint32_t{stdx::to_underlying(C.mode)};
    detail::set<"spi", "cr1">(G, detail::value<"spe">{0});
    detail::set<"spi", "cr1">(
      G, detail::value<"mstr">{1}, detail::value<"br">{br},
      detail::value<"cpol">{m >> 1U}, detail::value<"cpha">{m & 1U},
      detail::value<"ssm">{1}, detail::value<"ssi">{1},
      detail::value<"lsbfirst">{C.lsb_first ? 1U : 0U});
    if constexpr (fifo) {
      detail::set<"spi", "cr2">(G, detail::value<"ds">{7},
                                detail::value<"frxth">{1});
    } else {
      detail::set<"spi", "cr1">(G, detail::value<"dff">{0});
    }
    detail::set<"spi", "cr1">(G, detail::value<"spe">{1});
  }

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
    auto const n = std::max(tx.size(), rx.size());
    for (std::size_t i = 0; i < n; ++i) {
      if (auto r = wait([] { return detail::get<"spi", "sr", "txe">(G) != 0; });
          not r) {
        return r;
      }
      std::uint8_t const out = i < tx.size() ? tx[i] : 0xFFU;
      if constexpr (fifo) {
        detail::set_reg8<"spi", "dr">(G, out);
      } else {
        detail::set_reg<"spi", "dr">(G, out);
      }
      if (auto r = wait([] { return detail::get<"spi", "sr", "rxne">(G) != 0; });
          not r) {
        return r;
      }
      auto const b = fifo ? detail::get_reg8<"spi", "dr">(G)
                          : static_cast<std::uint8_t>(detail::get_reg<"spi", "dr">(G));
      if (i < rx.size()) {
        rx[i] = b;
      }
    }
    // Done when the last bit has left, so chip select can go up.
    return wait([] { return detail::get<"spi", "sr", "bsy">(G) == 0; });
  }
};

} // namespace erworks::hal::ip
