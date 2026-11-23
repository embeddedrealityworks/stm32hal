#pragma once

// SPI with CR1.DFF and no FIFO (F1, F2, F4, L1), polled, controller only.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/sender.hpp>
#include <hal/spi.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {

template <auto G, spi_config C>
struct spi_v1 : blocking {
  static constexpr std::uint32_t clk = bus_hz<G>;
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

  void init() const {
    enable_clock<G>();
    auto const m = static_cast<std::uint32_t>(C.mode);
    detail::set<"spi", "cr1">(G, detail::value<"spe">{0});
    detail::set<"spi", "cr1">(
      G, detail::value<"mstr">{1}, detail::value<"br">{br},
      detail::value<"cpol">{m >> 1U}, detail::value<"cpha">{m & 1U},
      detail::value<"ssm">{1}, detail::value<"ssi">{1},
      detail::value<"lsbfirst">{C.lsb_first ? 1U : 0U},
      detail::value<"dff">{0});
    detail::set<"spi", "cr1">(G, detail::value<"spe">{1});
  }

  // Full duplex over the longer of tx and rx.
  [[nodiscard]] auto transfer(std::span<std::uint8_t const> tx,
                              std::span<std::uint8_t>       rx) const {
    return lift([=] {
      return run(tx, rx);
    });
  }

  [[nodiscard]] auto write(std::span<std::uint8_t const> tx) const {
    return transfer(tx, {});
  }

  [[nodiscard]] auto read(std::span<std::uint8_t> rx) const {
    return transfer({}, rx);
  }

private:
  static auto flag(auto get) {
    return detail::poll([get] -> result<bool> {
      return get() != 0;
    });
  }

  static auto run(std::span<std::uint8_t const> tx, std::span<std::uint8_t> rx)
    -> result<> {
    auto const n = std::max(tx.size(), rx.size());
    for (std::size_t i = 0; i < n; ++i) {
      if (auto r = flag([] {
            return detail::get<"spi", "sr", "txe">(G);
          });
          !r) {
        return r;
      }
      detail::set_reg<"spi", "dr">(G, i < tx.size() ? tx[i] : 0xFFU);
      if (auto r = flag([] {
            return detail::get<"spi", "sr", "rxne">(G);
          });
          !r) {
        return r;
      }
      auto const b = static_cast<std::uint8_t>(detail::get_reg<"spi", "dr">(G));
      if (i < rx.size()) {
        rx[i] = b;
      }
    }
    // Done when the last bit has left, so chip select can go up.
    return flag([] {
      return detail::get<"spi", "sr", "bsy">(G) == 0 ? 1 : 0;
    });
  }
};

} // namespace erworks::hal::ip
