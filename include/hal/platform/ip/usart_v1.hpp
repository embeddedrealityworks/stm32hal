#pragma once

// USART with SR/DR/BRR (F1, F2, F4, L1), polled. 16x oversampling.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/sender.hpp>
#include <hal/usart.hpp>

#include <cstdint>
#include <span>

namespace erworks::hal::ip {

template <auto G, usart_config C>
struct usart_v1 : blocking {
  static constexpr std::uint32_t baud = hz<C.baud>;
  static constexpr std::uint32_t clk  = bus_hz<G>;
  // BRR holds clk / baud as mantissa.fraction in sixteenths.
  static constexpr std::uint32_t brr  = (clk + baud / 2) / baud;
  static_assert(brr >= 16 and brr <= 0xFFFF,
                "hal: baud rate out of range for the bus clock");
  static_assert((clk / brr > baud ? clk / brr - baud : baud - clk / brr) * 100 <
                  baud * 2,
                "hal: baud rate off by 2% or more at this bus clock");

  void init() const {
    enable_clock<G>();
    detail::set<"usart", "cr1">(G, detail::value<"ue">{0});
    detail::set<"usart", "brr">(G, detail::value<"div_mantissa">{brr >> 4U},
                                detail::value<"div_fraction">{brr & 0xFU});
    detail::set<"usart", "cr2">(G, detail::value<"stop">{0});
    detail::set<"usart", "cr1">(G, detail::value<"m">{0},
                                detail::value<"pce">{0}, detail::value<"te">{1},
                                detail::value<"re">{1}, detail::value<"ue">{1});
  }

  // Completes when the last stop bit has left (TC).
  [[nodiscard]] auto write(std::span<std::uint8_t const> tx) const {
    return lift([tx] -> result<> {
      for (auto const b : tx) {
        if (auto r = detail::poll([] -> result<bool> {
              return detail::get<"usart", "sr", "txe">(G) != 0;
            });
            !r) {
          return r;
        }
        detail::set_reg<"usart", "dr">(G, b); // whole word: no read of DR
      }
      return detail::poll([] -> result<bool> {
        return detail::get<"usart", "sr", "tc">(G) != 0;
      });
    });
  }

  // Waits as long as it takes for each byte.
  [[nodiscard]] auto read(std::span<std::uint8_t> rx) const {
    return lift([rx] -> result<> {
      for (auto &b : rx) {
        while (true) {
          // Reading SR then DR clears ORE, FE and NE.
          auto const sr = detail::get_reg<"usart", "sr">(G);
          if ((sr & (1U << 5U)) != 0) { // RXNE
            b = static_cast<std::uint8_t>(detail::get_reg<"usart", "dr">(G));
            break;
          }
          if ((sr & (1U << 3U)) != 0) { // ORE
            static_cast<void>(detail::get_reg<"usart", "dr">(G));
            return std::unexpected(Error::overrun);
          }
          if ((sr & 0b110U) != 0) { // FE, NE
            static_cast<void>(detail::get_reg<"usart", "dr">(G));
            return std::unexpected(Error::bus);
          }
        }
      }
      return {};
    });
  }
};

} // namespace erworks::hal::ip
