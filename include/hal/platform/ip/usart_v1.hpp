#pragma once

// USART with SR/DR/BRR (F1, F2, F4, L1), 8N1, 16x oversampling: polled
// write/read, and async_write on the TXE interrupt. A cib component: list it,
// and its irq in hal::interrupts.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>
#include <hal/serial.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>

namespace erworks::hal::ip {

// The ISR step, out of the class: instantiated once the port type is complete.
template <typename Port>
void on_tx_irq_of() {
  Port{}.on_tx_irq();
}

template <auto G, serial_config C>
struct usart_v1 : serial_base<clock> {
  static constexpr std::uint32_t baud = hz<C.baud>;
  static constexpr std::uint32_t clk  = bus_hz<G>;
  // BRR holds clk / baud as mantissa.fraction in sixteenths.
  static constexpr std::uint32_t brr  = (clk + baud / 2) / baud;
  static_assert(brr >= 16 and brr <= 0xFFFF,
                "hal: baud rate out of range for the bus clock");
  static_assert((clk / brr > baud ? clk / brr - baud : baud - clk / brr) * 100 <
                  baud * 2,
                "hal: baud rate off by 2% or more at this bus clock");

  static void init() {
    enable_clock<G>();
    detail::set<"usart", "cr1">(G, detail::value<"ue">{0});
    detail::set<"usart", "brr">(G, detail::value<"div_mantissa">{brr >> 4U},
                                detail::value<"div_fraction">{brr & 0xFU});
    detail::set<"usart", "cr2">(G, detail::value<"stop">{0});
    detail::set<"usart", "cr1">(G, detail::value<"m">{0},
                                detail::value<"pce">{0}, detail::value<"te">{1},
                                detail::value<"re">{1}, detail::value<"ue">{1});
  }

  static void tx_irq(bool on) {
    detail::set<"usart", "cr1">(G, detail::value<"txeie">{on ? 1U : 0U});
  }

  static constexpr auto name       = decltype(G)::name; // "usart2"
  static constexpr auto tx_trigger = name + stdx::ct_string{"_tx"};

  // Unlogged: a named flow logs start, steps and end on every run.
  struct irq_flow
    : flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; // mid-range of 0 to 15

  using irq = interrupt::irq<name, device_irq<name>, irq_priority,
                             interrupt::no_field_t, interrupt::policies<>,
                             irq_flow>;

  static constexpr auto on_irq = flow::action<stdx::ct_string{"hal_"} + tx_trigger>(
    [] { on_tx_irq_of<usart_v1>(); });

  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

  static auto try_put(std::uint8_t b) -> bool {
    if (detail::get<"usart", "sr", "txe">(G) == 0) {
      return false;
    }
    detail::set_reg<"usart", "dr">(G, b); // whole word: no read of DR
    return true;
  }

  static auto flushed() -> bool {
    return detail::get<"usart", "sr", "tc">(G) != 0;
  }

  static auto try_get() -> result<std::optional<std::uint8_t>> {
    // One SR read, then DR: that clears ORE, FE and NE. A byte with FE or NE
    // also sets RXNE, so errors are checked first.
    auto const sr = detail::get_reg<"usart", "sr">(G);
    if ((sr & 0b1110U) != 0) { // ORE, NE, FE
      static_cast<void>(detail::get_reg<"usart", "dr">(G));
      return std::unexpected((sr & 0b1000U) != 0 ? Error::overrun : Error::bus);
    }
    if ((sr & (1U << 5U)) != 0) { // RXNE
      return static_cast<std::uint8_t>(detail::get_reg<"usart", "dr">(G));
    }
    return std::nullopt;
  }
};

} // namespace erworks::hal::ip
