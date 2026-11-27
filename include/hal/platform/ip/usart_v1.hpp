#pragma once

// USART with SR/DR/BRR (F1, F2, F4, L1) or ISR/TDR/RDR/ICR (F0, F3, F7, L4),
// 8N1, 16x oversampling: polled write/read, and async_write on the TXE
// interrupt. BRR and the CR1/CR2 bits used are the same on both. A cib component: list it,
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
  static constexpr bool          isr  = detail::has_reg<"usart", "isr", G>;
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
    if ((status() & txe) == 0) {
      return false;
    }
    if constexpr (isr) {
      detail::set_reg<"usart", "tdr">(G, b);
    } else {
      detail::set_reg<"usart", "dr">(G, b); // whole word: no read of DR
    }
    return true;
  }

  static auto flushed() -> bool { return (status() & tc) != 0; }

  static auto try_get() -> result<std::optional<std::uint8_t>> {
    // SR then DR clears ORE, FE and NE (v1); ICR does (v2). A byte with FE or
    // NE also sets RXNE, so errors are checked first. The bits are the same.
    auto const sr = status();
    if ((sr & 0b1110U) != 0) { // ORE, NE, FE
      if constexpr (isr) {
        detail::set_reg<"usart", "icr">(G, 0b1110U); // ORECF, NCF, FECF
      } else {
        static_cast<void>(detail::get_reg<"usart", "dr">(G));
      }
      return std::unexpected((sr & 0b1000U) != 0 ? Error::overrun : Error::bus);
    }
    if ((sr & rxne) != 0) {
      return static_cast<std::uint8_t>(isr ? detail::get_reg<"usart", "rdr">(G)
                                           : detail::get_reg<"usart", "dr">(G));
    }
    return std::nullopt;
  }

private:
  static constexpr std::uint32_t rxne = 1U << 5U, tc = 1U << 6U, txe = 1U << 7U;

  // SR or ISR: the flags used sit at the same bits.
  static auto status() -> std::uint32_t {
    if constexpr (isr) {
      return detail::get_reg<"usart", "isr">(G);
    } else {
      return detail::get_reg<"usart", "sr">(G);
    }
  }
};

} // namespace erworks::hal::ip
