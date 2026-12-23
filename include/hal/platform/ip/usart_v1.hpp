#pragma once

/// @defgroup usart_v1 usart_v1
/// @ingroup ip
/// USART with SR/DR/BRR (F1, F2, F4, L1) or ISR/TDR/RDR/ICR (F0, F3, F7, L4),
/// 16x oversampling; 7 or 8 data bits, parity, 1 or 2 stop bits, half-duplex
/// (HDSEL: TX only, both ways, the receiver hears its own bytes) and RS-485
/// (DEM: the DE pin, as its alternate function, high around each frame; the
/// ISR layout only): polled write/read, and async_write on the TXE
/// interrupt. BRR and the CR1/CR2 bits used are the same on both. A cib component: list it,
/// and its irq in hal::interrupts.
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
#include <string_view>
#include <optional>

namespace erworks::hal::ip {
/// @addtogroup usart_v1
/// @{

/// @cond INTERNAL
// The ISR step, out of the class: instantiated once the port type is complete.
template <typename Port>
void on_tx_irq_of() {
  Port{}.on_tx_irq();
}
/// @endcond

/// USART v1 (SR or ISR layouts): a hal::serial_port with async_write on
/// the TXE interrupt (a cib component: list it and its irq in hal::interrupts).
/// @tparam G the instance.
/// @tparam C baud rate.
template <auto G, serial_config C>
struct usart_v1 : serial_base<clock> {
  static constexpr std::uint32_t baud = hz<C.baud>;                         ///< Bit rate.
  static constexpr std::uint32_t clk  = bus_hz<G>;                          ///< The APB clock.
  static constexpr bool          isr  = detail::has_reg<"usart", "isr", G>; ///< The ISR/TDR/RDR layout.
  /// LPUART (C0, G0, G4, H5, L4, U5, WB, WL...): BRR is 256 * clk / baud, 20 bits.
  static constexpr bool low_power = std::string_view{decltype(G)::name}.starts_with("lpuart");
  /// BRR: clk / baud as mantissa.fraction in sixteenths (oversampling by 16),
  /// or 256 * clk / baud on an LPUART.
  static constexpr std::uint32_t brr =
    low_power ? static_cast<std::uint32_t>((256ULL * clk + baud / 2) / baud) : (clk + baud / 2) / baud;
  /// The rate BRR gives.
  static constexpr std::uint32_t actual = low_power ? static_cast<std::uint32_t>(256ULL * clk / brr) : clk / brr;
  /// Bits a frame carries between start and stop: data and parity.
  static constexpr unsigned frame = C.data_bits + (C.parity != parity::none ? 1U : 0U);
  // shortcut: bytes only (try_put/try_get), so no 9 data bits; add 16-bit
  // put/get when a 9-bit protocol (multiprocessor mode) needs it.
  static_assert(C.data_bits == 7 or C.data_bits == 8, "hal: usart_v1 does 7 or 8 data bits");
  static_assert(frame != 7 or detail::has_field<"usart", "cr1", "m1", G>,
                "hal: 7 data bits without parity need a USART with M1 (7-bit frames)");
  static_assert(C.stop == stop_bits::one or C.stop == stop_bits::two,
                "hal: usart_v1 does 1 or 2 stop bits (0.5 and 1.5 are smartcard)");
  static_assert(C.mode == serial_mode::uart or C.mode == serial_mode::half_duplex or
                  C.mode == serial_mode::rs485,
                "hal: LIN, IrDA and smartcard modes not implemented yet");
  // shortcut: hardware DE only; a USART without DEM (F1, F4) would need a
  // DE pin driven around write() by software.
  static_assert(C.mode != serial_mode::rs485 or detail::has_field<"usart", "cr3", "dem", G>,
                "hal: RS-485 needs a USART with driver enable (DEM: F0, F3, F7, L4...)");
  /// The received data bits.
  static constexpr std::uint32_t data_mask = (1U << C.data_bits) - 1U;

  /// CR1 without UE: word length (M/M0 bit 12, M1 bit 28), PCE, PS, DE
  /// assertion and deassertion one bit time (16 sixteenths), TE, RE.
  static constexpr std::uint32_t cr1 =
    (frame == 9 ? 1U << 12U : 0U) | (frame == 7 ? 1U << 28U : 0U) |
    (C.parity != parity::none ? 1U << 10U : 0U) | (C.parity == parity::odd ? 1U << 9U : 0U) |
    (C.mode == serial_mode::rs485 ? 16U << 21U | 16U << 16U : 0U) | 1U << 3U | 1U << 2U;
  /// CR2: STOP (13:12).
  static constexpr std::uint32_t cr2 = (C.stop == stop_bits::two ? 2U : 0U) << 12U;
  /// CR3: HDSEL (3), DEM (14).
  static constexpr std::uint32_t cr3 = (C.mode == serial_mode::half_duplex ? 1U << 3U : 0U) |
                                       (C.mode == serial_mode::rs485 ? 1U << 14U : 0U);
  static_assert(low_power ? brr >= 0x300 and brr <= 0xF'FFFF : brr >= 16 and brr <= 0xFFFF,
                "hal: baud rate out of range for the bus clock");
  static_assert((actual > baud ? actual - baud : baud - actual) * 100 < baud * 2,
                "hal: baud rate off by 2% or more at this bus clock");

  /// Clock on, BRR, the line settings, transmitter and receiver on, enable.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"usart", "cr1">(G, 0U); // UE off: the settings below only change while off
    set_brr(brr);
    detail::set_reg<"usart", "cr2">(G, cr2);
    detail::set_reg<"usart", "cr3">(G, cr3);
    detail::set_reg<"usart", "cr1">(G, cr1);
    detail::set_reg<"usart", "cr1">(G, cr1 | 1U); // UE
  }

  /// Another bit rate, at run time (1-Wire's reset at 9600 baud): BRR with
  /// the USART off, then on again. Waits for nothing: call it between frames.
  /// @param b the BRR value, clk / baud (256 * clk / baud on an LPUART).
  static void set_brr(std::uint32_t b) {
    auto const on = detail::get_reg<"usart", "cr1">(G);
    detail::set_reg<"usart", "cr1">(G, on & ~1U);
    detail::set_reg<"usart", "brr">(G, b); // F1/F4 name the fields DIV_Mantissa/Fraction: the same bits
    detail::set_reg<"usart", "cr1">(G, on);
  }

  /// Turns the TXE interrupt on or off (for serial_base::async_write).
  /// @param on true to enable.
  static void tx_irq(bool on) {
    // CR1 bit 7: TXEIE, or TXFNFIE on FIFO USARTs (C0, G0, H5, U5...).
    auto const cr = detail::get_reg<"usart", "cr1">(G);
    detail::set_reg<"usart", "cr1">(G, on ? cr | 1U << 7U : cr & ~(1U << 7U));
  }

  static constexpr auto name       = decltype(G)::name; ///< The instance name, e.g. "usart2".
  /// The async trigger async_write waits on.
  static constexpr auto tx_trigger = name + stdx::ct_string{"_tx"};

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on every run.
  struct irq_flow
    : flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// The USART interrupt, for hal::interrupts.
  using irq = interrupt::irq<name, device_irq<name>, irq_priority,
                             interrupt::no_field_t, interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step: serial_base::on_tx_irq().
  static constexpr auto on_irq = flow::action<stdx::ct_string{"hal_"} + tx_trigger>(
    [] { on_tx_irq_of<usart_v1>(); });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*on_irq));

  /// Puts b in the transmit register if it is empty.
  /// @param b the byte.
  /// @return false while the register is full.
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

  /// @return true once the last stop bit has left (TC).
  static auto flushed() -> bool { return (status() & tc) != 0; }

  /// The received byte, if any.
  /// @return a byte (its data bits), nothing yet, or Error::overrun /
  /// Error::bus (parity, framing, noise);
  /// an error clears its flag.
  static auto try_get() -> result<std::optional<std::uint8_t>> {
    // SR then DR clears ORE, FE and NE (v1); ICR does (v2). A byte with FE or
    // NE also sets RXNE, so errors are checked first. The bits are the same.
    auto const sr = status();
    if ((sr & 0b1111U) != 0) { // ORE, NE, FE, PE
      if constexpr (isr) {
        detail::set_reg<"usart", "icr">(G, 0b1111U); // ORECF, NCF, FECF, PECF
      } else {
        static_cast<void>(detail::get_reg<"usart", "dr">(G));
      }
      return std::unexpected((sr & 0b1000U) != 0 ? Error::overrun : Error::bus);
    }
    if ((sr & rxne) != 0) {
      if constexpr (isr) {
        return static_cast<std::uint8_t>(detail::get_reg<"usart", "rdr">(G) & data_mask);
      } else {
        return static_cast<std::uint8_t>(detail::get_reg<"usart", "dr">(G) & data_mask);
      }
    }
    return std::nullopt;
  }

private:
  static constexpr std::uint32_t rxne = 1U << 5U, tc = 1U << 6U, txe = 1U << 7U;

  /// SR or ISR: the flags used sit at the same bits.
  static auto status() -> std::uint32_t {
    if constexpr (isr) {
      return detail::get_reg<"usart", "isr">(G);
    } else {
      return detail::get_reg<"usart", "sr">(G);
    }
  }
};

/// @}
} // namespace erworks::hal::ip
