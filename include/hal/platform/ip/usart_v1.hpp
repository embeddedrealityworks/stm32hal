#pragma once

/// @defgroup usart_v1 usart_v1
/// @ingroup ip
/// USART with SR/DR/BRR (F1, F2, F4, L1) or ISR/TDR/RDR/ICR (F0, F3, F7, L4),
/// 16x oversampling; 7 or 8 data bits, parity, 1 or 2 stop bits, half-duplex
/// (HDSEL: TX only, both ways, the receiver hears its own bytes) and RS-485
/// (DEM: the DE pin, as its alternate function, high around each frame; the
/// ISR layout only). BRR and the CR1/CR2 bits used are the same on both.
/// Writes run on the TXE and TC interrupts, received bytes and line errors go
/// to hal::serial_received<port> from the RXNE one. A cib component: list it,
/// and its irq in hal::interrupts.
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/serial.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace erworks::hal {
/// @ingroup usart_v1
/// What a USART's line carries besides plain UART framing.
/// LIN is hal::lin (lin.hpp).
/// shortcut: no IrDA or smartcard; add them when a board needs one.
enum class serial_mode : std::uint8_t {
  uart,        ///< Plain asynchronous.
  rs485,       ///< DE pin driven around each transmission.
  half_duplex, ///< TX pin only, both ways (1-Wire, some servos).
};
} // namespace erworks::hal

namespace erworks::hal::ip {
/// @addtogroup usart_v1
/// @{

/// @cond INTERNAL
// The ISR step, out of the class: instantiated once the port type is complete.
template <typename Port>
void on_usart_irq_of() {
  Port::on_irq();
}

/// @endcond

/// USART v1 (SR or ISR layouts): a hal::serial_driver.
/// @tparam G the instance.
/// @tparam C baud rate, data bits, parity, stop bits.
/// @tparam Mode plain, RS-485 or half-duplex.
template <auto G, serial_config C, serial_mode Mode>
struct usart_v1 : serial {
  static constexpr std::uint32_t baud = hz<C.baud>;   ///< Bit rate.
  static constexpr std::uint32_t clk  = kernel_hz<G>; ///< The kernel clock.
  static constexpr bool          isr =
    detail::has_reg<"usart", "isr", G>; ///< The ISR/TDR/RDR layout.
  /// LPUART (C0, G0, G4, H5, L4, U5, WB, WL...): BRR is 256 * clk / baud, 20
  /// bits.
  static constexpr bool low_power =
    std::string_view{decltype(G)::name}.starts_with("lpuart");
  /// BRR: clk / baud as mantissa.fraction in sixteenths (oversampling by 16),
  /// or 256 * clk / baud on an LPUART.
  static constexpr std::uint32_t brr =
    low_power ? static_cast<std::uint32_t>((256ULL * clk + baud / 2) / baud)
              : (clk + baud / 2) / baud;
  /// The rate BRR gives.
  static constexpr std::uint32_t actual =
    low_power ? static_cast<std::uint32_t>(256ULL * clk / brr) : clk / brr;
  /// Bits a frame carries between start and stop: data and parity.
  static constexpr unsigned frame =
    C.data_bits + (C.parity != Parity::none ? 1U : 0U);
  // shortcut: bytes only (try_put/try_get), so no 9 data bits; add 16-bit
  // put/get when a 9-bit protocol (multiprocessor mode) needs it.
  static_assert(C.data_bits == 7 or C.data_bits == 8,
                "hal: usart_v1 does 7 or 8 data bits");
  static_assert(
    frame != 7 or detail::has_field<"usart", "cr1", "m1", G>,
    "hal: 7 data bits without parity need a USART with M1 (7-bit frames)");
  // shortcut: hardware DE only; a USART without DEM (F1, F4) would need a
  // DE pin driven around write() by software.
  static_assert(
    Mode != serial_mode::rs485 or detail::has_field<"usart", "cr3", "dem", G>,
    "hal: RS-485 needs a USART with driver enable (DEM: F0, F3, F7, L4...)");
  /// The received data bits.
  static constexpr std::uint32_t data_mask = (1U << C.data_bits) - 1U;

  /// CR1's interrupt enables (RXFNEIE, TXFNFIE on FIFO USARTs), and the status
  /// flags at the same bits.
  static constexpr std::uint32_t rxneie = 1U << 5U, tcie = 1U << 6U,
                                 txeie = 1U << 7U, rxne = rxneie, tc = tcie,
                                 txe = txeie;
  /// CR1's UE: bit 0 in the ISR layout; in the SR layout that one is SBK.
  static constexpr std::uint32_t ue  = isr ? 1U : 1U << 13U;
  /// CR1 without UE: word length (M/M0 bit 12, M1 bit 28), PCE, PS, DE
  /// assertion and deassertion one bit time (16 sixteenths), RXNEIE, TE, RE.
  static constexpr std::uint32_t cr1 =
    (frame == 9 ? 1U << 12U : 0U) | (frame == 7 ? 1U << 28U : 0U) |
    (C.parity != Parity::none ? 1U << 10U : 0U) |
    (C.parity == Parity::odd ? 1U << 9U : 0U) |
    (Mode == serial_mode::rs485 ? 16U << 21U | 16U << 16U : 0U) | rxneie |
    1U << 3U | 1U << 2U;
  /// CR2: STOP (13:12).
  static constexpr std::uint32_t cr2 = (C.stop_bits == StopBits::two ? 2U : 0U)
                                       << 12U;
  /// CR3: HDSEL (3), DEM (14).
  static constexpr std::uint32_t cr3 =
    (Mode == serial_mode::half_duplex ? 1U << 3U : 0U) |
    (Mode == serial_mode::rs485 ? 1U << 14U : 0U);
  static_assert(low_power ? brr >= 0x300 and brr <= 0xFFFFF
                          : brr >= 16 and brr <= 0xFFFF,
                "hal: baud rate out of range for the bus clock");
  static_assert((actual > baud ? actual - baud : baud - actual) * 100 <
                  baud * 2,
                "hal: baud rate off by 2% or more at this bus clock");

  /// Clock on, BRR, the line settings, transmitter and receiver on, enable.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"usart", "cr1">(
      G, 0U); // UE off: the settings below only change while off
    set_brr(brr);
    detail::set_reg<"usart", "cr2">(G, cr2);
    detail::set_reg<"usart", "cr3">(G, cr3);
    detail::set_reg<"usart", "cr1">(G, cr1);
    detail::set_reg<"usart", "cr1">(G, cr1 | ue);
  }

  /// Another bit rate, at run time (1-Wire's reset at 9600 baud): BRR with
  /// the USART off, then on again. Waits for nothing: call it between frames.
  /// @param b the BRR value, clk / baud (256 * clk / baud on an LPUART).
  static void set_brr(std::uint32_t b) {
    auto const on = detail::get_reg<"usart", "cr1">(G);
    detail::set_reg<"usart", "cr1">(G, on & ~ue);
    detail::set_reg<"usart", "brr">(
      G, b); // F1/F4 name the fields DIV_Mantissa/Fraction: the same bits
    detail::set_reg<"usart", "cr1">(G, on);
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "usart2".
  static constexpr auto trigger =
    name + stdx::ct_string{"_tx"}; ///< The async trigger a write waits on.

  /// The hal::serial_driver hook.
  /// @param data the bytes.
  [[nodiscard]] static auto write_impl(std::span<std::byte const> data)
    -> async::sender auto {
    return detail::finish_on<trigger>(
      [data] {
        begin(data);
      },
      [] {
        tx_irqs(0);
      });
  }

  /// Starts a write that on_irq() runs to the last stop bit.
  static void begin(std::span<std::byte const> data) {
    pending = data;
    tx_irqs(data.empty() ? tcie : txeie);
  }

  /// RXNE or a line error: serial_received; TXE: the next byte; TC: the write
  /// is done.
  static void on_irq() {
    if (auto const got = try_get(); not got) {
      cib::service<serial_received<usart_v1>>(
        result<std::span<std::byte const>>{std::unexpected(got.error())});
    } else if (*got) {
      auto const b = static_cast<std::byte>(**got);
      cib::service<serial_received<usart_v1>>(
        result<std::span<std::byte const>>{
          std::span{&b, 1}
      });
    }
    auto const on = detail::get_reg<"usart", "cr1">(G);
    if ((on & txeie) != 0) {
      if (try_put(std::to_integer<std::uint8_t>(pending.front()))) {
        pending = pending.subspan(1);
        if (pending.empty()) {
          tx_irqs(tcie); // the byte just put has cleared TC
        }
      }
    } else if ((on & tcie) != 0 and flushed()) {
      tx_irqs(0);
      detail::finish<trigger>({});
    }
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// The USART interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name>,
                             irq_priority,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      on_usart_irq_of<usart_v1>();
    });

  /// Its cib configuration: the flow, its step, and the service it calls.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow, serial_received<usart_v1>>,
                cib::extend<irq_flow>(*irq_step));

  // The polled primitives, for drivers that own the line (hal::onewire).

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
  static auto flushed() -> bool {
    return (status() & tc) != 0;
  }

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
        return static_cast<std::uint8_t>(detail::get_reg<"usart", "rdr">(G) &
                                         data_mask);
      } else {
        return static_cast<std::uint8_t>(detail::get_reg<"usart", "dr">(G) &
                                         data_mask);
      }
    }
    return std::nullopt;
  }

private:
  static inline std::span<std::byte const> pending{};

  /// The write's interrupts: TXEIE, TCIE or none.
  static void tx_irqs(std::uint32_t on) {
    detail::set_reg<"usart", "cr1">(
      G, (detail::get_reg<"usart", "cr1">(G) & ~(txeie | tcie)) | on);
  }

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
