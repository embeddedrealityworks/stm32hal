#pragma once

/// @defgroup i2c_target i2c_target
/// @ingroup ip
/// I2C as a target: the MCU answers at its own 7-bit address, clock
/// stretching on, and hands each write to the Handler (hal::i2c_target_handler)
/// and asks it for each byte read, from the event and error interrupts. A
/// cib component: list it, and its ev_irq and er_irq in hal::interrupts
/// (the same IRQ on parts with one I2C interrupt).
/// shortcut: one address, 7 bits, no general call, writes up to N bytes (the
/// rest dropped); add OAR2/10-bit when a protocol needs them.
#include <hal/i2c.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/ip/i2c_v2.hpp>
#include <hal/platform/rcc.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace erworks::hal {
/// @ingroup i2c_target
/// What an I2C target does with the controller's transfers, in the bus ISR:
/// `received(bytes)` once a write ends (STOP or a repeated START);
/// `requested()` gives each byte the controller reads.
/// @tparam H the handler type.
template <typename H>
concept i2c_target_handler = requires(std::span<std::uint8_t const> rx) {
  { H::received(rx) } -> std::same_as<void>;
  { H::requested() } -> std::same_as<std::uint8_t>;
};
} // namespace erworks::hal

namespace erworks::hal::ip {
/// @addtogroup i2c_target
/// @{

/// @cond INTERNAL
template <typename T>
void on_target_ev_of() {
  T::on_ev_irq();
}

template <typename T>
void on_target_er_of() {
  T::on_er_irq();
}

// The flows, interrupts and cib config both targets share.
template <typename T, auto G>
struct i2c_target_irqs {
  static constexpr auto name = decltype(G)::name;

  struct ev_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_ev"},
                  flow::log_policies::none> {};

  struct er_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_er"},
                  flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8;
  /// Separate event and error IRQs; else one for both (I2C v2 on C0, F0,
  /// G0...).
  static constexpr bool        split        = has_split_irq<name, "_ev">;
  using ev_irq = interrupt::irq<name + stdx::ct_string{"_ev"},
                                split_irq<name, "_ev">,
                                irq_priority,
                                interrupt::no_field_t,
                                interrupt::policies<>,
                                ev_flow>;
  using er_irq =
    std::conditional_t<split,
                       interrupt::irq<name + stdx::ct_string{"_er"},
                                      split_irq<name, "_er">,
                                      irq_priority,
                                      interrupt::no_field_t,
                                      interrupt::policies<>,
                                      er_flow>,
                       ev_irq>;
  // With one IRQ (I2C v2 only), ISR BERR, ARLO or OVR goes to the error
  // handler.
  static constexpr auto on_ev = flow::action<stdx::ct_string{"hal_"} + name +
                                             stdx::ct_string{"_target_ev"}>([] {
    if constexpr (not split) {
      if ((detail::get_reg<"i2c", "isr">(G) & 0x7U << 8U) != 0) {
        on_target_er_of<T>();
        return;
      }
    }
    on_target_ev_of<T>();
  });
  static constexpr auto on_er = flow::action<stdx::ct_string{"hal_"} + name +
                                             stdx::ct_string{"_target_er"}>([] {
    on_target_er_of<T>();
  });
  constexpr static auto config = cib::config(cib::exports<ev_flow, er_flow>,
                                             cib::extend<ev_flow>(*on_ev),
                                             cib::extend<er_flow>(*on_er));
};

// The bytes of the write in progress.
template <std::size_t N>
struct target_buffer {
  static inline std::array<std::uint8_t, N> bytes{};
  static inline std::size_t                 n{};

  static void add(std::uint8_t b) {
    if (n < N) {
      bytes[n++] = b;
    }
  }

  template <typename Handler>
  static void deliver() {
    if (n > 0) {
      Handler::received(std::span<std::uint8_t const>{bytes.data(), n});
      n = 0;
    }
  }
};

/// @endcond

/// I2C v1 (F1, F2, F4) as a target.
/// @tparam G the instance.
/// @tparam Address 7-bit own address.
/// @tparam Handler a hal::i2c_target_handler.
/// @tparam N the longest write kept.
template <auto               G,
          std::uint8_t       Address,
          i2c_target_handler Handler,
          std::size_t        N = 32>
struct i2c_target_v1 :
  i2c_target_irqs<i2c_target_v1<G, Address, Handler, N>, G> {
  static constexpr std::uint32_t mhz = bus_hz<G> / 1'000'000; ///< CR2.FREQ.
  static_assert(mhz >= 2 and mhz <= 50, "hal: I2C needs a 2 to 50 MHz APB");
  static_assert(Address >= 0x08 and Address <= 0x77,
                "hal: not a 7-bit target address");
  /// SR1, SR2 and CR1 bits.
  static constexpr std::uint32_t addr_f = 1U << 1, stopf = 1U << 4,
                                 rxne = 1U << 6, txe = 1U << 7, berr = 1U << 8,
                                 arlo = 1U << 9, af = 1U << 10, ovr = 1U << 11,
                                 tra = 1U << 2, pe = 1U, ack = 1U << 10;
  using buffer = target_buffer<N>;

  /// Clock, FREQ and the interrupts, own address (OAR1 bit 14 kept set), ACK
  /// on.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"i2c", "cr1">(G, 1U << 15); // SWRST
    detail::set_reg<"i2c", "cr1">(G, 0U);
    detail::set_reg<"i2c", "cr2">(G, mhz | 1U << 8 | 1U << 9 |
                                       1U << 10); // ITERREN, ITEVTEN, ITBUFEN
    detail::set_reg<"i2c", "oar1">(G, 1U << 14 | std::uint32_t{Address} << 1);
    detail::set_reg<"i2c", "cr1">(G, pe);
    detail::set_reg<"i2c", "cr1">(G, pe | ack); // ACK only sticks with PE set
  }

  /// ADDR: a new transfer (a repeated START ends the write before it); RXNE:
  /// a byte in; TXE while transmitting: the next byte out; STOPF: the end.
  static void on_ev_irq() {
    auto const sr1 = detail::get_reg<"i2c", "sr1">(G);
    auto const sr2 = detail::get_reg<"i2c", "sr2">(G); // after SR1: clears ADDR
    if ((sr1 & addr_f) != 0) {
      buffer::template deliver<Handler>();
    }
    if ((sr1 & rxne) != 0) {
      buffer::add(static_cast<std::uint8_t>(detail::get_reg<"i2c", "dr">(G)));
    }
    if ((sr1 & txe) != 0 and (sr2 & tra) != 0) {
      detail::set_reg<"i2c", "dr">(G, Handler::requested());
    }
    if ((sr1 & stopf) != 0) {
      detail::set_reg<"i2c", "cr1">(
        G, pe | ack); // after the SR1 read: clears STOPF
      buffer::template deliver<Handler>();
    }
  }

  /// AF: the controller NACKed the last byte it read, the normal end of a
  /// read; bus errors and overruns are cleared and the transfer goes on.
  static void on_er_irq() {
    auto const sr1 = detail::get_reg<"i2c", "sr1">(G);
    detail::set_reg<"i2c", "sr1">(G, sr1 & ~(af | berr | arlo | ovr)); // rc_w0
  }
};

/// I2C v2 (F0, F3, F7, L4...) as a target.
/// @tparam G the instance.
/// @tparam Address 7-bit own address.
/// @tparam Handler a hal::i2c_target_handler.
/// @tparam N the longest write kept.
template <auto               G,
          std::uint8_t       Address,
          i2c_target_handler Handler,
          std::size_t        N = 32>
struct i2c_target_v2 :
  i2c_target_irqs<i2c_target_v2<G, Address, Handler, N>, G> {
  static_assert(Address >= 0x08 and Address <= 0x77,
                "hal: not a 7-bit target address");
  /// ISR bits (the ICR clears the same positions).
  static constexpr std::uint32_t txe = 1U, txis = 1U << 1, rxne = 1U << 2,
                                 addr_f = 1U << 3, nackf = 1U << 4,
                                 stopf  = 1U << 5,
                                 errors = 0x7U << 8; // BERR, ARLO, OVR
  /// CR1: PE, TXIE, RXIE, ADDRIE, NACKIE, STOPIE, ERRIE.
  static constexpr std::uint32_t cr1 =
    1U | 1U << 1 | 1U << 2 | 1U << 3 | 1U << 4 | 1U << 5 | 1U << 7;
  /// TIMINGR for 100 kHz: a target uses its SDADEL/SCLDEL.
  static constexpr std::uint32_t timingr = i2c_v2_timing(kernel_hz<G>, 100'000);
  using buffer                           = target_buffer<N>;

  /// Clock, TIMINGR, own address, interrupts, enable.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"i2c", "cr1">(G, 0U);
    detail::set_reg<"i2c", ip::timingr<G>>(G, timingr);
    detail::set_reg<"i2c", "oar1">(G, 1U << 15 | std::uint32_t{Address}
                                                   << 1); // OA1EN
    detail::set_reg<"i2c", "cr1">(G, cr1);
  }

  /// ADDR: a new transfer (TXDR flushed before a read); RXNE: a byte in;
  /// TXIS: the next byte out; NACKF: the read is over; STOPF: the end.
  static void on_ev_irq() {
    auto const isr = detail::get_reg<"i2c", "isr">(G);
    if ((isr & rxne) != 0) {
      buffer::add(static_cast<std::uint8_t>(detail::get_reg<"i2c", "rxdr">(G)));
    }
    if ((isr & addr_f) != 0) {
      buffer::template deliver<Handler>();
      if ((isr & 1U << 16) != 0) {             // DIR: the controller reads
        detail::set_reg<"i2c", "isr">(G, txe); // flush a stale TXDR
      }
      detail::set_reg<"i2c", "icr">(G, addr_f);
    }
    if ((isr & txis) != 0) {
      detail::set_reg<"i2c", "txdr">(G, Handler::requested());
    }
    if ((isr & nackf) != 0) {
      detail::set_reg<"i2c", "icr">(G, nackf);
    }
    if ((isr & stopf) != 0) {
      detail::set_reg<"i2c", "icr">(G, stopf);
      buffer::template deliver<Handler>();
    }
  }

  /// Bus error, lost arbitration, overrun: cleared.
  static void on_er_irq() {
    detail::set_reg<"i2c", "icr">(G, errors);
  }
};

/// @}
} // namespace erworks::hal::ip
