#pragma once

/// @defgroup i2c_v2 i2c_v2
/// @ingroup ip
/// I2C with TIMINGR/ISR/CR2.NBYTES (F0, F3, F7, L4, G4...), polled
/// controller, timeouts on hal::clock. The hardware runs the bytes: CR2 holds
/// the address, count and direction, START begins, AUTOEND sends the STOP.
/// A write then read is a write without AUTOEND, then a repeated START.
/// async_write runs on the event and error interrupts: TXIS feeds TXDR,
/// STOPF ends it (after a NACK too, which AUTOEND follows with the STOP). A
/// cib component: list it, and its ev_irq and er_irq in hal::interrupts
/// (the same IRQ on parts with one I2C interrupt).
#include <hal/i2c.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace erworks::hal::ip {
/// @addtogroup i2c_v2
/// @{

/// TIMINGR, named TIMING on WB0x and WL3x.
template <auto G>
constexpr auto timingr = [] {
  if constexpr (detail::has_reg<"i2c", "timing", G>) {
    return stdx::ct_string{"timing"};
  } else {
    return stdx::ct_string{"timingr"};
  }
}();

/// TIMINGR for an I2C v2 kernel clock: PRESC, SCLDEL, SDADEL, SCLH, SCLL
/// (RM0316 26.4.10, "I2C timings"). The prescaler starts from a 250 ns
/// (100 kHz) or 125 ns (400 kHz) step and shrinks until every field fits; the
/// data hold (SDADEL) is at least tf - tAF(min) - 3 kernel clocks (analog
/// filter on, DNF 0). At 8, 16 and 48 MHz it gives the reference manual's
/// 100 kHz table values, at 8 MHz its 400 kHz one.
/// @param f the kernel clock, Hz.
/// @param speed 100'000 or 400'000.
/// @return TIMINGR, or 0 when the clock is too slow for the speed.
constexpr auto i2c_v2_timing(std::uint32_t f, std::uint32_t speed) -> std::uint32_t {
  bool const fast = speed == 400'000;
  // ns: SCL low and high, data setup (SCLDEL) and hold (SDADEL) aimed at; fall time, filter delays.
  std::uint64_t const low = fast ? 1250 : 5000, high = fast ? 500 : 4000, setup = fast ? 500 : 1250,
                      hold = fast ? 125 : 500, tf = 300, af_min = 50, af_max = 260;
  // Times are compared as ns * f (a kernel clock is 1e9 there), to stay in integers.
  std::uint64_t const clk = f, giga = 1'000'000'000;
  if (4 * giga >= (low - af_max) * clk or giga >= high * clk) {
    return 0; // the RM's minimum kernel clock for the speed
  }
  auto const ceil_div = [](std::uint64_t a, std::uint64_t b) { return (a + b - 1) / b; };
  std::uint64_t const start = clk * (fast ? 125 : 250) / giga; // PRESC + 1 for the step
  std::uint64_t const hold_min = tf * clk > af_min * clk + 3 * giga ? tf * clk - af_min * clk - 3 * giga : 0;
  for (std::uint64_t p1 = std::clamp<std::uint64_t>(start, 1, 16); p1 >= 1; --p1) {
    auto const steps = [&](std::uint64_t ns) { return ceil_div(ns * clk, p1 * giga); }; // rounded up
    std::uint64_t const scll = steps(low) - 1, sclh = steps(high) - 1, scldel = steps(setup) - 1;
    std::uint64_t const sdadel = std::max(steps(hold), ceil_div(hold_min, p1 * giga));
    if (scll <= 255 and sclh <= 255 and scldel <= 15 and sdadel <= 15) {
      return static_cast<std::uint32_t>((p1 - 1) << 28U | scldel << 20U | sdadel << 16U | sclh << 8U | scll);
    }
  }
  return 0;
}

/// The kernel clock of an I2C v2 instance at reset: HSI 8 MHz where RCC has
/// CFGR3.I2CxSW (F0, F3), else its APB clock (CCIPR I2CxSEL = 0 elsewhere).
/// shortcut: the reset selection only, like usart_v1's bus_hz; read the
/// CCIPR field when an app selects HSI16 or SYSCLK.
template <auto G>
constexpr std::uint32_t i2c_v2_kernel_hz =
  detail::has_field<"rcc", "cfgr3", "i2c1sw", mcu::rcc> ? 8'000'000U : bus_hz<G>;

/// @cond INTERNAL
// The ISR steps, out of the class: instantiated once the bus type is complete.
template <typename Bus>
void on_v2_ev_irq_of() {
  Bus::on_ev_irq();
}
template <typename Bus>
void on_v2_er_irq_of() {
  Bus::on_er_irq();
}
/// @endcond

/// I2C v2 (F0, F3, F7, L4, G4...): polled hal::i2c_bus; the hardware runs
/// the bytes. TIMINGR from the reset kernel clock (i2c_v2_kernel_hz).
/// @tparam G the instance.
/// @tparam C bus speed: 100 or 400 kHz.
template <auto G, i2c_config C>
struct i2c_v2 : i2c_base {
  /// SCL target, Hz.
  static constexpr std::uint32_t speed = hz<C.speed>;

  static_assert(speed == 100'000 or speed == 400'000,
                "hal: I2C v2 runs at 100 or 400 kHz");
  /// TIMINGR for the kernel clock: PRESC, SCLDEL, SDADEL, SCLH, SCLL.
  static constexpr std::uint32_t timingr = i2c_v2_timing(i2c_v2_kernel_hz<G>, speed);
  static_assert(timingr != 0, "hal: no I2C v2 timing for this kernel clock (too slow for the speed?)");

  /// @cond INTERNAL
  // ISR
  static constexpr std::uint32_t txis = 1U << 1U, rxne = 1U << 2U,
                                 nackf = 1U << 4U, stopf = 1U << 5U,
                                 tc = 1U << 6U, berr = 1U << 8U,
                                 arlo = 1U << 9U;
  /// @endcond

  /// Clock on, TIMINGR, enable. CR1 is written whole: its SWRST bit is
  /// write-only, so no read-modify-write; PE is the only bit this driver sets.
  static void init() {
    enable_clock<G>();
    detail::set_reg<"i2c", "cr1">(G, 0);
    detail::set_reg<"i2c", ip::timingr<G>>(G, timingr);
    detail::set_reg<"i2c", "cr1">(G, 1); // PE
  }

  /// hal::i2c_bus: writes tx, then reads rx after a repeated start; up to 255
  /// bytes each way.
  /// @param addr 7-bit device address.
  /// @param tx bytes written first.
  /// @param rx bytes read after.
  /// @param timeout for the whole transfer.
  /// @return nothing, or Error::nack, Error::bus, Error::arbitration, Error::timeout.
  static auto transfer(std::uint8_t addr, std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t> rx, milliseconds timeout)
    -> result<> {
    if (tx.size() > 255 or rx.size() > 255) {
      return std::unexpected(Error::bus);
    }
    auto const expired = clock{}.deadline(timeout);
    while (detail::get<"i2c", "isr", "busy">(G) != 0) {
      if (expired()) {
        return std::unexpected(Error::bus); // held low by a device
      }
    }
    auto r = result<>{};
    if (not tx.empty() or rx.empty()) {
      start(addr, tx.size(), false, rx.empty());
      for (std::size_t i = 0; r and i < tx.size(); ++i) {
        r = wait(txis, expired);
        if (r) {
          detail::set_reg<"i2c", "txdr">(G, tx[i]);
        }
      }
      if (r) {
        r = wait(rx.empty() ? stopf : tc, expired);
      }
    }
    if (r and not rx.empty()) {
      start(addr, rx.size(), true, true);
      for (std::size_t i = 0; r and i < rx.size(); ++i) {
        r = wait(rxne, expired);
        if (r) {
          rx[i] = static_cast<std::uint8_t>(detail::get_reg<"i2c", "rxdr">(G));
        }
      }
      if (r) {
        r = wait(stopf, expired);
      }
    }
    if (r) {
      detail::set<"i2c", "icr">(G, detail::value<"stopcf">{1});
    } else if (r.error() == Error::timeout) {
      reset(); // a transfer stuck mid-way: PE off clears the state machine
    }
    return r;
  }

  static constexpr auto name       = decltype(G)::name; ///< The instance name, e.g. "i2c1".
  /// The async trigger async_write waits on.
  static constexpr auto tx_trigger = name + stdx::ct_string{"_tx"};

  /// Starts an interrupt-driven write (for i2c_base::async_write): up to 255
  /// bytes, AUTOEND.
  /// @param addr 7-bit device address.
  /// @param tx the bytes; must outlive the write.
  static void begin_write(std::uint8_t addr, std::span<std::uint8_t const> tx) {
    if (tx.size() > 255 or detail::get<"i2c", "isr", "busy">(G) != 0) {
      i2c_v2{}.complete_write(std::unexpected(Error::bus));
      return;
    }
    async_tx     = tx;
    async_result = {};
    detail::set_reg<"i2c", "cr1">(G, 1U | irq_bits); // PE, the interrupts
    start(addr, tx.size(), false, true);
  }

  /// TXIS: the next byte; NACKF: remember it, the STOP follows; STOPF: done.
  static void on_ev_irq() {
    auto const isr = detail::get_reg<"i2c", "isr">(G);
    if ((isr & nackf) != 0) {
      detail::set<"i2c", "icr">(G, detail::value<"nackcf">{1});
      async_result = std::unexpected(Error::nack);
    }
    if ((isr & txis) != 0 and not async_tx.empty()) {
      detail::set_reg<"i2c", "txdr">(G, async_tx.front());
      async_tx = async_tx.subspan(1);
    }
    if ((isr & stopf) != 0) {
      detail::set<"i2c", "icr">(G, detail::value<"stopcf">{1});
      finish(async_result);
    }
  }

  /// A bus error or lost arbitration: the write ends there; PE off clears
  /// the state machine.
  static void on_er_irq() {
    auto const isr = detail::get_reg<"i2c", "isr">(G);
    detail::set<"i2c", "icr">(G, detail::value<"berrcf">{1}, detail::value<"arlocf">{1});
    reset();
    finish(std::unexpected((isr & arlo) != 0 ? Error::arbitration : Error::bus));
  }

  /// The event interrupt's flow. Unlogged: a named flow logs start, steps and end on every run.
  struct ev_flow : flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_ev"},
                                 flow::log_policies::none> {};
  /// The error interrupt's flow.
  struct er_flow : flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_er"},
                                 flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// Separate event and error IRQs; else one for both (C0, F0, G0, L0...).
  static constexpr bool split = has_split_irq<name, "_ev">;

  /// The event interrupt, for hal::interrupts.
  using ev_irq = interrupt::irq<name + stdx::ct_string{"_ev"}, split_irq<name, "_ev">,
                                irq_priority, interrupt::no_field_t, interrupt::policies<>, ev_flow>;
  /// The error interrupt, for hal::interrupts: ev_irq where they are one.
  using er_irq = std::conditional_t<
    split,
    interrupt::irq<name + stdx::ct_string{"_er"}, split_irq<name, "_er">, irq_priority,
                   interrupt::no_field_t, interrupt::policies<>, er_flow>,
    ev_irq>;

  /// ev_flow's step; with one IRQ, the error handler when BERR or ARLO is set.
  static constexpr auto on_ev = flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_ev_step"}>([] {
    if constexpr (not split) {
      if ((detail::get_reg<"i2c", "isr">(G) & (berr | arlo)) != 0) {
        on_v2_er_irq_of<i2c_v2>();
        return;
      }
    }
    on_v2_ev_irq_of<i2c_v2>();
  });
  /// er_flow's step.
  static constexpr auto on_er = flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_er_step"}>(
    [] { on_v2_er_irq_of<i2c_v2>(); });

  /// Its cib configuration: the flows and their steps.
  constexpr static auto config = cib::config(cib::exports<ev_flow, er_flow>, cib::extend<ev_flow>(*on_ev),
                                             cib::extend<er_flow>(*on_er));

private:
  /// CR1: TXIE, NACKIE, STOPIE, ERRIE.
  static constexpr std::uint32_t irq_bits = 1U << 1U | 1U << 4U | 1U << 5U | 1U << 7U;
  static inline std::span<std::uint8_t const> async_tx{};
  static inline result<>                      async_result{};

  static void finish(result<> r) {
    detail::set_reg<"i2c", "cr1">(G, 1U); // interrupts off, PE on
    i2c_v2{}.complete_write(r);
  }

  static void start(std::uint8_t addr, std::size_t n, bool read, bool autoend) {
    detail::set_reg<"i2c", "cr2">(
      G, (std::uint32_t{addr} << 1U) | (read ? 1U << 10U : 0U) |
           (1U << 13U) | (static_cast<std::uint32_t>(n) << 16U) |
           (autoend ? 1U << 25U : 0U)); // SADD, RD_WRN, START, NBYTES, AUTOEND
  }

  static void reset() {
    detail::set_reg<"i2c", "cr1">(G, 0);
    detail::set_reg<"i2c", "cr1">(G, 1); // PE
  }

  /// Waits for an ISR flag. A NACK ends the transfer with a STOP the
  /// hardware sends; a bus error or lost arbitration ends it at once.
  static auto wait(std::uint32_t flag, auto const &expired) -> result<> {
    while (true) {
      auto const isr = detail::get_reg<"i2c", "isr">(G);
      if ((isr & (berr | arlo)) != 0) {
        detail::set<"i2c", "icr">(G, detail::value<"berrcf">{1},
                                  detail::value<"arlocf">{1});
        return std::unexpected((isr & arlo) != 0 ? Error::arbitration
                                                 : Error::bus);
      }
      if ((isr & nackf) != 0) {
        while (detail::get<"i2c", "isr", "stopf">(G) == 0 and not expired()) {}
        detail::set<"i2c", "icr">(G, detail::value<"nackcf">{1},
                                  detail::value<"stopcf">{1});
        return std::unexpected(Error::nack);
      }
      if ((isr & flag) != 0) {
        return {};
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal::ip
