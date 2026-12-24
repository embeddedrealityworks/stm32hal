#pragma once

/// @defgroup i2c_v1 i2c_v1
/// @ingroup ip
/// I2C with SR1/SR2/CCR (F1, F2, F4, L1), run by the event and error
/// interrupts: list the bus as a cib component and its ev_irq and er_irq in
/// hal::interrupts. Sequences from RM0008 and RM0090 "master receiver": 1, 2
/// and N byte reads differ.
#include <hal/i2c.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/rcc.hpp>

#include <cib/cib.hpp>
#include <conc/concurrency.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {
/// @addtogroup i2c_v1
/// @{

/// @cond INTERNAL
// The ISR steps, out of the class: instantiated once the bus type is complete.
template <typename Bus>
void on_ev_irq_of() {
  Bus::on_ev_irq();
}

template <typename Bus>
void on_er_irq_of() {
  Bus::on_er_irq();
}

/// @endcond

/// I2C v1 (F1, F2, F4, L1): a hal::i2c_driver.
/// @tparam G the instance.
/// @tparam C bus speed.
template <auto G, i2c_config C>
struct i2c_v1 : i2c {
  static constexpr std::uint32_t clk = bus_hz<G>; ///< APB1 clock.
  static constexpr std::uint32_t speed =
    std::min(hz<C.max_speed>, 400'000U); ///< SCL target, Hz.
  static constexpr std::uint32_t mhz =
    clk / 1'000'000; ///< CR2.FREQ: APB1 in MHz.
  static_assert(mhz >= 2 and mhz <= 50, "hal: I2C needs a 2 to 50 MHz APB");
  static_assert(speed > 0, "hal: I2C max_speed is 0");

  static constexpr bool fast = speed > 100'000; ///< Fast mode (over 100 kHz).
  /// Rounded up, so SCL never runs above the asked speed. Fast mode uses
  /// duty 2:1 (Tlow/Thigh), which needs no particular APB frequency.
  static constexpr std::uint32_t ccr =
    fast ? std::max<std::uint32_t>(1, (clk + 3 * speed - 1) / (3 * speed))
         : std::max<std::uint32_t>(4, (clk + 2 * speed - 1) / (2 * speed));
  static_assert(ccr <= 0xFFF, "hal: I2C speed too low for this APB clock");
  /// Maximum rise time, 1000 ns standard and 300 ns fast, in APB cycles + 1.
  static constexpr std::uint32_t trise = fast ? mhz * 300 / 1000 + 1 : mhz + 1;

  /// @cond INTERNAL
  // SR1
  static constexpr std::uint32_t sb = 1U << 0U, addr_f = 1U << 1U,
                                 btf = 1U << 2U, rxne = 1U << 6U,
                                 txe = 1U << 7U, berr = 1U << 8U,
                                 arlo = 1U << 9U, af = 1U << 10U;
  /// @endcond

  /// Turns the clock on and programs the timing (CR2, CCR, TRISE).
  static void init() {
    enable_clock<G>();
    // A reset clears a BUSY flag stuck from a glitch (F1 errata 2.13.7).
    detail::set<"i2c", "cr1">(G, detail::value<"swrst">{1});
    detail::set<"i2c", "cr1">(G, detail::value<"swrst">{0});
    detail::set<"i2c", "cr2">(G, detail::value<"freq">{mhz});
    detail::set<"i2c", "ccr">(G, detail::value<"f_s">{fast ? 1U : 0U},
                              detail::value<"duty">{0},
                              detail::value<"ccr">{ccr});
    detail::set<"i2c", "trise">(G, detail::value<"trise">{trise});
    detail::set<"i2c", "cr1">(G, detail::value<"pe">{1});
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "i2c1".
  static constexpr auto trigger =
    name + stdx::ct_string{"_done"}; ///< The async trigger a transfer waits on.

  /// The hal::i2c_driver hook.
  /// @param addr 7-bit device address.
  /// @param tx bytes written first.
  /// @param rx bytes read after a repeated start; both empty only probes.
  /// shortcut: no timeout, a device holding SCL low stalls it; compose with
  /// async::timeout_after where that matters (a stop resets the bus).
  [[nodiscard]] static auto transfer_impl(std::uint8_t               addr,
                                          std::span<std::byte const> tx,
                                          std::span<std::byte>       rx)
    -> async::sender auto {
    return detail::finish_on<trigger>(
      [=] {
        begin(addr, tx, rx);
      },
      [] {
        init();
      });
  }

  /// Starts a transfer that the interrupts below run from the START to the
  /// STOP.
  static void begin(std::uint8_t               addr,
                    std::span<std::byte const> tx,
                    std::span<std::byte>       rx) {
    if (detail::get<"i2c", "sr2", "busy">(G) != 0) {
      detail::finish<trigger>(
        std::unexpected(Error::bus)); // held low by a device
      return;
    }
    address    = addr;
    pending_tx = tx;
    pending_rx = rx;
    detail::set<"i2c", "cr2">(G, detail::value<"itevten">{1},
                              detail::value<"iterren">{1});
    start(tx.empty() and not rx.empty());
  }

  /// SB: send the address; ADDR: the data follows; then a step of the write or
  /// read.
  static void on_ev_irq() {
    auto const sr1 = detail::get_reg<"i2c", "sr1">(G);
    if ((sr1 & sb) != 0) {
      detail::set_reg<"i2c", "dr">(G, std::uint32_t{address} << 1U |
                                        (reading ? 1U : 0U));
    } else if ((sr1 & addr_f) != 0) {
      addressing = false;
      reading ? begin_read() : begin_write();
    } else if (not addressing) { // else BTF, still set from before a repeated
                                 // START
      reading ? read_step(sr1) : write_step(sr1);
    }
  }

  /// NACK, bus error or lost arbitration: the transfer ends there.
  static void on_er_irq() {
    auto const sr1 = detail::get_reg<"i2c", "sr1">(G);
    detail::set<"i2c", "sr1">(G, detail::value<"af">{0},
                              detail::value<"berr">{0},
                              detail::value<"arlo">{0});
    if ((sr1 & arlo) != 0) { // the bus is the other controller's: no STOP
      finish(std::unexpected(Error::arbitration));
      return;
    }
    stop();
    finish(std::unexpected((sr1 & af) != 0 ? Error::nack : Error::bus));
  }

  /// The event interrupt's flow. Unlogged: a named flow logs start, steps and
  /// end on every run.
  struct ev_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_ev"},
                  flow::log_policies::none> {};

  /// The error interrupt's flow.
  struct er_flow :
    flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_er"},
                  flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// The event interrupt, for hal::interrupts.
  using ev_irq = interrupt::irq<name + stdx::ct_string{"_ev"},
                                device_irq<name + stdx::ct_string{"_ev"}>,
                                irq_priority,
                                interrupt::no_field_t,
                                interrupt::policies<>,
                                ev_flow>;
  /// The error interrupt, for hal::interrupts.
  using er_irq = interrupt::irq<name + stdx::ct_string{"_er"},
                                device_irq<name + stdx::ct_string{"_er"}>,
                                irq_priority,
                                interrupt::no_field_t,
                                interrupt::policies<>,
                                er_flow>;

  /// ev_flow's step.
  static constexpr auto on_ev =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_ev_step"}>(
      [] {
        on_ev_irq_of<i2c_v1>();
      });
  /// er_flow's step.
  static constexpr auto on_er =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_er_step"}>(
      [] {
        on_er_irq_of<i2c_v1>();
      });

  /// Its cib configuration: the flows and their steps.
  constexpr static auto config = cib::config(cib::exports<ev_flow, er_flow>,
                                             cib::extend<ev_flow>(*on_ev),
                                             cib::extend<er_flow>(*on_er));

private:
  static inline std::uint8_t               address{};
  static inline std::span<std::byte const> pending_tx{};
  static inline std::span<std::byte>       pending_rx{};
  static inline bool                       reading{};
  static inline bool addressing{}; ///< START asked for, ADDR not seen yet.

  static void stop() {
    detail::set<"i2c", "cr1">(G, detail::value<"stop">{1});
  }

  /// TXE and RXNE as events, besides BTF.
  static void buffer_irq(bool on) {
    detail::set<"i2c", "cr2">(G, detail::value<"itbufen">{on ? 1U : 0U});
  }

  static void start(bool read) {
    reading    = read;
    addressing = true;
    if (read) {
      auto const n = pending_rx.size();
      detail::set<"i2c", "cr1">(G, detail::value<"ack">{n > 2 ? 1U : 0U},
                                detail::value<"pos">{n == 2 ? 1U : 0U});
    }
    detail::set<"i2c", "cr1">(G, detail::value<"start">{1});
  }

  /// Interrupts off; completes once the STOP is out.
  static void finish(result<> outcome) {
    detail::set<"i2c", "cr2">(G, detail::value<"itevten">{0},
                              detail::value<"itbufen">{0},
                              detail::value<"iterren">{0});
    // No interrupt says the STOP is out, and the next START must not come
    // before it: at most a byte time.
    static_cast<void>(detail::poll([] -> result<bool> {
      return detail::get<"i2c", "cr1", "stop">(G) == 0;
    }));
    detail::finish<trigger>(outcome);
  }

  /// Reading SR1 (done by the ISR) then SR2 clears ADDR.
  static void clear_addr() {
    static_cast<void>(detail::get_reg<"i2c", "sr2">(G));
  }

  static void begin_write() {
    clear_addr();
    if (pending_tx.empty()) {
      end_write();
    } else {
      buffer_irq(true);
    }
  }

  static void write_step(std::uint32_t sr1) {
    if (not pending_tx.empty()) {
      if ((sr1 & txe) != 0) {
        detail::set_reg<"i2c", "dr">(
          G, std::to_integer<std::uint32_t>(pending_tx.front()));
        pending_tx = pending_tx.subspan(1);
        buffer_irq(
          not pending_tx
                .empty()); // TXE stays set: after the last byte wait for BTF
      }
    } else if ((sr1 & btf) != 0) {
      end_write();
    }
  }

  static void end_write() {
    if (pending_rx.empty()) {
      stop();
      finish({});
    } else {
      start(true);
    }
  }

  static void begin_read() {
    if (pending_rx.size() == 1) {
      // ADDR clear to STOP must not be interrupted, or a second byte is read.
      conc::call_in_critical_section([] {
        clear_addr();
        stop();
      });
      buffer_irq(true);
    } else {
      clear_addr();
      buffer_irq(pending_rx.size() > 3);
    }
  }

  static void take() {
    pending_rx.front() =
      static_cast<std::byte>(detail::get_reg<"i2c", "dr">(G));
    pending_rx = pending_rx.subspan(1);
  }

  static void read_step(std::uint32_t sr1) {
    auto const left = pending_rx.size();
    if (left == 1) { // a one-byte read: the STOP is already asked for
      if ((sr1 & rxne) != 0) {
        take();
        finish({});
      }
    } else if (left > 3) {
      if ((sr1 & rxne) != 0) {
        take();
        buffer_irq(left - 1 > 3);
      }
    } else if ((sr1 & btf) != 0) { // the last three (or two): one byte in DR,
                                   // one in the shift register
      if (left == 3) {
        detail::set<"i2c", "cr1">(G, detail::value<"ack">{0});
        take();
      } else {
        conc::call_in_critical_section([] {
          stop();
          take();
        });
        take();
        detail::set<"i2c", "cr1">(G, detail::value<"pos">{0});
        finish({});
      }
    }
  }
};

/// @}
} // namespace erworks::hal::ip
