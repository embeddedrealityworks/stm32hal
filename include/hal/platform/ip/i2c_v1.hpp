#pragma once

/// @defgroup i2c_v1 i2c_v1
/// @ingroup ip
/// I2C with SR1/SR2/CCR (F1, F2, F4, L1), polled controller, timeouts on
/// hal::clock. Sequences from RM0008 and RM0090 "master receiver": 1, 2 and
/// N byte reads differ. async_write runs on the event and error interrupts:
/// list the bus as a cib component and its ev_irq and er_irq in
/// hal::interrupts.
#include <hal/i2c.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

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

/// I2C v1 (F1, F2, F4, L1): polled hal::i2c_bus, plus async_write on the
/// event and error interrupts (a cib component: list it and its ev_irq and
/// er_irq in hal::interrupts).
/// @tparam G the instance.
/// @tparam C bus speed.
template <auto G, i2c_config C>
struct i2c_v1 : i2c_base {
  static constexpr std::uint32_t clk   = bus_hz<G>;      ///< APB1 clock.
  static constexpr std::uint32_t speed = hz<C.speed>;    ///< SCL target, Hz.
  static constexpr std::uint32_t mhz   = clk / 100'0000; ///< CR2.FREQ: APB1 in MHz.
  static_assert(mhz >= 2 and mhz <= 50, "hal: I2C needs a 2 to 50 MHz APB");
  static_assert(speed > 0 and speed <= 40'0000, "hal: I2C speed over 400 kHz");

  static constexpr bool          fast = speed > 10'0000; ///< Fast mode (over 100 kHz).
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

  /// hal::i2c_bus: writes tx, then reads rx after a repeated start (either may
  /// be empty; both empty probes the address).
  /// @param addr 7-bit device address.
  /// @param tx bytes written first.
  /// @param rx bytes read after.
  /// @param timeout for the whole transfer.
  /// @return nothing, or Error::nack, Error::bus, Error::arbitration, Error::timeout.
  static auto transfer(std::uint8_t addr, std::span<std::uint8_t const> tx,
                       std::span<std::uint8_t> rx, milliseconds timeout)
    -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while (detail::get<"i2c", "sr2", "busy">(G) != 0) {
      if (expired()) {
        return std::unexpected(Error::bus); // held low by a device
      }
    }
    if (not tx.empty() or rx.empty()) {
      if (auto r = timed_out(send(addr, tx, rx.empty(), expired));
          not r or rx.empty()) {
        return r;
      }
    }
    return timed_out(receive(addr, rx, expired));
  }

  /// async_write, interrupt driven (i2c_base): the ISRs below take it from
  /// the START to the STOP.
  static constexpr auto name       = decltype(G)::name; ///< The instance name, e.g. "i2c1".
  /// The async trigger async_write waits on.
  static constexpr auto tx_trigger = name + stdx::ct_string{"_tx"};

  /// Starts an interrupt-driven write (for i2c_base::async_write).
  /// @param addr 7-bit device address.
  /// @param tx the bytes; must outlive the write.
  static void begin_write(std::uint8_t addr, std::span<std::uint8_t const> tx) {
    if (detail::get<"i2c", "sr2", "busy">(G) != 0) {
      i2c_v1{}.complete_write(std::unexpected(Error::bus));
      return;
    }
    async_addr = addr;
    async_tx   = tx;
    irqs(true);
    detail::set<"i2c", "cr1">(G, detail::value<"start">{1});
  }

  /// SB: send the address; ADDR: clear it, the data follows on TXE; TXE with
  /// nothing left: wait for BTF (last byte out), then STOP.
  static void on_ev_irq() {
    auto const sr1 = detail::get_reg<"i2c", "sr1">(G);
    if ((sr1 & sb) != 0) {
      detail::set_reg<"i2c", "dr">(G, std::uint32_t{async_addr} << 1U);
    } else if ((sr1 & addr_f) != 0) {
      clear_addr();
      if (async_tx.empty()) {
        finish({});
      }
    } else if ((sr1 & txe) != 0) {
      if (not async_tx.empty()) {
        detail::set_reg<"i2c", "dr">(G, async_tx.front());
        async_tx = async_tx.subspan(1);
      } else if ((sr1 & btf) != 0) {
        finish({});
      } else {
        // TXE stays set until BTF: only the event interrupt from here on.
        detail::set<"i2c", "cr2">(G, detail::value<"itbufen">{0});
      }
    }
  }

  /// NACK, bus error or lost arbitration: the write ends there.
  static void on_er_irq() {
    auto const sr1 = detail::get_reg<"i2c", "sr1">(G);
    detail::set<"i2c", "sr1">(G, detail::value<"af">{0},
                              detail::value<"berr">{0},
                              detail::value<"arlo">{0});
    if ((sr1 & arlo) != 0) {
      irqs(false); // the bus is the other controller's: no STOP
      i2c_v1{}.complete_write(std::unexpected(Error::arbitration));
      return;
    }
    finish(std::unexpected((sr1 & af) != 0 ? Error::nack : Error::bus));
  }

  /// The event interrupt's flow. Unlogged: a named flow logs start, steps and end on every run.
  struct ev_flow : flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_ev"},
                                 flow::log_policies::none> {};
  /// The error interrupt's flow.
  struct er_flow : flow::service<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_er"},
                                 flow::log_policies::none> {};

  static constexpr std::size_t irq_priority = 8; ///< Mid-range of 0 to 15.

  /// The event interrupt, for hal::interrupts.
  using ev_irq =
    interrupt::irq<name + stdx::ct_string{"_ev"},
                   device_irq<name + stdx::ct_string{"_ev"}>, irq_priority,
                   interrupt::no_field_t, interrupt::policies<>, ev_flow>;
  /// The error interrupt, for hal::interrupts.
  using er_irq =
    interrupt::irq<name + stdx::ct_string{"_er"},
                   device_irq<name + stdx::ct_string{"_er"}>, irq_priority,
                   interrupt::no_field_t, interrupt::policies<>, er_flow>;

  /// ev_flow's step.
  static constexpr auto on_ev = flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_ev_step"}>(
    [] { on_ev_irq_of<i2c_v1>(); });
  /// er_flow's step.
  static constexpr auto on_er = flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_er_step"}>(
    [] { on_er_irq_of<i2c_v1>(); });

  /// Its cib configuration: the flows and their steps.
  constexpr static auto config =
    cib::config(cib::exports<ev_flow, er_flow>, cib::extend<ev_flow>(*on_ev),
                cib::extend<er_flow>(*on_er));

private:
  static inline std::uint8_t                  async_addr{};
  static inline std::span<std::uint8_t const> async_tx{};

  static void irqs(bool on) {
    auto const v = on ? 1U : 0U;
    detail::set<"i2c", "cr2">(G, detail::value<"itevten">{v},
                              detail::value<"itbufen">{v},
                              detail::value<"iterren">{v});
  }

  static void finish(result<> r) {
    stop();
    irqs(false);
    i2c_v1{}.complete_write(r);
  }

  static void stop() {
    detail::set<"i2c", "cr1">(G, detail::value<"stop">{1});
  }

  static auto dr() -> std::uint8_t {
    return static_cast<std::uint8_t>(detail::get_reg<"i2c", "dr">(G));
  }

  /// Waits for an SR1 flag. A bus error, lost arbitration or NACK ends the
  /// transfer: the flag is cleared and, unless arbitration was lost, a STOP
  /// releases the bus.
  static auto wait(std::uint32_t flag, auto const &expired) -> result<> {
    while (true) {
      auto const sr1 = detail::get_reg<"i2c", "sr1">(G);
      if ((sr1 & arlo) != 0) {
        detail::set<"i2c", "sr1">(G, detail::value<"arlo">{0});
        return std::unexpected(Error::arbitration);
      }
      if ((sr1 & (af | berr)) != 0) {
        stop();
        detail::set<"i2c", "sr1">(G, detail::value<"af">{0},
                                  detail::value<"berr">{0});
        return std::unexpected((sr1 & af) != 0 ? Error::nack : Error::bus);
      }
      if ((sr1 & flag) != 0) {
        return {};
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }

  static auto timed_out(result<> r) -> result<> {
    if (!r and r.error() == Error::timeout) {
      stop();
    }
    return r;
  }

  /// START and the address byte; ADDR is left set, for the caller to clear.
  static auto address(std::uint8_t addr, bool rd, auto const &expired)
    -> result<> {
    detail::set<"i2c", "cr1">(G, detail::value<"start">{1});
    if (auto r = wait(sb, expired); !r) {
      return r;
    }
    detail::set_reg<"i2c", "dr">(G,
                                 (std::uint32_t{addr} << 1U) | (rd ? 1U : 0U));
    return wait(addr_f, expired);
  }

  /// Reading SR1 (done in wait) then SR2 clears ADDR.
  static void clear_addr() {
    static_cast<void>(detail::get_reg<"i2c", "sr2">(G));
  }

  static auto send(std::uint8_t addr, std::span<std::uint8_t const> tx,
                   bool last, auto const &expired) -> result<> {
    if (auto r = address(addr, false, expired); !r) {
      return r;
    }
    clear_addr();
    for (auto const b : tx) {
      if (auto r = wait(txe, expired); !r) {
        return r;
      }
      detail::set_reg<"i2c", "dr">(G, b);
    }
    if (!tx.empty()) {
      if (auto r = wait(btf, expired); !r) {
        return r;
      }
    }
    if (last) {
      stop();
    }
    return {};
  }

  static auto receive(std::uint8_t addr, std::span<std::uint8_t> rx,
                      auto const &expired) -> result<> {
    auto const n = rx.size();
    detail::set<"i2c", "cr1">(G, detail::value<"ack">{n > 2 ? 1U : 0U},
                              detail::value<"pos">{n == 2 ? 1U : 0U});
    if (auto r = address(addr, true, expired); !r) {
      return r;
    }
    if (n == 1) {
      // ADDR clear to STOP must not be interrupted, or a second byte is read.
      conc::call_in_critical_section([] {
        clear_addr();
        stop();
      });
      if (auto r = wait(rxne, expired); !r) {
        return r;
      }
      rx[0] = dr();
      return {};
    }
    if (n == 2) {
      clear_addr();
      if (auto r = wait(btf, expired); !r) {
        return r;
      }
      conc::call_in_critical_section([&] {
        stop();
        rx[0] = dr();
      });
      rx[1] = dr();
      detail::set<"i2c", "cr1">(G, detail::value<"pos">{0});
      return {};
    }
    clear_addr();
    std::size_t i = 0;
    for (; i + 3 < n; ++i) {
      if (auto r = wait(rxne, expired); !r) {
        return r;
      }
      rx[i] = dr();
    }
    // Three left: byte N-2 in DR, N-1 in the shift register.
    if (auto r = wait(btf, expired); !r) {
      return r;
    }
    detail::set<"i2c", "cr1">(G, detail::value<"ack">{0});
    rx[i] = dr();
    if (auto r = wait(btf, expired); !r) {
      return r;
    }
    conc::call_in_critical_section([&] {
      stop();
      rx[i + 1] = dr();
    });
    rx[i + 2] = dr();
    return {};
  }
};

/// @}
} // namespace erworks::hal::ip
