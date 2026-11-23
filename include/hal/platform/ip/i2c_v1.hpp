#pragma once

// I2C with SR1/SR2/CCR (F1, F2, F4, L1), polled. Sequences from RM0008 and
// RM0090 "master receiver": 1, 2 and N byte reads differ.
#include <hal/i2c.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/sender.hpp>

#include <conc/concurrency.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {

template <auto G, i2c_config C>
struct i2c_v1 : blocking {
  static constexpr std::uint32_t clk   = bus_hz<G>;
  static constexpr std::uint32_t speed = hz<C.speed>;
  static constexpr std::uint32_t mhz   = clk / 100'0000;
  static_assert(mhz >= 2 and mhz <= 50, "hal: I2C needs a 2 to 50 MHz APB");
  static_assert(speed > 0 and speed <= 40'0000, "hal: I2C speed over 400 kHz");

  static constexpr bool          fast = speed > 10'0000;
  // Rounded up, so SCL never runs above the asked speed. Fast mode uses
  // duty 2:1 (Tlow/Thigh), which needs no particular APB frequency.
  static constexpr std::uint32_t ccr =
    fast ? std::max<std::uint32_t>(1, (clk + 3 * speed - 1) / (3 * speed))
         : std::max<std::uint32_t>(4, (clk + 2 * speed - 1) / (2 * speed));
  static_assert(ccr <= 0xFFF, "hal: I2C speed too low for this APB clock");
  // Maximum rise time, 1000 ns standard and 300 ns fast, in APB cycles + 1.
  static constexpr std::uint32_t trise = fast ? mhz * 300 / 1000 + 1 : mhz + 1;

  // SR1
  static constexpr std::uint32_t sb = 1U << 0U, addr_f = 1U << 1U,
                                 btf = 1U << 2U, rxne = 1U << 6U,
                                 txe = 1U << 7U, berr = 1U << 8U,
                                 arlo = 1U << 9U, af = 1U << 10U;

  void init() const {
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

  [[nodiscard]] auto write(std::uint8_t                  addr,
                           std::span<std::uint8_t const> tx) const {
    return lift([=] {
      return transfer_(addr, tx, {});
    });
  }

  [[nodiscard]] auto read(std::uint8_t addr, std::span<std::uint8_t> rx) const {
    return lift([=] {
      return transfer_(addr, {}, rx, true);
    });
  }

  // tx, then a repeated start and rx: a register read.
  [[nodiscard]] auto write_read(std::uint8_t                  addr,
                                std::span<std::uint8_t const> tx,
                                std::span<std::uint8_t>       rx) const {
    return lift([=] {
      return transfer_(addr, tx, rx);
    });
  }

private:
  static void stop() {
    detail::set<"i2c", "cr1">(G, detail::value<"stop">{1});
  }

  static auto dr() -> std::uint8_t {
    return static_cast<std::uint8_t>(detail::get_reg<"i2c", "dr">(G));
  }

  // Waits for an SR1 flag. A bus error, lost arbitration or NACK ends the
  // transfer: the flag is cleared and, unless arbitration was lost, a STOP
  // releases the bus.
  static auto wait(std::uint32_t flag) -> result<> {
    return detail::poll([flag] -> result<bool> {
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
      return (sr1 & flag) != 0;
    });
  }

  static auto timed_out(result<> r) -> result<> {
    if (!r and r.error() == Error::timeout) {
      stop();
    }
    return r;
  }

  // START and the address byte; ADDR is left set, for the caller to clear.
  static auto address(std::uint8_t addr, bool rd) -> result<> {
    detail::set<"i2c", "cr1">(G, detail::value<"start">{1});
    if (auto r = wait(sb); !r) {
      return r;
    }
    detail::set_reg<"i2c", "dr">(G,
                                 (std::uint32_t{addr} << 1U) | (rd ? 1U : 0U));
    return wait(addr_f);
  }

  // Reading SR1 (done in wait) then SR2 clears ADDR.
  static void clear_addr() {
    static_cast<void>(detail::get_reg<"i2c", "sr2">(G));
  }

  static auto send(std::uint8_t                  addr,
                   std::span<std::uint8_t const> tx,
                   bool                          last) -> result<> {
    if (auto r = address(addr, false); !r) {
      return r;
    }
    clear_addr();
    for (auto const b : tx) {
      if (auto r = wait(txe); !r) {
        return r;
      }
      detail::set_reg<"i2c", "dr">(G, b);
    }
    if (!tx.empty()) {
      if (auto r = wait(btf); !r) {
        return r;
      }
    }
    if (last) {
      stop();
    }
    return {};
  }

  static auto receive(std::uint8_t addr, std::span<std::uint8_t> rx)
    -> result<> {
    auto const n = rx.size();
    detail::set<"i2c", "cr1">(G, detail::value<"ack">{n > 2 ? 1U : 0U},
                              detail::value<"pos">{n == 2 ? 1U : 0U});
    if (auto r = address(addr, true); !r) {
      return r;
    }
    if (n == 1) {
      // ADDR clear to STOP must not be interrupted, or a second byte is read.
      conc::call_in_critical_section([] {
        clear_addr();
        stop();
      });
      if (auto r = wait(rxne); !r) {
        return r;
      }
      rx[0] = dr();
      return {};
    }
    if (n == 2) {
      clear_addr();
      if (auto r = wait(btf); !r) {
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
      if (auto r = wait(rxne); !r) {
        return r;
      }
      rx[i] = dr();
    }
    // Three left: byte N-2 in DR, N-1 in the shift register.
    if (auto r = wait(btf); !r) {
      return r;
    }
    detail::set<"i2c", "cr1">(G, detail::value<"ack">{0});
    rx[i] = dr();
    if (auto r = wait(btf); !r) {
      return r;
    }
    conc::call_in_critical_section([&] {
      stop();
      rx[i + 1] = dr();
    });
    rx[i + 2] = dr();
    return {};
  }

  static auto transfer_(std::uint8_t                  addr,
                        std::span<std::uint8_t const> tx,
                        std::span<std::uint8_t>       rx,
                        bool rx_only = false) -> result<> {
    if (auto r = detail::poll([] -> result<bool> {
          return detail::get<"i2c", "sr2", "busy">(G) == 0;
        });
        !r) {
      return std::unexpected(Error::bus); // held low by a device
    }
    if (!rx_only or rx.empty()) {
      if (auto r = timed_out(send(addr, tx, rx.empty())); !r or rx.empty()) {
        return r;
      }
    }
    return timed_out(receive(addr, rx));
  }
};

} // namespace erworks::hal::ip
