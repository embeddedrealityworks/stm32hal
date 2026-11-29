#pragma once

/// @file
/// I2C with TIMINGR/ISR/CR2.NBYTES (F0, F3, F7, L4, G4...), polled
/// controller, timeouts on hal::clock. The hardware runs the bytes: CR2 holds
/// the address, count and direction, START begins, AUTOEND sends the STOP.
/// A write then read is a write without AUTOEND, then a repeated START.
/// shortcut: blocking only (no async_write); add the interrupt state machine
/// like i2c_v1's when a driver needs it.
#include <hal/i2c.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>
#include <hal/platform/time.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal::ip {

/// I2C v2 (F0, F3, F7, L4, G4...): polled hal::i2c_bus; the hardware runs
/// the bytes. Needs the I2C clock on HSI (8 MHz).
/// @tparam G the instance.
/// @tparam C bus speed: 100 or 400 kHz.
template <auto G, i2c_config C>
struct i2c_v2 : i2c_base {
  /// SCL target, Hz.
  static constexpr std::uint32_t speed = hz<C.speed>;

  // shortcut: the F0/F3 reset kernel clock, HSI 8 MHz (RCC CFGR3.I2CxSW = 0),
  // and the reference manual's TIMINGR values for it; other families clock
  // I2C from PCLK or CCIPR: compute TIMINGR when one is used.
  static_assert(detail::has_field<"rcc", "cfgr3", "i2c1sw", mcu::rcc>,
                "hal: I2C v2 timing only for F0/F3 (HSI 8 MHz kernel clock)");
  static_assert(speed == 100'000 or speed == 400'000,
                "hal: I2C v2 runs at 100 or 400 kHz");
  /// TIMINGR from RM0316 table 148 (fI2CCLK = 8 MHz): PRESC, SCLDEL, SDADEL, SCLH, SCLL.
  static constexpr std::uint32_t timingr =
    speed == 400'000 ? 0x0031'0309U : 0x1042'0F13U;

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
    detail::set_reg<"i2c", "timingr">(G, timingr);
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

private:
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

} // namespace erworks::hal::ip
