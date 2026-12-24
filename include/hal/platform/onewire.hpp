#pragma once

/// @defgroup onewire 1-Wire
/// A hal::onewire_bus on a USART in half-duplex (Maxim AN214): the reset is
/// 0xF0 at 9600 baud, which a presence pulse changes; each bit is one byte at
/// 115200 baud, 0xFF for a 1 and 0x00 for a 0, and a device answering 0
/// pulls the 0xFF low. The TX pin alone: alternate function, open-drain,
/// with a 4.7 kOhm pull-up to VDD. Polled: leave the USART's irq out of
/// hal::interrupts.
///
/// @code
/// using ow = hal::onewire<mcu::usart1>;
/// ow::init();                                    // in RuntimeInit
/// using probe = hal::device::ds18b20<ow, hal::clock>;
/// @endcode
#include <hal/onewire.hpp>
#include <hal/platform/time.hpp>
#include <hal/platform/usart.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup onewire
/// @{

/// 1-Wire on USART G.
/// @tparam G the instance (`mcu::usart1`...).
template <auto G>
struct onewire : onewire_base {
  /// The USART, half-duplex at the bit rate.
  using port =
    usart<G, {.baud = 115'200 * mp_units::si::hertz}, serial_mode::half_duplex>;
  /// BRR values for the bits and the reset.
  static constexpr std::uint32_t fast = port::brr,
                                 slow =
                                   port::low_power
                                     ? static_cast<std::uint32_t>(
                                         (256ULL * port::clk + 4800U) / 9600U)
                                     : (port::clk + 4800U) / 9600U;
  static_assert(slow <= (port::low_power ? 0xFFFFFU : 0xFFFFU),
                "hal: bus clock too fast for 9600 baud");

  /// The USART on.
  static void init() {
    port::init();
  }

  /// Reset and presence.
  /// @return nothing; Error::absent with no presence pulse; Error::timeout.
  static auto reset(milliseconds t) -> result<> {
    port::set_brr(slow);
    auto const r = exchange(0xF0, t);
    port::set_brr(fast);
    if (not r and r.error() == Error::timeout) {
      return std::unexpected(Error::timeout);
    }
    // A framing error is a long presence pulse holding the stop bit low.
    return (r and *r == 0xF0) ? result<>{std::unexpected(Error::absent)}
                              : result<>{};
  }

  /// One time slot writing b.
  static void write_bit(bool b) {
    static_cast<void>(exchange(b ? 0xFF : 0x00, slot_timeout));
  }

  /// One time slot reading; true (the idle line) on a bus error.
  static auto read_bit() -> bool {
    auto const r = exchange(0xFF, slot_timeout);
    return not r or *r == 0xFF;
  }

  // shortcut: bit slots have no caller timeout in onewire_bus; a stuck USART
  // reads as 1s and fails the caller's CRC.
  static constexpr milliseconds slot_timeout =
    2 * mp_units::si::milli<mp_units::si::second>;

private:
  /// Sends b and returns what the line carried meanwhile.
  static auto exchange(std::uint8_t b, milliseconds t) -> result<std::uint8_t> {
    auto const expired = clock{}.deadline(t);
    while (port::try_get().value_or(std::nullopt)) { // a stale byte
    }
    while (not port::try_put(b)) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    while (true) {
      auto const r = port::try_get();
      if (not r) {
        return std::unexpected(r.error());
      }
      if (*r) {
        return **r;
      }
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
  }
};

/// @}
} // namespace erworks::hal
