#pragma once

/// @defgroup i2c I2C
/// stm32 implementation of <hal/i2c.hpp>, picked by the registers the
/// instance has. The application sets the pins (alternate(), open drain),
/// calls init() in its RuntimeInit step, and lists the bus as a cib component
/// with its ev_irq and er_irq in hal::interrupts.
/// @code
/// constexpr hal::i2c_controller<mcu::i2c1, {.max_speed = 400 * kHz}> bus{};
/// auto id =
///   bus.read_register(0x68, std::byte{0x75}) | async::then([](std::byte b) {
///     ...
///   });
/// @endcode
#include <hal/i2c.hpp>
#include <hal/platform/ip/i2c_target.hpp>
#include <hal/platform/ip/i2c_v1.hpp>
#include <hal/platform/ip/i2c_v2.hpp>

namespace erworks::hal {
/// @addtogroup i2c
/// @{

namespace detail {
  template <auto G, i2c_config C>
  auto select_i2c() {
    if constexpr (has_reg<"i2c", "sr1", G>) {
      return ip::i2c_v1<G, C>{};
    } else if constexpr ((has_reg<"i2c", "timingr", G> or
                          has_reg<"i2c", "timing", G>) ) {
      return ip::i2c_v2<G, C>{};
    } else {
      static_assert(group<G>, "hal: I2C not on this part");
      static_assert(!group<G>, "hal: I2C IP not implemented yet");
    }
  }
} // namespace detail

/// An I2C controller: ip::i2c_v1 (F1/F2/F4) or ip::i2c_v2 (F0/F3...).
/// @tparam G the instance (`mcu::i2c1`...).
/// @tparam C the fastest bus speed allowed.
template <auto G, i2c_config C = i2c_config{}>
struct i2c_controller : decltype(detail::select_i2c<G, C>()) {};

namespace detail {
  template <auto G, std::uint8_t Address, typename Handler, std::size_t N>
  auto select_i2c_target() {
    if constexpr (has_reg<"i2c", "sr1", G>) {
      return ip::i2c_target_v1<G, Address, Handler, N>{};
    } else if constexpr ((has_reg<"i2c", "timingr", G> or
                          has_reg<"i2c", "timing", G>) ) {
      return ip::i2c_target_v2<G, Address, Handler, N>{};
    } else {
      static_assert(group<G>, "hal: I2C not on this part");
      static_assert(!group<G>, "hal: I2C IP not implemented yet");
    }
  }
} // namespace detail

/// The MCU as an I2C target at Address: ip::i2c_target_v1 or _v2. Pins as
/// for the controller (open-drain alternate function).
/// @tparam G the instance.
/// @tparam Address 7-bit own address.
/// @tparam Handler a hal::i2c_target_handler.
/// @tparam N the longest write kept.
template <auto               G,
          std::uint8_t       Address,
          i2c_target_handler Handler,
          std::size_t        N = 32>
struct i2c_target :
  decltype(detail::select_i2c_target<G, Address, Handler, N>()) {};

/// @}
} // namespace erworks::hal
