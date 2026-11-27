#pragma once

// stm32 implementation of <hal/i2c.hpp>, picked by the registers the
// instance has. The application sets the pins (alternate(), open drain) and
// calls init() in its RuntimeInit step.
#include <hal/i2c.hpp>
#include <hal/platform/ip/i2c_v1.hpp>
#include <hal/platform/ip/i2c_v2.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, i2c_config C>
  auto select_i2c() {
    if constexpr (has_reg<"i2c", "sr1", G>) {
      return ip::i2c_v1<G, C>{};
    } else if constexpr (has_reg<"i2c", "timingr", G>) {
      return ip::i2c_v2<G, C>{};
    } else {
      static_assert(group<G>, "hal: I2C not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: I2C IP not implemented yet");
    }
  }
} // namespace detail

template <auto G, i2c_config C = i2c_config{}>
struct i2c : decltype(detail::select_i2c<G, C>()) {};

} // namespace erworks::hal
