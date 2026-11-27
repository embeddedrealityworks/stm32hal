#pragma once

// DAC with CR/DHR12Rx (F1 high density, F2, F4, L1): two 12-bit channels,
// output buffer on, no trigger, so the output follows each write one APB
// cycle later.
#include <hal/dac.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <cstdint>

namespace erworks::hal {

struct dac_config {
  millivolts vref     = 3300 * mp_units::si::milli<mp_units::si::volt>; // VREF+
  bool       channel1 = true; // PA4
  bool       channel2 = true; // PA5
};

namespace ip {

template <auto G, dac_config C>
struct dac_v1 : dac_base {
  static constexpr unsigned   channels   = 2;
  static constexpr unsigned   bits       = 12;
  static constexpr millivolts full_scale = C.vref;

  static void init() {
    enable_clock<G>();
    detail::set<"dac", "cr">(G, detail::value<"en1">{C.channel1 ? 1U : 0U},
                             detail::value<"ten1">{0},
                             detail::value<"boff1">{0},
                             detail::value<"en2">{C.channel2 ? 1U : 0U},
                             detail::value<"ten2">{0},
                             detail::value<"boff2">{0});
  }

  // Channel 0 is DAC channel 1 (PA4), 1 is channel 2 (PA5).
  static auto write(unsigned channel, std::uint16_t code, milliseconds)
    -> result<> {
    std::uint32_t const v = code & 0xFFFU;
    if (channel == 0) {
      detail::set_reg<"dac", "dhr12r1">(G, v);
    } else {
      detail::set_reg<"dac", "dhr12r2">(G, v);
    }
    return {};
  }
};

} // namespace ip
} // namespace erworks::hal
