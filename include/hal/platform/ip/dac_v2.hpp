#pragma once

/// @defgroup dac_v2 dac_v2
/// @ingroup ip
/// DAC with CR/DHR, one 6-bit channel (WL3x): buffer on, no trigger, so the
/// output follows each write a clock later (DHR to DOR).
#include <hal/platform/ip/dac_v1.hpp> // dac_config

namespace erworks::hal::ip {
/// @addtogroup dac_v2
/// @{

/// DAC v2: one 6-bit channel, buffered, untriggered; hal::dac_device.
/// @tparam G the instance.
/// @tparam C its configuration (channel2 is ignored).
template <auto G, dac_config C>
struct dac_v2 : dac_base {
  static constexpr unsigned   channels   = 1;      ///< Outputs.
  static constexpr unsigned   bits       = 6;      ///< Resolution.
  static constexpr millivolts full_scale = C.vref; ///< The voltage of code 2^bits.

  /// Clock on; the channel enabled with its buffer (CR: EN 0, BON 1, TEN 2).
  static void init() {
    enable_clock<G>();
    detail::set_reg<"dac", "cr">(G, (C.channel1 ? 1U : 0U) | 1U << 1);
  }

  /// Sets the output.
  /// @param channel 0.
  /// @param code 0 to 63.
  /// @return a sender that always succeeds.
  static auto write(unsigned channel, std::uint16_t code) -> async::sender auto {
    return result_of([channel, code]() -> result<> {
      static_cast<void>(channel);
      detail::set_reg<"dac", "dhr">(G, code & 0x3FU);
      return {};
    });
  }
};

/// @}
} // namespace erworks::hal::ip
