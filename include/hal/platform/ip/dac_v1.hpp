#pragma once

/// @file
/// DAC with CR/DHR12Rx (F1 high density, F2, F4, L1): two 12-bit channels,
/// output buffer on, no trigger, so the output follows each write one APB
/// cycle later.
#include <hal/dac.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/rcc.hpp>

#include <cstdint>

namespace erworks::hal {

/// DAC settings.
struct dac_config {
  millivolts vref     = 3300 * mp_units::si::milli<mp_units::si::volt>; ///< VREF+
  bool       channel1 = true;                                           ///< PA4
  bool       channel2 = true;                                           ///< PA5
};

namespace ip {

/// DAC v1: two 12-bit channels, buffered, untriggered; hal::dac_device.
/// @tparam G the instance.
/// @tparam C its configuration.
template <auto G, dac_config C>
struct dac_v1 : dac_base {
  /// U0, WL and smaller parts have channel 1 only.
  static constexpr bool       two_channels = detail::has_reg<"dac", "dhr12r2", G>;
  static constexpr unsigned   channels   = two_channels ? 2 : 1; ///< Outputs.
  static constexpr unsigned   bits       = 12;     ///< Resolution.
  static constexpr millivolts full_scale = C.vref; ///< The voltage of code 2^bits: VREF+.

  /// Clock on, the configured channels enabled with their buffer.
  static void init() {
    enable_clock<G>();
    // EN1 (bit 0), EN2 (bit 16); trigger off, buffer on: BOFFx = 0 on F1-F4/L1,
    // and the reset MCR (MODEx = 0) where the buffer moved there (G4, L4, U5...).
    detail::set_reg<"dac", "cr">(G, (C.channel1 ? 1U : 0U) |
                                      (two_channels and C.channel2 ? 1U << 16U : 0U));
  }

  /// Sets one output (DHR12Rx), in effect one APB cycle later.
  /// @param channel 0 for DAC channel 1 (PA4), 1 for channel 2 (PA5).
  /// @param code 0 to 4095.
  /// @return Error::absent for channel 1 on a one-channel DAC.
  static auto write(unsigned channel, std::uint16_t code, milliseconds)
    -> result<> {
    std::uint32_t const v = code & 0xFFFU;
    if (channel == 0) {
      detail::set_reg<"dac", "dhr12r1">(G, v);
    } else if constexpr (two_channels) {
      detail::set_reg<"dac", "dhr12r2">(G, v);
    } else {
      return std::unexpected(Error::absent);
    }
    return {};
  }
};

} // namespace ip
} // namespace erworks::hal
