#pragma once

/// @defgroup dac DAC
/// stm32 implementation of <hal/dac.hpp>, picked by the registers the
/// instance has. The application sets the pins (analog()) and calls init().
#include <hal/dac.hpp>
#include <hal/platform/ip/dac_v1.hpp>
#include <hal/platform/ip/dac_v2.hpp>

namespace erworks::hal {
/// @addtogroup dac
/// @{

namespace detail {
  template <auto G, dac_config C>
  auto select_dac() {
    if constexpr (has_reg<"dac", "dhr12r1", G>) {
      return ip::dac_v1<G, C>{};
    } else if constexpr (has_reg<"dac", "dhr", G> and
                         has_reg<"dac", "dor", G>) { // WL3x
      return ip::dac_v2<G, C>{};
    } else {
      static_assert(group<G>, "hal: DAC not on this part");
      static_assert(!group<G>, "hal: DAC IP not implemented yet");
    }
  }
} // namespace detail

/// A DAC: ip::dac_v1 (two 12-bit channels) or ip::dac_v2 (one 6-bit, WL3x).
/// @tparam G the instance (`mcu::dac`).
/// @tparam C reference voltage and channels.
template <auto G, dac_config C = dac_config{}>
struct dac : decltype(detail::select_dac<G, C>()) {};

/// @}
} // namespace erworks::hal
