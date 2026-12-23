#pragma once

/// @defgroup touch Touch
/// stm32 implementation of <hal/touch.hpp>: one TSC key, its group and the
/// IOs from the datasheet's TSC_Gx_IOy pins:
///
/// @code
/// using key = hal::touch_key<mcu::tsc, 6, 1, 2>;  // F303: PB11 cap, PB12 pad
/// key::init();
/// auto count = key::acquire(50 * ms);            // falls on touch
/// @endcode
#include <hal/platform/ip/tsc_v1.hpp>
#include <hal/touch.hpp>

namespace erworks::hal {
/// @addtogroup touch
/// @{

namespace detail {
  template <auto G, unsigned Group, unsigned SamplingIo, unsigned ChannelIo>
  auto select_touch() {
    if constexpr (has_reg<"tsc", "iogcsr", G>) {
      return ip::tsc_v1<G, Group, SamplingIo, ChannelIo>{};
    } else {
      static_assert(group<G>, "hal: TSC not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: TSC IP not implemented yet");
    }
  }
} // namespace detail

/// One TSC key: ip::tsc_v1.
/// @tparam G the instance (`mcu::tsc`).
/// @tparam Group the TSC group, 1 to 8.
/// @tparam SamplingIo the IO (1 to 4) with the sampling capacitor.
/// @tparam ChannelIo the IO (1 to 4) with the electrode.
template <auto G, unsigned Group, unsigned SamplingIo, unsigned ChannelIo>
struct touch_key : decltype(detail::select_touch<G, Group, SamplingIo, ChannelIo>()) {};

/// @}
} // namespace erworks::hal
