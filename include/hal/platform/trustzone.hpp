#pragma once

/// @defgroup trustzone TrustZone
/// TrustZone peripheral attributes on GTZC TZSC (ip::gtzc_v1):
/// `hal::tzsc<mcu::gtzc1_tzsc>::secure<"usart2">(true)`,
/// `::privileged<"usart2">(true)`.
#include <hal/platform/ip/gtzc_v1.hpp>

namespace erworks::hal {
/// @addtogroup trustzone
/// @{

/// TZSC peripheral attributes.
/// @tparam G the instance (`mcu::gtzc1_tzsc`, U5's `mcu::gtzc2_tzsc`).
template <auto G>
struct tzsc : ip::gtzc_v1<G> {};

/// @}
} // namespace erworks::hal
