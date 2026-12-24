#pragma once

/// @file
/// Output slew rate, for both GPIO IPs.
#include <cstdint>

namespace erworks::hal {

/// @ingroup gpio
/// Output slew rate.
enum class Speed : std::uint8_t { low, medium, high };

} // namespace erworks::hal
