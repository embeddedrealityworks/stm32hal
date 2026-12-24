#pragma once

/// @defgroup dts DTS
/// The digital temperature sensor (ip::dts_v1), a hal::temperature_sensor:
///
/// @code
/// using dts = hal::dts<mcu::dts>;
/// dts::init() | async::seq(dts::temperature()) |
///   async::then([](hal::millicelsius t) {
///     use(t);
///   }) |
///   async::start_detached();
/// @endcode
#include <hal/platform/ip/dts_v1.hpp>

namespace erworks::hal {
/// @addtogroup dts
/// @{

/// The digital temperature sensor.
/// @tparam G the instance (`mcu::dts`).
template <auto G>
struct dts : ip::dts_v1<G> {};

/// @}
} // namespace erworks::hal
