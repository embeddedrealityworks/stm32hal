#pragma once

/// @defgroup i3c I3C
/// An I3C controller (ip::i3c_v1: H5, U3, N6), a hal::i3c_bus:
///
/// @code
/// using bus = hal::i3c<mcu::i3c1>;
/// bus::init();
/// auto const n = bus::assign(10 * ms);              // ENTDAA
/// bus::transfer(bus::own + 1, tx, rx, 10 * ms);     // the first target found
/// @endcode
#include <hal/platform/ip/i3c_v1.hpp>

namespace erworks::hal {
/// @addtogroup i3c
/// @{

/// An I3C controller.
/// @tparam G the instance (`mcu::i3c1`, H5 `mcu::i3c`).
template <auto G>
struct i3c : ip::i3c_v1<G> {};

/// @}
} // namespace erworks::hal
