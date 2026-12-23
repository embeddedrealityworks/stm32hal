#pragma once

/// @defgroup crs CRS
/// HSI48 trimmed on the USB start of frame (ip::crs_v1), for crystal-less USB:
///
/// @code
/// hal::crs<mcu::crs>::init();     // HSI48 on (clock tree), USB connected
/// @endcode
#include <hal/platform/ip/crs_v1.hpp>

namespace erworks::hal {
/// @addtogroup crs
/// @{

/// The clock recovery system.
/// @tparam G the instance (`mcu::crs`).
template <auto G>
struct crs : ip::crs_v1<G> {};

/// @}
} // namespace erworks::hal
