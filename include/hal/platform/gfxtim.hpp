#pragma once

/// @defgroup gfxtim GFXTIM
/// Display frame and line counters on GFXTIM (ip::gfxtim_v1):
/// `hal::gfxtim<mcu::gfxtim>::init({})`, then `::wait_frame(t)` before
/// drawing, or `::frames()` to pace an animation.
#include <hal/platform/ip/gfxtim_v1.hpp>

namespace erworks::hal {
/// @addtogroup gfxtim
/// @{

/// GFXTIM.
/// @tparam G the instance (`mcu::gfxtim`).
template <auto G>
struct gfxtim : ip::gfxtim_v1<G> {};

using ip::gfxtim_config;
using ip::gfxtim_edge;

/// @}
} // namespace erworks::hal
