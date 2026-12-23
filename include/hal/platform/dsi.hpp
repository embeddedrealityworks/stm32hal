#pragma once

/// @defgroup dsi DSI
/// The DSI host (ip::dsi_v1) streaming the LTDC to a panel in video burst
/// mode: `hal::dsi<mcu::dsi, timing>::init(config)`, then the panel's own
/// commands with `::write(dcs, params)`.
#include <hal/platform/ip/dsi_v1.hpp>

namespace erworks::hal {
/// @addtogroup dsi
/// @{

/// DSI host.
/// @tparam G the instance (`mcu::dsi`, F4's `mcu::dsihost`).
/// @tparam T the panel timing, the LTDC's.
template <auto G, ip::ltdc_timing T>
struct dsi : ip::dsi_v1<G, T> {};

using ip::dsi_config;

/// @}
} // namespace erworks::hal
