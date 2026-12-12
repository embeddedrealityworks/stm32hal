#pragma once

/// @file
/// The LCD-TFT controller (ip::ltdc_v1), a hal::framebuffer_display:
/// `hal::ltdc<mcu::ltdc, panel_timing>`.
#include <hal/platform/ip/ltdc_v1.hpp>

namespace erworks::hal {

using ip::ltdc_timing;

/// LTDC, one RGB565 layer.
/// @tparam G the instance (`mcu::ltdc`).
/// @tparam T the panel timing.
template <auto G, ltdc_timing T>
struct ltdc : ip::ltdc_v1<G, T> {};

} // namespace erworks::hal
