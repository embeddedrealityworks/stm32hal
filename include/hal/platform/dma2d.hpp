#pragma once

/// @defgroup dma2d DMA2D
/// The 2D engine (ip::dma2d_v1), a hal::blitter on RGB565 surfaces:
/// `hal::dma2d<mcu::dma2d>::fill(surface, rect, colour, t)`.
#include <hal/platform/ip/dma2d_v1.hpp>

namespace erworks::hal {
/// @addtogroup dma2d
/// @{

/// DMA2D, RGB565.
/// @tparam G the instance (`mcu::dma2d`).
template <auto G>
struct dma2d : ip::dma2d_v1<G> {};

/// @}
} // namespace erworks::hal
