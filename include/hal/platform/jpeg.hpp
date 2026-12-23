#pragma once

/// @defgroup jpeg JPEG
/// The JPEG codec (ip::jpeg_v1), decoding:
/// `hal::jpeg<mcu::jpeg>::decode(file, mcus)`, then
/// `hal::jpeg_rgb565(info, mcus, surface)` for pixels.
#include <hal/platform/ip/jpeg_v1.hpp>

namespace erworks::hal {
/// @addtogroup jpeg
/// @{

/// JPEG decoder.
/// @tparam G the instance (`mcu::jpeg`).
template <auto G>
struct jpeg : ip::jpeg_v1<G> {};

using ip::jpeg_info;
using ip::jpeg_rgb565;

/// @}
} // namespace erworks::hal
