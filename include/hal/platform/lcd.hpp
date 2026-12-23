#pragma once

/// @defgroup lcd LCD
/// Segment LCD glass (ip::lcd_v1), a hal::segment_display:
///
/// @code
/// using glass = hal::lcd<mcu::lcd, {.coms = 4, .bias = 3}>;
/// glass::init(10 * ms);        // the RTC clock (LSE) already running
/// glass::set(0, 0b1011);       // COM0: SEG0, SEG1, SEG3
/// glass::update(20 * ms);      // shown from the next frame
/// @endcode
#include <hal/platform/ip/lcd_v1.hpp>

namespace erworks::hal {
/// @addtogroup lcd
/// @{

/// The segment LCD controller.
/// @tparam G the instance (`mcu::lcd`).
/// @tparam C the glass.
template <auto G, lcd_config C = lcd_config{}>
struct lcd : ip::lcd_v1<G, C> {};

/// @}
} // namespace erworks::hal
