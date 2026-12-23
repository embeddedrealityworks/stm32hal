#pragma once

/// @defgroup tamp Tamper
/// TAMP's backup registers (ip::tamp_v1), hal::backup_registers:
///
/// @code
/// using bkp = hal::tamp<mcu::tamp>;
/// bkp::init();                    // PWR DBP, TAMP clock
/// bkp::write(0, 0xC0FFEE);        // kept on VBAT
/// @endcode
#include <hal/platform/ip/tamp_v1.hpp>
#include <hal/power.hpp>

namespace erworks::hal {
/// @addtogroup tamp
/// @{

/// TAMP's backup registers.
/// @tparam G the instance (`mcu::tamp`).
template <auto G>
struct tamp : ip::tamp_v1<G> {};

/// @}
} // namespace erworks::hal
