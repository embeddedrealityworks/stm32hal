#pragma once

/// @defgroup math Math (CORDIC, FMAC)
/// The math accelerators, CORDIC (ip::cordic_v1, a hal::cordic_unit) and
/// FMAC as a FIR filter (ip::fmac_v1, a hal::filter_unit):
///
/// @code
/// using cordic = hal::cordic<mcu::cordic>;
/// cordic::init();
/// auto [s, c] = cordic::sin_cos(0x2000'0000);          // 45 degrees
///
/// using fir = hal::fir<mcu::fmac>;
/// fir::load(taps);
/// fir::run(in, out, 10 * ms);
/// @endcode
#include <hal/math.hpp>
#include <hal/platform/ip/cordic_v1.hpp>
#include <hal/platform/ip/fmac_v1.hpp>

namespace erworks::hal {
/// @addtogroup math
/// @{

/// CORDIC.
/// @tparam G the instance (`mcu::cordic`).
template <auto G>
struct cordic : ip::cordic_v1<G> {};

/// FMAC as a FIR filter.
/// @tparam G the instance (`mcu::fmac`).
template <auto G>
struct fir : ip::fmac_v1<G> {};

/// @}
} // namespace erworks::hal
