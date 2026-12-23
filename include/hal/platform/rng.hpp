#pragma once

/// @defgroup rng RNG
/// The random number generator (ip::rng_v1), a hal::random_source:
///
/// @code
/// using rng = hal::rng<mcu::rng>;
/// rng::init();                                   // after the 48 MHz clock is up
/// if (auto r = rng::next(1 * ms)) { use(*r); }
/// @endcode
#include <hal/platform/ip/rng_v1.hpp>
#include <hal/rng.hpp>

namespace erworks::hal {
/// @addtogroup rng
/// @{

/// The random number generator.
/// @tparam G the instance (`mcu::rng`).
template <auto G>
struct rng : ip::rng_v1<G> {};

/// @}
} // namespace erworks::hal
