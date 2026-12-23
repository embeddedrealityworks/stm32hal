#pragma once

/// @defgroup opamp Op-amps
/// An op-amp on OPAMPx (ip::opamp_v1: every family with one), a
/// hal::analog_opamp:
///
/// @code
/// using amp = hal::opamp<mcu::opamp, 1, {.mode = hal::OpampMode::pga, .gain = 8}>;
/// amp::init();                    // pins in analog mode, set by the app
/// @endcode
///
/// The instance holds the op-amps: `mcu::opamp`, `mcu::opamp1` on H5,
/// `mcu::syscfg_comp_opamp` on F3.
#include <hal/analog.hpp>
#include <hal/platform/ip/opamp_v1.hpp>

namespace erworks::hal {
/// @addtogroup opamp
/// @{

/// Op-amp N of instance G.
/// @tparam G the instance.
/// @tparam N the op-amp, from 1.
/// @tparam C its settings.
template <auto G, unsigned N, opamp_config C = {}>
struct opamp : ip::opamp_v1<G, N, C> {};

/// @}
} // namespace erworks::hal
