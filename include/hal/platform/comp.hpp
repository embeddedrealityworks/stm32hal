#pragma once

/// @defgroup comp Comparators
/// A comparator on COMPx (ip::comp_v1: every family with one), a
/// hal::analog_comparator:
///
/// @code
/// using cmp = hal::comparator<mcu::comp, 1, {.plus = 0, .minus = 3}>;
/// cmp::init();                    // inputs are pins in analog mode, set by the app
/// if (cmp::output()) { ... }
/// @endcode
///
/// The instance holds the comparators: `mcu::comp`, `mcu::comp1` on H7,
/// `mcu::syscfg_comp_opamp` on F3, `mcu::syscfg_comp` on F0 and L0.
#include <hal/analog.hpp>
#include <hal/platform/ip/comp_v1.hpp>

namespace erworks::hal {
/// @addtogroup comp
/// @{

/// Comparator N of instance G.
/// @tparam G the instance.
/// @tparam N the comparator, from 1.
/// @tparam C its settings.
template <auto G, unsigned N, comparator_config C = {}>
struct comparator : ip::comp_v1<G, N, C> {};

/// @}
} // namespace erworks::hal
