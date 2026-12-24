#pragma once

/// @defgroup sdadc SDADC
/// The F37x sigma-delta ADC (ip::sdadc_v1), a hal::adc_device:
///
/// @code
/// using sd =
///   hal::sdadc<mcu::sdadc1, {.ref = hal::SdadcRef::vddsd, .vref = 3300 * mV}>;
/// if (sd::init()) {
///   auto v = sd{}.read_millivolts(4, 2 * ms);
/// }
/// @endcode
#include <hal/adc.hpp>
#include <hal/platform/ip/sdadc_v1.hpp>

namespace erworks::hal {
/// @addtogroup sdadc
/// @{

/// A sigma-delta ADC.
/// @tparam G the instance (`mcu::sdadc1`, 2 or 3).
/// @tparam C its settings.
template <auto G, sdadc_config C = {}>
struct sdadc : ip::sdadc_v1<G, C> {};

/// @}
} // namespace erworks::hal
