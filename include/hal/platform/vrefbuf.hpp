#pragma once

/// @defgroup vrefbuf VREFBUF
/// The voltage reference buffer (ip::vrefbuf_v1), a hal::voltage_reference:
///
/// @code
/// using vref = hal::vrefbuf<mcu::vrefbuf, {.scale = 1}>; // VRS 1: see the reference manual
/// if (not vref::init()) { ... }                          // VREF+ never ready
/// @endcode
#include <hal/analog.hpp>
#include <hal/platform/ip/vrefbuf_v1.hpp>

namespace erworks::hal {
/// @addtogroup vrefbuf
/// @{

/// The voltage reference buffer.
/// @tparam G the instance (`mcu::vrefbuf`, `mcu::syscfg_vrefbuf` on WB).
/// @tparam C its settings.
template <auto G, vref_config C = {}>
struct vrefbuf : ip::vrefbuf_v1<G, C> {};

/// @}
} // namespace erworks::hal
