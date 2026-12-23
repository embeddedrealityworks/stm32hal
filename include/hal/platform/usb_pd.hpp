#pragma once

/// @defgroup usb_pd USB PD
/// A USB PD sink on a UCPD port (ip::ucpd_v1: G0, G4, L5, U5, H5, H7R/S, N6),
/// a hal::pd_sink:
///
/// @code
/// using pd = hal::usb_pd<mcu::ucpd1>;
/// pd::init();
/// if (pd::offer() != hal::type_c_current::none) {
///   pd::request(9000 * mV, 2000, 500 * ms);         // 9 V, 2 A
/// }
/// @endcode
#include <hal/platform/ip/ucpd_v1.hpp>

namespace erworks::hal {
/// @addtogroup usb_pd
/// @{

/// A USB PD sink.
/// @tparam G the instance (`mcu::ucpd1`, H7R/S `mcu::ucpd`).
/// @tparam KernelHz the UCPD kernel clock, HSI16 by default.
template <auto G, std::uint32_t KernelHz = 16'000'000>
struct usb_pd : ip::ucpd_v1<G, KernelHz> {};

/// @}
} // namespace erworks::hal
