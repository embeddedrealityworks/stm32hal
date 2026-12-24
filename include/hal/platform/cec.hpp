#pragma once

/// @defgroup cec CEC
/// HDMI-CEC, a hal::cec_bus: ip::cec_v1 (F0, F3, F4x6, F7, G0, H5, H7) or
/// ip::cec_f1 (F100).
///
/// @code
/// using cec = hal::cec<mcu::cec>;
/// cec::init(4);                                     // playback device 1
/// std::array const on{std::byte{0x04}};             // Image View On
/// cec::send(0, on, 100 * ms);                       // to the TV
/// @endcode
#include <hal/platform/ip/cec_f1.hpp>
#include <hal/platform/ip/cec_v1.hpp>

#include <type_traits>

namespace erworks::hal {
/// @addtogroup cec
/// @{

/// The CEC IP for G.
template <auto G>
using select_cec = std::
  conditional_t<detail::has_reg<"cec", "csr", G>, ip::cec_f1<G>, ip::cec_v1<G>>;

/// HDMI-CEC.
/// @tparam G the instance (`mcu::cec`, F4/G0 `mcu::hdmi_cec`).
template <auto G>
struct cec : select_cec<G> {};

/// @}
} // namespace erworks::hal
