#pragma once

/// @defgroup mdios MDIO slave
/// An MDIO target on MDIOS (ip::mdios_v1: F7, H7, N6), a hal::mdio_target:
///
/// @code
/// using mdio = hal::mdios<mcu::mdios>;
/// mdio::init(3);                                    // answers at port 3
/// mdio::set(1, 0x7809);                             // what the master reads at 1
/// if (mdio::written() & 1U << 0) { auto const v = mdio::get(0); }
/// @endcode
#include <hal/ethernet.hpp>
#include <hal/platform/ip/mdios_v1.hpp>

namespace erworks::hal {
/// @addtogroup mdios
/// @{

/// An MDIO target.
/// @tparam G the instance (`mcu::mdios`).
template <auto G>
struct mdios : ip::mdios_v1<G> {};

/// @}
} // namespace erworks::hal
