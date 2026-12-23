#pragma once

/// @defgroup ram_ecc RAM ECC
/// SRAM error checking (ip::ramcfg_v1, ip::ramecc_v1), each a
/// hal::ecc_monitor:
///
/// @code
/// using sram2 = hal::ramcfg<mcu::ramcfg, 2>;   // H5, U5: ECC; U3, WBA: parity
/// sram2::init();
/// if (sram2::status().uncorrected) { ... }
///
/// using axi = hal::ramecc<mcu::ramecc1, 1>;    // H7: AXI SRAM's monitor
/// axi::init();
/// @endcode
#include <hal/platform/ip/ramcfg_v1.hpp>
#include <hal/system.hpp>

namespace erworks::hal {
/// @addtogroup ram_ecc
/// @{

/// RAMCFG for SRAM N: error checking and erase.
/// @tparam G the instance (`mcu::ramcfg`).
/// @tparam N the SRAM, 1 up.
template <auto G, unsigned N>
struct ramcfg : ip::ramcfg_v1<G, N> {};

/// A RAMECC monitor (H7).
/// @tparam G the domain's block.
/// @tparam N the monitor, 1 up.
template <auto G, unsigned N>
struct ramecc : ip::ramecc_v1<G, N> {};

/// @}
} // namespace erworks::hal
