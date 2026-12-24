#pragma once

/// @defgroup cache Cache
/// Caches (ip::cache_v1), each a hal::cache:
///
/// @code
/// // flash prefetch and caches (F2/F4/F7/G4/L4...)
/// hal::art<mcu::flash>::enable();
/// hal::icache<mcu::icache>::enable(); // H5, L5, U5...
/// // before DMA reads what the CPU wrote
/// hal::dcache<mcu::dcache1>::flush();
/// @endcode
#include <hal/platform/ip/cache_v1.hpp>
#include <hal/system.hpp>

namespace erworks::hal {
/// @addtogroup cache
/// @{

/// The instruction cache (ICACHE).
/// @tparam G the instance (`mcu::icache`).
template <auto G>
struct icache : ip::icache_v1<G> {};

/// The data cache (DCACHE).
/// @tparam G the instance (`mcu::dcache`, `dcache1`, `dcache2`).
template <auto G>
struct dcache : ip::dcache_v1<G> {};

/// The flash accelerator.
/// @tparam G `mcu::flash`, or `mcu::art` on H7 dual core.
template <auto G>
struct art : ip::art_v1<G> {};

/// @}
} // namespace erworks::hal
