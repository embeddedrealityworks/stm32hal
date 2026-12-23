#pragma once

/// @defgroup memory Memory
/// stm32 implementation of hal::memory_bank (<hal/memory.hpp>) on FSMC/FMC:
/// ip::fmc_sram_v1 (NOR, PSRAM, SRAM) and ip::fmc_sdram_v1.
#include <hal/memory.hpp>
#include <hal/platform/ip/fmc_v1.hpp>

namespace erworks::hal {
/// @addtogroup memory
/// @{

/// A NOR/PSRAM/SRAM sub-bank (NE1-NE4) on FSMC/FMC.
/// @tparam G the instance (`mcu::fsmc`, `mcu::fmc`).
/// @tparam Bank 1 to 4.
/// @tparam C kind, width, timings.
template <auto G, unsigned Bank, memory_config C>
struct sram_bank : ip::fmc_sram_v1<G, Bank, C> {};

/// An SDRAM bank (SDNE0, SDNE1) on FMC (F42x, F7, H5, H7).
/// @tparam G the instance (`mcu::fmc`).
/// @tparam Bank 1 or 2.
/// @tparam C width, geometry, timings.
template <auto G, unsigned Bank, memory_config C>
struct sdram_bank : ip::fmc_sdram_v1<G, Bank, C> {};

/// @}
} // namespace erworks::hal
