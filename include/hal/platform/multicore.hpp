#pragma once

/// @defgroup multicore Multicore
/// Hardware semaphores (ip::hsem_v1, hal::hardware_semaphore) and the
/// mailbox between the cores (ip::ipcc_v1, hal::mailbox):
///
/// @code
/// using sem = hal::hsem<mcu::hsem>;
/// sem::init();
/// if (sem::try_lock(0)) { touch_shared(); sem::unlock(0); }
///
/// using box = hal::ipcc<mcu::ipcc>;
/// box::init();
/// box::send(1);                       // message in shared RAM is ready
/// @endcode
#include <hal/multicore.hpp>
#include <hal/platform/ip/hsem_v1.hpp>
#include <hal/platform/ip/ipcc_v1.hpp>

namespace erworks::hal {
/// @addtogroup multicore
/// @{

/// Hardware semaphores.
/// @tparam G the instance (`mcu::hsem`).
/// @tparam Core this core's ID (CPU1's by default).
template <auto G, std::uint32_t Core = ip::hsem_cpu1>
struct hsem : ip::hsem_v1<G, Core> {};

/// The mailbox to the other core, CPU1's side.
/// @tparam G the instance (`mcu::ipcc`).
template <auto G>
struct ipcc : ip::ipcc_v1<G> {};

/// @}
} // namespace erworks::hal
