#pragma once

/// @defgroup gfxmmu GFXMMU
/// Virtual frame buffers on GFXMMU (ip::gfxmmu_v1):
/// `hal::gfxmmu<mcu::gfxmmu>::init(lines)`, `::buffer(0, physical)`, then
/// draw at `::address(0)`, 4096 bytes a line.
#include <hal/platform/ip/gfxmmu_v1.hpp>

namespace erworks::hal {
/// @addtogroup gfxmmu
/// @{

/// GFXMMU.
/// @tparam G the instance (`mcu::gfxmmu`).
template <auto G>
struct gfxmmu : ip::gfxmmu_v1<G> {};

/// @}
} // namespace erworks::hal
