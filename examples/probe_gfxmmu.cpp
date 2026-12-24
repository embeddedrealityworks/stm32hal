// M27 probe, virtual frame buffers on GFXMMU (built when PROBE_GFXMMU is set).
#include "probe.hpp"

#include <hal/platform/gfxmmu.hpp>

#include <array>
#include <cstdint>

namespace {
constexpr std::array<hal::ip::gfxmmu_line, 3> lines{
  {{1, 2}, {0, 3}, {1, 2}}
};
alignas(16) std::array<std::uint8_t,
                       hal::gfxmmu<mcu::PROBE_GFXMMU>::bytes(lines)> packed{};
} // namespace

void probe_gfxmmu() {
  using mmu = hal::gfxmmu<mcu::PROBE_GFXMMU>;
  sink = mmu::init(lines).has_value() and
         mmu::buffer(0, packed.data()).has_value() and mmu::address(0) != 0;
}
