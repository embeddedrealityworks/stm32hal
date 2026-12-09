// M24 probe, FLASH: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_FLASH is set).
#include "probe.hpp"

#include <hal/platform/flash.hpp>

#include <array>
#include <cstdint>

void probe_flash() {
  using flash = hal::flash<mcu::PROBE_FLASH, PROBE_FLASH_KB>;
  static_assert(hal::flash_memory<flash>);
  std::array<std::byte, 16> page{};
  auto const at = flash::block_at(flash::size - 1).start; // last block
  sink = flash::erase(at, 10 * ms).has_value();
  sink = flash::program(at, page, 10 * ms).has_value();
  sink = flash::read(at, page, 10 * ms).has_value();
}
