// M24 probe, SPI: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_SPI is set).
#include "probe.hpp"

#include <hal/platform/spi.hpp>

#include <array>
#include <cstdint>

void probe_spi() {
  std::array<std::uint8_t, 2> tx{0x55, 0xAA};
  std::array<std::uint8_t, 2> rx{};
  using spi = hal::spi<mcu::PROBE_SPI>;
  static_assert(hal::spi_bus<spi>);
  init<spi>();
  sink = spi{}.transfer(tx, rx, 1 * ms).has_value();
}
