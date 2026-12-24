// M24 probe, SPI: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_SPI is set).
#include "probe.hpp"

#include <hal/platform/spi.hpp>

#include <async/start_detached.hpp>

#include <array>
#include <cstddef>

void probe_spi() {
  std::array<std::byte, 2> tx{std::byte{0x55}, std::byte{0xAA}};
  std::array<std::byte, 2> rx{};
  using spi = hal::spi_controller<mcu::PROBE_SPI>;
  static_assert(hal::spi_driver<spi>);
  init<spi>();
  constexpr spi bus{};
  static_cast<void>(bus.transfer(tx, rx) | async::start_detached());
}
