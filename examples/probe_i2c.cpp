// M24 probe, I2C: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_I2C is set).
#include "probe.hpp"

#include <hal/platform/i2c.hpp>

#include <async/start_detached.hpp>

#include <array>
#include <cstddef>

void probe_i2c() {
  std::array<std::byte, 2> tx{std::byte{0x55}, std::byte{0xAA}};
  std::array<std::byte, 2> rx{};
  using i2c = hal::i2c_controller<mcu::PROBE_I2C>;
  static_assert(hal::i2c_driver<i2c>);
  init<i2c>();
  constexpr i2c bus{};
  static_cast<void>(bus.write_read(0x3C, tx, rx) | async::start_detached());
}
