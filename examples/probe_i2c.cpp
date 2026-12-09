// M24 probe, I2C: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_I2C is set).
#include "probe.hpp"

#include <hal/platform/i2c.hpp>

#include <array>
#include <cstdint>

void probe_i2c() {
  std::array<std::uint8_t, 2> tx{0x55, 0xAA};
  std::array<std::uint8_t, 2> rx{};
  using i2c = hal::i2c<mcu::PROBE_I2C>;
  static_assert(hal::i2c_bus<i2c>);
  init<i2c>();
  sink = i2c{}.transfer(0x3C, tx, rx, 1 * ms).has_value();
}
