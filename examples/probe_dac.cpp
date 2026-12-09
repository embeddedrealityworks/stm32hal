// M24 probe, DAC: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_DAC is set).
#include "probe.hpp"

#include <hal/platform/dac.hpp>

#include <array>
#include <cstdint>

void probe_dac() {
  using dac = hal::dac<mcu::PROBE_DAC>;
  static_assert(hal::dac_device<dac>);
  init<dac>();
  sink = dac{}.write(0, 0x123, 1 * ms).has_value();
}
