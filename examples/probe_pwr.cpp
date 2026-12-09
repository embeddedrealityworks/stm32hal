// M24 probe, PWR: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_PWR is set).
#include "probe.hpp"

#include <hal/platform/power.hpp>

#include <array>
#include <cstdint>

void probe_pwr() {
  using power = hal::power<mcu::PROBE_PWR>;
  static_assert(hal::power_control<power>);
  sink = power::woke_from_standby();
  power::sleep();
}
