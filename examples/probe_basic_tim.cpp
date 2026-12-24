// M24 probe, BASIC_TIM: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_BASIC_TIM is
// set).
#include "probe.hpp"

#include <hal/platform/timer.hpp>

#include <array>
#include <cstdint>

void probe_basic_tim() {
  using basic = hal::periodic<mcu::PROBE_BASIC_TIM, 1000 * Hz>;
  basic::start();
  sink = basic::wait(1 * ms).has_value();
}
