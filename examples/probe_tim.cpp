// M24 probe, TIM: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_TIM is set).
#include "probe.hpp"

#include <hal/platform/timer.hpp>

#include <array>
#include <cstdint>

void probe_tim() {
  using tim = hal::periodic<mcu::PROBE_TIM, 1'000 * Hz>;
  static_assert(hal::periodic_timer<tim>);
  tim::start();
  sink = tim::wait(1 * ms).has_value();
}
