// M24 probe, LPTIM: one class per file so each compile holds one
// selector's instantiations (probe.cpp calls it; built when PROBE_LPTIM is
// set).
#include "probe.hpp"

#include <hal/platform/timer.hpp>

#include <array>
#include <cstdint>

void probe_lptim() {
  using lptim = hal::periodic<mcu::PROBE_LPTIM, 1000 * Hz>;
  static_assert(hal::periodic_timer<lptim>);
  lptim::start();
  sink = lptim::wait(1 * ms).has_value();
}
