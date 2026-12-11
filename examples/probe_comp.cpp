// M26 probe, comparator 1 of COMP (built when PROBE_COMP is set).
#include "probe.hpp"

#include <hal/platform/comp.hpp>

void probe_comp() {
  using cmp = hal::comparator<mcu::PROBE_COMP, 1>;
  static_assert(hal::analog_comparator<cmp>);
  cmp::init();
  sink = cmp::output();
}
