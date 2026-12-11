// M26 probe, DCACHE (built when PROBE_DCACHE is set).
#include "probe.hpp"

#include <hal/platform/cache.hpp>

void probe_dcache() {
  using c = hal::dcache<mcu::PROBE_DCACHE>;
  static_assert(hal::cache<c>);
  c::enable();
  c::flush();
}
