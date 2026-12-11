// M26 probe, ICACHE (built when PROBE_ICACHE is set).
#include "probe.hpp"

#include <hal/platform/cache.hpp>

void probe_icache() {
  using c = hal::icache<mcu::PROBE_ICACHE>;
  static_assert(hal::cache<c>);
  c::enable();
  c::flush();
}
