// M26 probe, HSI48 trimmed on USB SOF (built when PROBE_CRS is set).
#include "probe.hpp"

#include <hal/platform/crs.hpp>

void probe_crs() {
  using crs = hal::crs<mcu::PROBE_CRS>;
  crs::init();
  sink = crs::synced();
}
