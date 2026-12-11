// M26 probe, TAMP's backup registers (built when PROBE_TAMP is set).
#include "probe.hpp"

#include <hal/platform/tamp.hpp>

void probe_tamp() {
  using bkp = hal::tamp<mcu::PROBE_TAMP>;
  static_assert(hal::backup_registers<bkp>);
  bkp::init();
  bkp::write(1, bkp::read(0) + 1);
}
