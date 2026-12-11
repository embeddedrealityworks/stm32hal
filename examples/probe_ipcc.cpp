// M26 probe, the mailbox to CPU2 (built when PROBE_IPCC is set).
#include "probe.hpp"

#include <hal/platform/multicore.hpp>

void probe_ipcc() {
  using box = hal::ipcc<mcu::PROBE_IPCC>;
  static_assert(hal::mailbox<box>);
  box::init();
  sink = box::send(1);
  if (box::pending(2)) {
    box::done(2);
  }
}
