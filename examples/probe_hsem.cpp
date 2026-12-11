// M26 probe, hardware semaphores (built when PROBE_HSEM is set).
#include "probe.hpp"

#include <hal/platform/multicore.hpp>

void probe_hsem() {
  using sem = hal::hsem<mcu::PROBE_HSEM>;
  static_assert(hal::hardware_semaphore<sem>);
  sem::init();
  if (sem::try_lock(0)) {
    sem::unlock(0);
  }
}
