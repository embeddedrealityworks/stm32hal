// M27 probe, display frame counters on GFXTIM (built when PROBE_GFXTIM is set).
#include "probe.hpp"

#include <hal/platform/gfxtim.hpp>

void probe_gfxtim() {
  using tim = hal::gfxtim<mcu::PROBE_GFXTIM>;
  sink = tim::init({.line = hal::gfxtim_edge::hsync_falling}).has_value() and
         tim::wait_frame(20 * mp_units::si::milli<mp_units::si::second>)
           .has_value() and
         tim::lines() != 0;
}
