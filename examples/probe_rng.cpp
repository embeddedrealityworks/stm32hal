// M26 probe, the random number generator (built when PROBE_RNG is set).
#include "probe.hpp"

#include <hal/platform/rng.hpp>

void probe_rng() {
  using rng = hal::rng<mcu::PROBE_RNG>;
  static_assert(hal::random_source<rng>);
  rng::init();
  sink = rng::next(1 * ms).has_value();
}
