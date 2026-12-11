// M26 probe, the flash accelerator where the part has one (built when
// PROBE_CACHE is set: every part has flash).
#include "probe.hpp"

#include <hal/platform/cache.hpp>

template <auto G>
void caches() {
  using art = hal::art<G>;
  if constexpr (art::exists) {
    static_assert(hal::cache<art>);
    art::enable();
    art::flush();
  }
}

void probe_cache() {
  caches<mcu::PROBE_CACHE>();
}
