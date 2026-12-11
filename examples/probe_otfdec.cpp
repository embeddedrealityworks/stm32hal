// M27 probe, on-the-fly decryption on OTFDEC (built when PROBE_OTFDEC is set).
#include "probe.hpp"

#include <hal/platform/crypto.hpp>

void probe_otfdec() {
  using dec = hal::otfdec<mcu::PROBE_OTFDEC>;
  static_assert(hal::memory_decryptor<dec>);
  hal::decrypt_region const r{.start = 0x9000'0000U, .end = 0x9000'FFFFU};
  sink = dec::region(0, r).has_value();
  dec::disable(0);
}
