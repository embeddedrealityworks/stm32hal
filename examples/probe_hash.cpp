// M27 probe, SHA-256 on HASH (built when PROBE_HASH is set).
#include "probe.hpp"

#include <hal/platform/crypto.hpp>

#include <array>
#include <cstddef>

void probe_hash() {
  using sha = hal::sha256<mcu::PROBE_HASH>;
  static_assert(hal::hash_unit<sha>);
  std::array<std::byte, 3> const msg{std::byte{'a'}, std::byte{'b'},
                                     std::byte{'c'}};
  sha::begin();
  if (sha::update(msg, 1 * ms)) {
    sink = sha::finish(1 * ms).has_value();
  }
}
