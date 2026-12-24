// M27 probe, ECDSA P-256 verification on PKA (built when PROBE_PKA is set).
#include "probe.hpp"

#include <hal/platform/crypto.hpp>

#include <array>
#include <cstddef>

void probe_pka() {
  using ecdsa = hal::ecdsa<mcu::PROBE_PKA>;
  static_assert(hal::ecdsa_verifier<ecdsa>);
  std::array<std::byte, 32> const hash{};
  if (ecdsa::init(1 * ms)) {
    auto const r = ecdsa::verify(hash, hal::p256_public_key{},
                                 hal::p256_signature{}, 10 * ms);
    sink         = r.has_value() and *r;
  }
}
