// M27 probe, AES (built when PROBE_AES is set).
#include "probe.hpp"

#include <hal/platform/crypto.hpp>

#include <array>
#include <cstddef>

void probe_aes() {
  using aes = hal::aes<mcu::PROBE_AES>;
  static_assert(hal::aes_cipher<aes>);
  std::array<std::byte, 16> const key{}, iv{};
  std::array<std::byte, 32> const in{};
  std::array<std::byte, 32>       out{};
  if (aes::key(key, 1 * ms)) {
    sink = aes::run(hal::aes_mode::cbc, true, iv, in, out, 10 * ms).has_value();
  }
}
