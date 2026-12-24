// M27 probe, JPEG decoding (built when PROBE_JPEG is set).
#include "probe.hpp"

#include <hal/platform/jpeg.hpp>

#include <array>
#include <cstddef>

namespace {
// SOI, EOI: the codec reports what it makes of it.
constexpr std::array<std::byte, 4> file{std::byte{0xFF}, std::byte{0xD8},
                                        std::byte{0xFF}, std::byte{0xD9}};
std::array<std::byte, 384>         mcus{};
std::array<hal::rgb565, 16 * 16>   pixels{};
} // namespace

void probe_jpeg() {
  using codec  = hal::jpeg<mcu::PROBE_JPEG>;
  auto const r = codec::decode(file, mcus);
  sink = r.has_value() and
         hal::jpeg_rgb565(*r, mcus, {pixels.data(), 16, 16, 16}).has_value();
}
