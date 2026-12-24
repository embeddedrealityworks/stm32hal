// M25 probe, SWPMI as an SWP master (built when PROBE_SWPMI is set).
#include "probe.hpp"

#include <hal/platform/swp.hpp>

#include <array>
#include <cstddef>
#include <span>

void probe_swpmi() {
  using swp = hal::swp<mcu::PROBE_SWPMI,
                       250'000>; // within reach of the probes' 4 MHz PCLK1 (L4)
  static_assert(hal::swp_link<swp>);
  sink = swp::activate(10 * ms).has_value();
  std::array<std::byte, hal::swp_frame_max> b{std::byte{0x01}};
  sink = swp::send(std::span{b}.first(1), 10 * ms).has_value();
  sink = swp::receive(b, 10 * ms).has_value();
  swp::deactivate();
}
