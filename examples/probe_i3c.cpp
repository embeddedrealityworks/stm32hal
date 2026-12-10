// M25 probe, I3C controller (built when PROBE_I3C is set).
#include "probe.hpp"

#include <hal/platform/i3c.hpp>

#include <array>
#include <cstddef>

void probe_i3c() {
  using bus = hal::i3c<mcu::PROBE_I3C>;
  static_assert(hal::i3c_bus<bus>);
  sink = bus::init().has_value();
  sink = bus::assign(10 * ms).has_value();
  std::array<std::byte, 2> b{};
  sink = bus::transfer(bus::own + 1, b, b, 10 * ms).has_value();
  sink = bus::ccc(0x8D, bus::own + 1, b, 10 * ms).has_value();
  sink = bus::ibi(10 * ms).has_value();
}
