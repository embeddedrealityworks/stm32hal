// M25 probe, HDMI-CEC (built when PROBE_CEC is set).
#include "probe.hpp"

#include <hal/platform/cec.hpp>

#include <array>
#include <cstddef>
#include <span>

void probe_cec() {
  using cec = hal::cec<mcu::PROBE_CEC>;
  static_assert(hal::cec_bus<cec>);
  cec::init(4);
  std::array<std::byte, 4> b{std::byte{0x04}};
  sink = cec::send(0, std::span{b}.first(1), 100 * ms).has_value();
  sink = cec::receive(b, 100 * ms).has_value();
}
