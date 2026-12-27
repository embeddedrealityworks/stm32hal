// The USB as a host (built when PROBE_USB_HOST is set).
#include "probe.hpp"

#include <hal/platform/usb_host.hpp>

#include <array>
#include <cstdint>

void probe_usb_host() {
  using namespace erworks::hal::units;
  using host = hal::usb_host<mcu::PROBE_USB_HOST>;
  static_assert(hal::usb_host_controller<host>);
  host::init();
  sink = host::reset_port(500 * ms).has_value();
  std::array<std::uint8_t, 8>           buf{};
  constexpr std::array<std::uint8_t, 8> get{0x80, 6, 0, 1, 0, 0, 8, 0};
  sink = host::control(0, get, buf, 100 * ms).has_value();
  host::open(0x81, 8);
  sink = host::transfer(1, 0x81, hal::usb_ep_type::interrupt, buf, 10 * ms)
           .has_value();
}
