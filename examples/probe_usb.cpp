// M25 probe, USB device controller (built when PROBE_USB is set).
#include "probe.hpp"

#include <hal/platform/usb.hpp>

#include <array>
#include <cstdint>

void probe_usb() {
  using usb = hal::usb<mcu::PROBE_USB>;
  static_assert(hal::usb_controller<usb>);
  usb::init();
  usb::connect(true);
  usb::open(0, hal::usb_ep_type::control, 64);
  std::array<std::uint8_t, 8> buf{};
  sink = usb::write(0x80, buf);
  sink = usb::read(0, buf) != 0;
  sink = usb::poll().kind == hal::usb_event::setup;
}
