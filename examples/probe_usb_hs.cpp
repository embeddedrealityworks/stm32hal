// The USB with a high-speed PHY inside (built when PROBE_USB_HS is set).
#include "probe.hpp"

#include <hal/platform/usb.hpp>

#include <array>
#include <cstdint>

void probe_usb_hs() {
  using usb = hal::usb<mcu::PROBE_USB_HS>;
  static_assert(hal::usb_high_speed<usb>);
  usb::init();
  usb::connect(true);
  static std::array<std::uint8_t, 512> buf{};
  usb::open(0x81, hal::usb_ep_type::bulk, 512);
  sink = usb::write(0x81, buf);
  sink = usb::poll().kind == hal::usb_event::reset;
  sink = usb::speed() == hal::usb_speed::high;
}
