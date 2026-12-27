#pragma once

/// @defgroup usb_host USB host
/// The USB controller as a host for one low- or full-speed device: a
/// hal::usb_host_controller (<hal/usb.hpp>), picked by the registers the
/// instance has. Its calls wait, and need hal::clock running: call them from
/// the main loop, not from an interrupt. It needs no interrupt. Run it with the
/// middleware `usb::host`.
///
/// @code
/// hal::pin<mcu::gpioa, 11>{}.alternate(10); // F4: D-, and PA12 D+
/// hal::pin<mcu::gpioa, 12>{}.alternate(10);
/// using host = hal::usb_host<mcu::otg_fs_global>;
/// host::init();
/// // a device: let its plug settle for 100 ms, then
/// auto speed = host::reset_port(500 * ms);
/// std::array<std::uint8_t, 18> device{};
/// constexpr std::array<std::uint8_t, 8> get{0x80, 6, 0, 1, 0, 0, 8, 0};
/// host::control(0, get, std::span{device}.first(8), 100 * ms);
/// host::open(0, device[7]); // bMaxPacketSize0
/// // SET_ADDRESS, the configuration, SET_CONFIGURATION, then
/// host::open(0x81, 8);
/// auto n = host::transfer(1, 0x81, hal::usb_ep_type::interrupt, report,
///                         10 * ms); // Error::nack: nothing new
/// @endcode
/// The board gives the device its 5 V.
#include <hal/platform/ip/otg_host_v1.hpp>
#include <hal/platform/ip/usb_drd_host_v1.hpp>

namespace erworks::hal {
/// @addtogroup usb_host
/// @{

namespace detail {
  template <auto G>
  auto select_usb_host() {
    if constexpr (has_reg<"usb", "chep0r", G>) {
      return ip::usb_drd_host_v1<G>{};
    } else if constexpr (ip::otg_detail::core<G>() != 0) {
      return ip::otg_host_v1<G>{};
    } else {
      static_assert(group<G>, "hal: USB not on this part");
      static_assert(!group<G>, "hal: this USB is a device only");
    }
  }
} // namespace detail

/// The USB host controller: ip::otg_host_v1 (an OTG FS or HS core at full
/// speed: F107, F2, F4, F7, H7, L4, U5) or ip::usb_drd_host_v1 (C0, G0,
/// H5, U3). The USB of the other parts is a device only.
/// @tparam G the instance, as for hal::usb.
template <auto G>
struct usb_host : decltype(detail::select_usb_host<G>()) {};

/// @}
} // namespace erworks::hal
