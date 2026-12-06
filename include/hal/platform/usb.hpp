#pragma once

/// @file
/// stm32 implementation of hal::usb_controller (<hal/usb.hpp>), picked by
/// the registers the instance has. Run it with the middleware `usb` stack.
#include <hal/platform/ip/usb_fs_v1.hpp>
#include <hal/usb.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G>
  auto select_usb() {
    if constexpr (has_reg<"usb", "ep0r", G> and has_reg<"usb", "btable", G>) {
      return ip::usb_fs_v1<G>{};
    } else {
      static_assert(group<G>, "hal: USB not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: USB IP not implemented yet (OTG_FS: shortcut, "
                               "add it with a host-capable board)");
    }
  }
} // namespace detail

/// The USB device controller: ip::usb_fs_v1 (F1, F3).
/// @tparam G the instance (`mcu::usb` on F1, `mcu::usb_fs` on F3).
template <auto G>
struct usb : decltype(detail::select_usb<G>()) {};

} // namespace erworks::hal
