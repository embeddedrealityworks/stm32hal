#pragma once

/// @file
/// stm32 implementation of hal::usb_controller (<hal/usb.hpp>), picked by
/// the registers the instance has. Run it with the middleware `usb` stack.
#include <hal/platform/ip/otg_fs_v1.hpp>
#include <hal/platform/ip/usb_drd_v1.hpp>
#include <hal/platform/ip/usb_fs_v1.hpp>
#include <hal/usb.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G>
  auto select_usb() {
    if constexpr (has_reg<"usb", "ep0r", G> and has_reg<"usb", "btable", G>) {
      return ip::usb_fs_v1<G>{};
    } else if constexpr (has_reg<"usb", "chep0r", G>) {
      return ip::usb_drd_v1<G>{};
    } else if constexpr (has_reg<"otg", "fs_grxfsiz", G>) {
      return ip::otg_fs_v1<G>{};
    } else {
      static_assert(group<G>, "hal: USB not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: USB IP not implemented yet");
    }
  }
} // namespace detail

/// The USB device controller: ip::usb_fs_v1 (F1, F3), ip::usb_drd_v1 (C0,
/// G0, H5, U0, U3) or ip::otg_fs_v1 (F2, F4: OTG FS as a device).
/// @tparam G the instance (`mcu::usb` on F1, `mcu::usb_fs` on F3,
/// `mcu::otg_fs_global` on F4).
template <auto G>
struct usb : decltype(detail::select_usb<G>()) {};

} // namespace erworks::hal
