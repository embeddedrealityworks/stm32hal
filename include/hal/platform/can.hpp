#pragma once

/// @defgroup can CAN
/// stm32 implementation of <hal/can.hpp>, picked by the registers the
/// instance has: hal::can (classic) and hal::canfd. The application sets the
/// pins (TX alternate(), RX alternate_input(); F1 PA11/PA12 without a remap,
/// F107 CAN2 PB13/PB12)
/// and calls init() once hal::clock runs.
#include <hal/can.hpp>
#include <hal/platform/ip/bxcan.hpp>
#include <hal/platform/ip/fdcan_v1.hpp>

namespace erworks::hal {
/// @addtogroup can
/// @{

namespace detail {
  template <auto G, can_config C>
  auto select_can() {
    if constexpr (has_reg<"can", "btr", G>) {
      return ip::bxcan<G, C>{};
    } else if constexpr (has_reg<"fdcan", "rxgfc", G> or
                         has_reg<"fdcan", "sidfc", G>) {
      return ip::fdcan_v1<G, canfd_config{.bitrate = C.bitrate, .mode = C.mode},
                          false>{};
    } else {
      static_assert(group<G>, "hal: CAN not on this part");
      static_assert(!group<G>, "hal: CAN IP not implemented yet");
    }
  }

  template <auto G, canfd_config C>
  auto select_canfd() {
    if constexpr (has_reg<"fdcan", "rxgfc", G> or
                  has_reg<"fdcan", "sidfc", G>) {
      return ip::fdcan_v1<G, C, true>{};
    } else {
      static_assert(group<G>, "hal: FDCAN not on this part");
      static_assert(!group<G>, "hal: FDCAN IP not implemented yet");
    }
  }
} // namespace detail

/// A CAN controller: ip::bxcan (F0-F4, F7, L4), or ip::fdcan_v1 sending
/// classic frames (C0, G0, G4, H5, H7, L5, U3, U5).
/// @tparam G the instance (`mcu::can1`, `mcu::can2`, F3 `mcu::can`,
/// `mcu::fdcan1`).
/// @tparam C bit rate and mode.
template <auto G, can_config C = can_config{}>
struct can : decltype(detail::select_can<G, C>()) {};

/// A CAN FD controller: ip::fdcan_v1 (C0, G0, G4, H5, H7, L5, U3, U5); classic
/// frames are canfd_frame with fd false.
/// @tparam G the instance (`mcu::fdcan1`).
/// @tparam C bit rates and mode.
template <auto G, canfd_config C = canfd_config{}>
struct canfd : decltype(detail::select_canfd<G, C>()) {};

/// @}
} // namespace erworks::hal
