#pragma once

/// @file
/// stm32 implementation of <hal/can.hpp>, picked by the registers the
/// instance has. The application sets the pins (TX alternate(), RX
/// alternate_input(); F1 PA11/PA12 without a remap) and calls init() once
/// hal::clock runs.
#include <hal/can.hpp>
#include <hal/platform/ip/bxcan.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, can_config C>
  auto select_can() {
    if constexpr (has_reg<"can", "btr", G>) {
      return ip::bxcan<G, C>{};
    } else {
      static_assert(group<G>, "hal: CAN not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: CAN IP (FDCAN) not implemented yet");
    }
  }
} // namespace detail

/// A CAN controller: ip::bxcan (F0-F4, F7, L4).
/// @tparam G the instance (`mcu::can1`, F3 `mcu::can`).
/// @tparam C bit rate and mode.
template <auto G, can_config C = can_config{}>
struct can : decltype(detail::select_can<G, C>()) {};

} // namespace erworks::hal
