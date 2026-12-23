#pragma once

/// @defgroup usart USART
/// stm32 implementation of <hal/serial.hpp>, picked by the registers the
/// instance has. The application sets the pins (TX alternate(), RX alternate()
/// on F4, input() on F1) and calls init() in its RuntimeInit step.
#include <hal/platform/ip/usart_v1.hpp>
#include <hal/serial.hpp>

namespace erworks::hal {
/// @addtogroup usart
/// @{

namespace detail {
  template <auto G, serial_config C>
  auto select_usart() {
    if constexpr (has_reg<"usart", "sr", G> or has_reg<"usart", "isr", G>) {
      return ip::usart_v1<G, C>{};
    } else {
      static_assert(group<G>, "hal: USART not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: USART IP not implemented yet");
    }
  }
} // namespace detail

/// A UART port: ip::usart_v1 (both the SR and the ISR register layouts).
/// @tparam G the instance (`mcu::usart2`...).
/// @tparam C baud rate.
template <auto G, serial_config C = serial_config{}>
struct usart : decltype(detail::select_usart<G, C>()) {};

/// @}
} // namespace erworks::hal
