#pragma once

/// @defgroup usart USART
/// stm32 implementation of <hal/serial.hpp>, picked by the registers the
/// instance has. The application sets the pins (TX alternate(), RX alternate()
/// on F4, input() on F1), calls init() in its RuntimeInit step, and lists the
/// port as a cib component with its irq in hal::interrupts.
/// @code
/// using vcp = hal::usart<mcu::usart2>;
/// constexpr vcp port{};
/// static_cast<void>(port.write("hello") | async::start_detached());
/// // in a component's config:
/// cib::extend<hal::serial_received<vcp>>(
///   [](hal::result<std::span<std::byte const>> r) {
///     ...
///   })
/// @endcode
#include <hal/platform/ip/usart_v1.hpp>
#include <hal/serial.hpp>

namespace erworks::hal {
/// @addtogroup usart
/// @{

namespace detail {
  template <auto G, serial_config C, serial_mode Mode>
  auto select_usart() {
    if constexpr (has_reg<"usart", "sr", G> or has_reg<"usart", "isr", G>) {
      return ip::usart_v1<G, C, Mode>{};
    } else {
      static_assert(group<G>, "hal: USART not on this part");
      static_assert(!group<G>, "hal: USART IP not implemented yet");
    }
  }
} // namespace detail

/// A UART port: ip::usart_v1 (both the SR and the ISR register layouts).
/// @tparam G the instance (`mcu::usart2`...).
/// @tparam C baud rate, data bits, parity, stop bits.
/// @tparam Mode plain, RS-485 or half-duplex.
template <auto          G,
          serial_config C    = serial_config{},
          serial_mode   Mode = serial_mode::uart>
using usart =
  decltype(detail::select_usart<G, C, Mode>()); // an alias: serial_received
                                                // names the port's own type

/// @}
} // namespace erworks::hal
