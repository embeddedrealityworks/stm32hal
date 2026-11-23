#pragma once

// stm32 implementation of <hal/usart.hpp>, picked by the registers the
// instance has.
#include <hal/platform/ip/usart_v1.hpp>
#include <hal/usart.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, usart_config C>
  auto select_usart() {
    if constexpr (has_reg<"usart", "sr", G>) {
      return ip::usart_v1<G, C>{};
    } else {
      static_assert(group<G>, "hal: USART not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: USART IP (ISR/TDR) not implemented yet");
    }
  }
} // namespace detail

template <auto G, usart_config C = usart_config{}>
struct usart : decltype(detail::select_usart<G, C>()) {};

} // namespace erworks::hal
