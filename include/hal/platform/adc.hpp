#pragma once

// stm32 implementation of <hal/adc.hpp>, picked by the registers the
// instance has. The application sets the pins (analog()) and calls init()
// in its RuntimeInit step, after hal::clock starts.
#include <hal/adc.hpp>
#include <hal/platform/ip/adc_v1.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, adc_config C>
  auto select_adc() {
    if constexpr (has_reg<"adc", "sqr3", G>) {
      return ip::adc_v1<G, C>{};
    } else {
      static_assert(group<G>, "hal: ADC not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: ADC IP (ISR/CFGR) not implemented yet");
    }
  }
} // namespace detail

template <auto G, adc_config C = adc_config{}>
struct adc : decltype(detail::select_adc<G, C>()) {};

} // namespace erworks::hal
