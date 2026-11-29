#pragma once

/// @file
/// stm32 implementation of <hal/adc.hpp>, picked by the registers the
/// instance has. The application sets the pins (analog()) and calls init()
/// in its RuntimeInit step, after hal::clock starts. With a DMA channel
/// (hal::dma, the one the request table gives for the ADC) it also scans a
/// list of channels in one go (adc_v1).
#include <hal/adc.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/ip/adc_v1.hpp>
#include <hal/platform/ip/adc_v3.hpp>

#include <type_traits>

namespace erworks::hal {

namespace detail {
  template <auto G, adc_config C, typename Dma>
  auto select_adc() {
    if constexpr (has_reg<"adc", "sr", G>) {
      return ip::adc_v1<G, C, Dma>{};
    } else if constexpr (has_field<"adc", "cr", "advregen", G> and
                         not has_field<"adc", "cr", "deeppwd", G>) { // F3; L4/G4 differ
      static_assert(std::is_same_v<Dma, no_dma>, "hal: ADC v3 has no DMA scan yet");
      return ip::adc_v3<G, C>{};
    } else {
      static_assert(group<G>, "hal: ADC not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: ADC IP not implemented yet");
    }
  }
} // namespace detail

/// An ADC: ip::adc_v1 (F1/F2/F4) or ip::adc_v3 (F3), by the instance's registers.
/// @tparam G the instance (`mcu::adc1`...).
/// @tparam C its configuration.
/// @tparam Dma a hal::dma channel for scan(), or no_dma (adc_v1 only).
template <auto G, adc_config C = adc_config{}, typename Dma = no_dma>
struct adc : decltype(detail::select_adc<G, C, Dma>()) {};

} // namespace erworks::hal
