#pragma once

// stm32 implementation of <hal/spi.hpp>, picked by the registers the
// instance has. The application sets the pins (SCK and MOSI alternate(),
// MISO alternate() on F4 or input() on F1, chip select output()) and calls
// init() in its RuntimeInit step.
#include <hal/platform/ip/spi_v1.hpp>
#include <hal/spi.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, spi_config C>
  auto select_spi() {
    if constexpr (has_field<"spi", "cr1", "dff", G> or
                  has_field<"spi", "cr2", "ds", G>) {
      return ip::spi_v1<G, C>{};
    } else {
      static_assert(group<G>, "hal: SPI not in the stm32 peripherals option");
      static_assert(!group<G>,
                    "hal: SPI IP (CFG1/CFG2, H7) not implemented yet");
    }
  }
} // namespace detail

template <auto G, spi_config C = spi_config{}>
struct spi : decltype(detail::select_spi<G, C>()) {};

} // namespace erworks::hal
