#pragma once

/// @file
/// stm32 implementation of <hal/spi.hpp>, picked by the registers the
/// instance has. The application sets the pins (SCK and MOSI alternate(),
/// MISO alternate() on F4 or input() on F1, chip select output()) and calls
/// init() in its RuntimeInit step. With a DMA channel (hal::dma, the one the
/// request table gives for the SPI's TX) writes without a read go by DMA.
#include <hal/platform/dma.hpp>
#include <hal/platform/ip/spi_v1.hpp>
#include <hal/spi.hpp>

namespace erworks::hal {

namespace detail {
  template <auto G, spi_config C, typename TxDma>
  auto select_spi() {
    if constexpr (has_field<"spi", "cr1", "dff", G> or
                  has_field<"spi", "cr2", "ds", G>) {
      return ip::spi_v1<G, C, TxDma>{};
    } else {
      static_assert(group<G>, "hal: SPI not in the stm32 peripherals option");
      static_assert(!group<G>,
                    "hal: SPI IP (CFG1/CFG2, H7) not implemented yet");
    }
  }
} // namespace detail

/// An SPI controller: ip::spi_v1, with or without the data FIFO.
/// @tparam G the instance (`mcu::spi1`...).
/// @tparam C speed, mode, bit order.
/// @tparam TxDma a hal::dma channel for write-only transfers, or no_dma.
template <auto G, spi_config C = spi_config{}, typename TxDma = no_dma>
struct spi : decltype(detail::select_spi<G, C, TxDma>()) {};

} // namespace erworks::hal
