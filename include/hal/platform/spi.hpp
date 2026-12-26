#pragma once

/// @defgroup spi SPI
/// stm32 implementation of <hal/spi.hpp>, picked by the registers the
/// instance has. The application sets the pins (SCK and MOSI alternate(),
/// MISO alternate() on F4 or input() on F1, chip select output()), calls
/// init() in its RuntimeInit step, and lists the bus as a cib component with
/// its irq in hal::interrupts. With a DMA channel (hal::dma, the one the
/// request table gives for the SPI's TX) writes without a read go by DMA; list
/// its dma_irq too.
/// @code
/// constexpr hal::spi_controller<mcu::spi1, {.max_speed = 4 * MHz}> bus{};
/// // cs.output({.initial = hal::Level::high})
/// constexpr hal::pin<mcu::gpiob, 6>                                cs{};
/// auto op = hal::with_chip_select(cs, bus.write(command));
/// @endcode
#include <hal/platform/dma.hpp>
#include <hal/platform/ip/spi_v1.hpp>
#include <hal/platform/ip/spi_v2.hpp>
#include <hal/spi.hpp>

namespace erworks::hal {
/// @addtogroup spi
/// @{

namespace detail {
  template <auto G, spi_config C, typename TxDma>
  auto select_spi() {
    if constexpr (has_field<"spi", "cr1", "dff", G> or
                  has_field<"spi", "cr2", "ds", G> or
                  has_field<"spi", "sspcr2", "ds", G>) { // and WL3x
      return ip::spi_v1<G, C, TxDma>{};
    } else if constexpr (has_reg<"spi", "cfg1", G>) {
      return ip::spi_v2<G, C, TxDma>{};
    } else {
      static_assert(group<G>, "hal: SPI not on this part");
      static_assert(!group<G>, "hal: SPI IP of this part not implemented yet");
    }
  }
} // namespace detail

/// An SPI controller: ip::spi_v1 (with or without the data FIFO) or ip::spi_v2
/// (CFG1/CFG2).
/// @tparam G the instance (`mcu::spi1`...).
/// @tparam C speed, mode, bit order.
/// @tparam TxDma a hal::dma channel for write-only transfers, or no_dma.
template <auto G, spi_config C = spi_config{}, typename TxDma = no_dma>
struct spi_controller : decltype(detail::select_spi<G, C, TxDma>()) {};

/// The MCU as an SPI target: ip::spi_target_v1 or ip::spi_target_v2.
/// @tparam G the instance.
/// @tparam Handler a hal::spi_target_handler.
/// @tparam Mode clock polarity and phase.
template <auto G, spi_target_handler Handler, SpiMode Mode = SpiMode::mode0>
struct spi_target : decltype([] {
  if constexpr (detail::has_field<"spi", "cr1", "dff", G> or
                detail::has_field<"spi", ip::ssp<G, "cr2">, "ds", G>) {
    return ip::spi_target_v1<G, Handler, Mode>{};
  } else {
    static_assert(detail::has_reg<"spi", "cfg1", G>,
                  "hal: SPI target on this SPI IP not implemented yet");
    return ip::spi_target_v2<G, Handler, Mode>{};
  }
}()) {};

/// @}
} // namespace erworks::hal
