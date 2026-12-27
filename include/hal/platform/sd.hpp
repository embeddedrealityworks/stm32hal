#pragma once

/// @defgroup sd SD card
/// The SD card host: hal::sd_card<mcu::sdio> (or `mcu::sdmmc1`) is a
/// hal::block_device (ip::sdio_v1, which also drives SDMMC v1 and v2). Polled,
/// or with a Dma:
///
/// @code
/// // F4: SDIO is DMA2 stream 3 or 6, channel 4 (F7 SDMMC1 too)
/// using card = hal::sd_card<mcu::sdio, 0, hal::dma<mcu::dma2, 3, 4>>;
/// // F1, L1: DMA2 channel 4; L4: DMA2 channel 4 or 5, request 7
/// // L4+, L5, H5, H7: the SDMMC's own DMA
/// using card = hal::sd_card<mcu::sdmmc1, 0, hal::sd_idma>;
/// cib::components<hal::system, card, hal::interrupts<card::irq>, app>
/// @endcode
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/sdio_v1.hpp>

namespace erworks::hal {
/// @addtogroup sd
/// @{
namespace detail {
  template <auto G, std::uint32_t KernelHz, typename Dma>
  auto select_sd() {
    if constexpr (ip::sd_detail::base<G>() != 0) {
      return ip::sdio_v1<G, ip::mapped_words,
                         KernelHz != 0 ? KernelHz : ip::sd_detail::kernel_hz<G>,
                         Dma>{};
    } else {
      static_assert(group<G>, "hal: SD host not on this part");
      static_assert(!group<G>, "hal: SD host IP not implemented yet");
    }
  }
} // namespace detail

/// An SD card on the SDIO/SDMMC host.
/// @tparam G the instance (`mcu::sdio`, `mcu::sdmmc1`).
/// @tparam KernelHz the kernel clock where it isn't a known 48 MHz (H5,
/// H7, U3, N6); 0 for that default.
/// @tparam Dma no_dma: polled; a hal::dma channel, or hal::sd_idma.
template <auto G, std::uint32_t KernelHz = 0, typename Dma = no_dma>
struct sd_card : decltype(detail::select_sd<G, KernelHz, Dma>()) {};

/// @}
} // namespace erworks::hal
