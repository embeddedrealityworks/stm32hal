#pragma once

/// @defgroup sd SD card
/// The SD card host: hal::sd_card<mcu::sdio> (or `mcu::sdmmc1`) is a
/// hal::block_device (ip::sdio_v1, which also drives SDMMC v1 and v2).
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/sdio_v1.hpp>

namespace erworks::hal {
/// @addtogroup sd
/// @{
namespace detail {
  template <auto G, std::uint32_t KernelHz>
  auto select_sd() {
    if constexpr (ip::sd_detail::base<G>() != 0) {
      return ip::sdio_v1<G, ip::mapped_words,
                         KernelHz != 0 ? KernelHz
                                       : ip::sd_detail::kernel_hz<G>>{};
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
template <auto G, std::uint32_t KernelHz = 0>
struct sd_card : decltype(detail::select_sd<G, KernelHz>()) {};

/// @}
} // namespace erworks::hal
