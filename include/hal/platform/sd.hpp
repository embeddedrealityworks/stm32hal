#pragma once

/// @file
/// The SD card host: hal::sd_card<mcu::sdio> is a hal::block_device
/// (ip::sdio_v1).
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/ip/sdio_v1.hpp>

namespace erworks::hal {
namespace detail {
  template <auto G>
  auto select_sd() {
    if constexpr (has_reg<"sdio", "fifocnt", G>) {
      return ip::sdio_v1<G>{};
    } else {
      static_assert(group<G>, "hal: SD host not in the stm32 peripherals option");
      static_assert(!group<G>, "hal: SD host IP (SDMMC) not implemented yet");
    }
  }
} // namespace detail

/// An SD card on the SDIO host.
/// @tparam G the instance (`mcu::sdio`).
template <auto G>
struct sd_card : decltype(detail::select_sd<G>()) {};

} // namespace erworks::hal
