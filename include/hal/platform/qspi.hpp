#pragma once

/// @defgroup qspi QSPI
/// stm32 implementation of hal::qspi_bus (<hal/qspi.hpp>), picked by the
/// instance's registers: ip::quadspi_v1 or ip::octospi_v1 (OCTOSPI, XSPI,
/// HSPI).
#include <hal/platform/ip/octospi_v1.hpp>
#include <hal/platform/ip/quadspi_v1.hpp>
#include <hal/qspi.hpp>

#include <string_view>

namespace erworks::hal {
/// @addtogroup qspi
/// @{

namespace detail {
  template <auto G, qspi_config C>
  auto select_qspi() {
    if constexpr (group<G> and
                  std::string_view{decltype(G)::name}.starts_with("quadspi")) {
      return ip::quadspi_v1<G, C>{};
    } else if constexpr (ip::octospi_detail::regs<G>() != 0) {
      return ip::octospi_v1<G, C>{};
    } else {
      static_assert(group<G>, "hal: QSPI not on this part");
      static_assert(!group<G>, "hal: QSPI IP not implemented yet");
    }
  }
} // namespace detail

/// A quad/octal SPI controller.
/// @tparam G the instance (`mcu::quadspi`, `mcu::octospi1`, `mcu::xspi1`,
/// `mcu::hspi1`...).
/// @tparam C clock limit and flash size.
template <auto G, qspi_config C = qspi_config{}>
struct qspi : decltype(detail::select_qspi<G, C>()) {};

/// @}
} // namespace erworks::hal
