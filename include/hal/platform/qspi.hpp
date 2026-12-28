#pragma once

/// @defgroup qspi QSPI
/// stm32 implementation of hal::qspi_bus (<hal/qspi.hpp>), picked by the
/// instance's registers: ip::quadspi_v1 or ip::octospi_v1 (OCTOSPI, XSPI,
/// HSPI). With a Dma also a hal::qspi_stream_bus, and then a cib component with
/// an irq for hal::interrupts:
///
/// @code
/// // F4, F7: DMA2 stream 7, channel 3
/// using q = hal::qspi<mcu::quadspi, {}, hal::dma<mcu::dma2, 7, 3>>;
/// q::read({.instruction   = 0x6B,
///          .address       = 0x1000,
///          .address_lines = hal::QspiLines::single,
///          .dummy_cycles  = 8,
///          .data_lines    = hal::QspiLines::quad},
///         buffer) | hal::timeout_after(20 * ms);
/// @endcode
#include <hal/platform/ip/octospi_v1.hpp>
#include <hal/platform/ip/quadspi_v1.hpp>
#include <hal/qspi.hpp>

#include <string_view>

namespace erworks::hal {
/// @addtogroup qspi
/// @{

namespace detail {
  template <auto G, qspi_config C, typename Dma = no_dma>
  auto select_qspi() {
    if constexpr (group<G> and
                  std::string_view{decltype(G)::name}.starts_with("quadspi")) {
      return ip::quadspi_v1<G, C, ip::mapped_words, Dma>{};
    } else if constexpr (ip::octospi_detail::regs<G>() != 0) {
      return ip::octospi_v1<G, C, ip::mapped_words, Dma>{};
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
/// @tparam Dma no_dma, or a hal::dma with the instance's request (H7: MDMA).
template <auto G, qspi_config C = qspi_config{}, typename Dma = no_dma>
struct qspi : decltype(detail::select_qspi<G, C, Dma>()) {};

/// @}
} // namespace erworks::hal
